"""Local ArduCopter SITL only: GUIDED, takeoff, CIRCLE, RTL and disarm."""

import argparse
import json
import math
import os
import socket
import struct
import time
from pathlib import Path

from pymavlink import mavutil

COPTER = {"GUIDED": 4, "RTL": 6, "CIRCLE": 7, "LAND": 9}
PROC = Path("/proc")
LOCAL = "127.0.0.1"


def _udp_rows():
    def endpoint(field):
        ip, port = field.split(":")
        return socket.inet_ntoa(struct.pack("=I", int(ip, 16))), int(port, 16)

    rows = []
    try:
        for line in (PROC / "net/udp").read_text().splitlines()[1:]:
            fields = line.split()
            rows.append((endpoint(fields[1]), endpoint(fields[2]), fields[9]))
    except (OSError, ValueError, IndexError, struct.error) as exc:
        raise RuntimeError("cannot verify Linux UDP sockets") from exc
    return rows


def _owner(inodes, *, bridge=False):
    wanted = {f"socket:[{inode}]" for inode in inodes}
    scripts = {
        Path(__file__).resolve().with_name(name)
        for name in ("sitl_bridge.py", "rf_bridge.py")
    }
    for proc in PROC.glob("[0-9]*"):
        try:
            if proc.stat().st_uid != os.getuid():
                continue
            exe = (proc / "exe").readlink()
            if bridge:
                if not exe.name.startswith("python"):
                    continue
            elif exe.name != "arducopter":
                continue
            args = os.fsdecode((proc / "cmdline").read_bytes()).split("\0")[1:]
            if bridge:
                script = next(arg for arg in args if not arg.startswith("-"))
                if (proc / "cwd" / script).resolve() not in scripts:
                    continue
            elif not all(
                key in args and args[args.index(key) + 1] == value
                for key, value in (
                    ("--model", "+"),
                    ("--serial0", "udpclient:127.0.0.1:14680"),
                    ("--serial1", "none"),
                    ("--serial2", "none"),
                )
            ):
                continue
            if wanted.issubset({os.readlink(fd) for fd in (proc / "fd").iterdir()}):
                return int(proc.name)
        except (OSError, StopIteration, IndexError):
            continue
    raise RuntimeError(
        "cannot verify local bridge"
        if bridge
        else "cannot verify local ArduCopter SITL"
    )


def _listener(rows, port, *, wildcard=False):
    matches = [
        (addr, remote, inode)
        for (addr, p), remote, inode in rows
        if p == port and addr in (LOCAL, "0.0.0.0")
    ]
    if (
        len(matches) != 1
        or matches[0][1] != ("0.0.0.0", 0)
        or (not wildcard and matches[0][0] != LOCAL)
    ):
        raise RuntimeError(f"missing or ambiguous local UDP listener {port}")
    return matches[0][2]


def _sitl_identity(rows):
    clients = [
        (addr, inode) for addr, remote, inode in rows if remote == (LOCAL, 14680)
    ]
    if len(clients) != 1 or clients[0][0][0] != LOCAL:
        raise RuntimeError("expected one loopback SITL client connected to 14680")
    peer, serial = clients[0]
    # ArduPilot binds its simulated RC input to INADDR_ANY. Send only to loopback.
    rc = _listener(rows, 5501, wildcard=True)
    return peer, _owner({serial, rc}), serial, rc


def sitl_identity():
    return _sitl_identity(_udp_rows())


def checked_peer(pinned):
    if pinned != sitl_identity():
        raise RuntimeError("SITL process or socket changed")
    return pinned[0]


def local_identity():
    rows = _udp_rows()
    fc = _sitl_identity(rows)
    sockets = frozenset(_listener(rows, port) for port in (14680, 14681))
    return fc, _owner(sockets, bridge=True), sockets


def dist_m(lat1, lon1, lat2, lon2):
    r = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    a = (
        math.sin(math.radians(lat2 - lat1) / 2) ** 2
        + math.cos(p1) * math.cos(p2) * math.sin(math.radians(lon2 - lon1) / 2) ** 2
    )
    return 2 * r * math.asin(math.sqrt(a))


def flight_link():
    # UDP output has no learned clients. connect also filters incoming datagrams.
    link = mavutil.mavlink_connection(
        "udpout:127.0.0.1:14681", source_system=254, source_component=191
    )
    try:
        link.port.bind(("127.0.0.1", 14551))
        link.port.connect(("127.0.0.1", 14681))
        return link
    except OSError:
        link.close()
        raise


class Flight:
    def __init__(self, throttle=None):
        self.identity = local_identity()
        self.throttle = throttle
        self.next_rc = 0
        self.arm_requested = False
        self.last_pos = self.last_state = 0
        self.on_ground = False
        self.m = flight_link()
        self.t0 = time.time()
        self.armed = None
        self.mode = None
        self.pos = None
        self.ekf = 0
        self.gps_fix = 0
        self.radio = []  # RADIO_STATUS from the mLRS Tx (sysid 51) or the Rx
        self.acks = {}
        self.texts = []
        self.hb_fc = 0
        self.last_hb = 0.0
        self.max_hb_gap = 0.0
        self.msgs = 0

    def log(self, s):
        print(f"[{time.time() - self.t0:6.1f}s] {s}", flush=True)

    def pump(self, timeout=0.1):
        t_end = time.time() + timeout
        while True:
            left = t_end - time.time()
            if self.throttle and self.last_hb:
                now = time.monotonic()
                if now >= self.next_rc:
                    self.verify()
                    self.throttle(
                        1500 if self.armed and self.mode not in (6, 9) else 1000
                    )
                    self.next_rc = now + 0.05
                left = min(left, self.next_rc - now)
            msg = self.m.recv_match(blocking=True, timeout=max(0.0, left))
            if msg is not None:
                self.handle(msg)
            if time.time() >= t_end:
                return

    def handle(self, msg):
        t = msg.get_type()
        if t == "BAD_DATA":
            return
        self.msgs += 1
        sysid = msg.get_srcSystem()
        if t != "RADIO_STATUS" and (sysid, msg.get_srcComponent()) != (1, 1):
            return
        now = time.monotonic()
        if t == "HEARTBEAT":
            if (
                msg.autopilot != mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA
                or msg.type != mavutil.mavlink.MAV_TYPE_QUADROTOR
                or not msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
            ):
                self.last_hb = 0
                raise RuntimeError("unexpected FC heartbeat")
            if self.last_hb:
                self.max_hb_gap = max(self.max_hb_gap, now - self.last_hb)
            self.last_hb = now
            self.hb_fc += 1
            self.armed = bool(
                msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
            )
            self.mode = msg.custom_mode
            if self.armed and not self.arm_requested:
                raise RuntimeError("refusing already armed vehicle")
        elif t == "EXTENDED_SYS_STATE":
            self.on_ground = (
                msg.landed_state == mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND
            )
            self.last_state = now
        elif t == "GLOBAL_POSITION_INT" and sysid == 1:
            self.pos = msg
            self.last_pos = now
        elif t == "EKF_STATUS_REPORT" and sysid == 1:
            self.ekf = msg.flags
        elif t == "GPS_RAW_INT" and sysid == 1:
            self.gps_fix = msg.fix_type
        elif t == "RADIO_STATUS":
            self.radio.append(
                (sysid, msg.rssi, msg.remrssi, msg.noise, msg.remnoise, msg.rxerrors)
            )
        elif t == "COMMAND_ACK" and sysid == 1:
            self.acks[msg.command] = msg.result
        elif t == "STATUSTEXT" and sysid == 1:
            self.texts.append(msg.text)
            self.log(f"FC: {msg.text}")

    def verify(self):
        if self.identity != local_identity():
            raise RuntimeError("local SITL or bridge changed")
        if not self.last_hb or time.monotonic() - self.last_hb > 3:
            raise RuntimeError("no fresh FC heartbeat")
        if self.armed and not self.arm_requested:
            raise RuntimeError("unexpected armed state")

    def landed(self, after):
        oldest = min(self.last_hb, self.last_pos, self.last_state)
        return (
            oldest > after
            and time.monotonic() - oldest <= 3
            and self.mode == COPTER["RTL"]
            and self.armed is False
            and self.on_ground
            and self.pos is not None
            and abs(self.pos.relative_alt) <= 1000
        )

    def heartbeat(self):
        if not self.last_hb:
            return
        self.verify()
        self.m.mav.heartbeat_send(
            mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0
        )

    def command(self, cmd, p, tries=8):
        self.acks.pop(cmd, None)
        for i in range(tries):
            self.verify()
            if cmd == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                if self.armed is not False or self.mode != COPTER["GUIDED"]:
                    raise RuntimeError("ARM requires disarmed GUIDED heartbeat")
                self.arm_requested = True
            self.m.mav.command_long_send(1, 1, cmd, i, *p)
            t_end = time.time() + 1.5
            while time.time() < t_end:
                self.pump(0.1)
                if cmd in self.acks:
                    return self.acks[cmd]
            self.heartbeat()
        return None

    def set_mode(self, name, timeout=15):
        want = COPTER[name]
        before = self.hb_fc
        t_end = time.time() + timeout
        while time.time() < t_end:
            self.command(
                mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                (
                    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                    want,
                    0,
                    0,
                    0,
                    0,
                    0,
                ),
                tries=1,
            )
            self.pump(0.5)
            if self.hb_fc > before and self.mode == want:
                return True
        return False

    def wait(self, cond, timeout, step=0.5):
        t_end = time.time() + timeout
        while time.time() < t_end:
            self.pump(step)
            self.heartbeat()
            if cond():
                return True
        return False


def main(throttle=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--alt", type=float, default=15.0)
    ap.add_argument("--turns", type=float, default=1.0)
    ap.add_argument("--label", default="mLRS-software-IQ" if throttle else "")
    a = ap.parse_args()

    try:
        f = Flight(throttle)
    except (RuntimeError, OSError) as exc:
        print(
            "RESULT "
            + json.dumps({"label": a.label, "landed": False, "error": str(exc)}),
            flush=True,
        )
        raise SystemExit(1) from exc
    res = {
        "label": a.label,
        "link": False,
        "ready": False,
        "guided": False,
        "armed": False,
        "takeoff": False,
        "circle": False,
        "turns": 0.0,
        "rtl": False,
        "landed": False,
        "home_dist_m": None,
        "radius": None,
        "max_hb_gap_s": None,
        "error": None,
    }
    try:
        if not f.wait(lambda: f.hb_fc >= 2, 30):
            raise RuntimeError("no FC heartbeat over the link")
        res["link"] = True
        f.log("FC heartbeat over the link")
        f.verify()
        f.m.mav.request_data_stream_send(
            1, 1, mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1
        )
        f.command(
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
            (mavutil.mavlink.MAVLINK_MSG_ID_EXTENDED_SYS_STATE, 500000, 0, 0, 0, 0, 0),
            tries=2,
        )

        if not f.wait(
            lambda: (
                f.pos is not None
                and f.gps_fix >= 3
                and (f.ekf & 0x10)
                and f.on_ground
                and time.monotonic() - min(f.last_pos, f.last_state) <= 3
            ),
            90,
        ):
            raise RuntimeError(f"no position: gps {f.gps_fix} ekf 0x{f.ekf:x}")
        res["ready"] = True
        home = (f.pos.lat / 1e7, f.pos.lon / 1e7)
        f.log(f"position ok, ekf 0x{f.ekf:x}")

        if not f.set_mode("GUIDED"):
            raise RuntimeError(f"GUIDED not accepted, mode {f.mode}")
        res["guided"] = True

        for _ in range(10):
            f.command(
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                (1, 0, 0, 0, 0, 0, 0),
                tries=1,
            )
            if f.wait(lambda: f.armed, 3):
                break
        if not f.armed:
            raise RuntimeError("did not arm")
        res["armed"] = True
        f.log("armed")

        f.command(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, (0, 0, 0, 0, 0, 0, a.alt))
        if not f.wait(
            lambda: f.pos is not None and f.pos.relative_alt / 1000.0 > a.alt * 0.85, 60
        ):
            alt = f.pos.relative_alt / 1000.0 if f.pos else -1
            raise RuntimeError(f"takeoff stalled at {alt:.1f} m")
        res["takeoff"] = True
        f.log(f"at {f.pos.relative_alt / 1000.0:.1f} m")

        # CIRCLE flies around a centre CIRCLE_RADIUS ahead of the vehicle; track the
        # bearing from the estimated centre and integrate it until one full turn is done
        if not f.set_mode("CIRCLE"):
            raise RuntimeError(f"CIRCLE not accepted, mode {f.mode}")
        f.log("circle")
        pts = []
        t_end = (
            time.time() + 120
        )  # 20 m radius at 20 deg/s needs ~18 s per turn plus the run-in
        t_print = 0
        while time.time() < t_end:
            f.pump(0.3)
            f.heartbeat()
            if f.pos is None:
                continue
            pts.append((f.pos.lat / 1e7, f.pos.lon / 1e7))
            if len(pts) < 20:
                continue
            clat = sum(p[0] for p in pts) / len(pts)
            clon = sum(p[1] for p in pts) / len(pts)
            # unwrap the bearing sequence around the running centre
            ang = 0.0
            prev = None
            for lat, lon in pts:
                b = math.atan2(
                    (lat - clat), (lon - clon) * math.cos(math.radians(clat))
                )
                if prev is not None:
                    d = b - prev
                    while d > math.pi:
                        d -= 2 * math.pi
                    while d < -math.pi:
                        d += 2 * math.pi
                    ang += d
                prev = b
            turns = abs(ang) / (2 * math.pi)
            res["turns"] = round(turns, 2)
            if time.time() > t_print:
                r = dist_m(clat, clon, f.pos.lat / 1e7, f.pos.lon / 1e7)
                f.log(
                    f"circle turns={turns:.2f} r={r:.1f} m alt={f.pos.relative_alt / 1000.0:.1f} m"
                )
                t_print = time.time() + 5
            if turns >= a.turns and f.mode == COPTER["CIRCLE"]:
                radii = [dist_m(clat, clon, p[0], p[1]) for p in pts[len(pts) // 3 :]]
                res["radius"] = [round(min(radii), 1), round(max(radii), 1)]
                res["circle"] = True
                break
        if not res["circle"]:
            raise RuntimeError(
                f"circle incomplete, {res['turns']} turns, mode {f.mode}"
            )
        f.log(f"{res['turns']} turns done")

        if not f.set_mode("RTL"):
            raise RuntimeError(f"RTL not accepted, mode {f.mode}")
        res["rtl"] = True
        f.log("RTL")
        rtl_confirmed = time.monotonic()
        if not f.wait(lambda: f.landed(rtl_confirmed), 120):
            raise RuntimeError("no fresh RTL landing and disarm confirmation")
        res["landed"] = True
        res["home_dist_m"] = round(
            dist_m(home[0], home[1], f.pos.lat / 1e7, f.pos.lon / 1e7), 1
        )
        f.log(f"landed by RTL, {res['home_dist_m']} m from home")
    except RuntimeError as e:
        res["error"] = str(e)
        f.log(f"FAIL: {e}")
        if res["armed"] and f.armed:
            try:
                f.set_mode("LAND", timeout=5)
            except RuntimeError as recovery_error:
                f.log(f"LAND unavailable: {recovery_error}")
    finally:
        f.m.close()

    res["max_hb_gap_s"] = round(f.max_hb_gap, 2)
    res["fc_heartbeats"] = f.hb_fc
    res["msgs"] = f.msgs
    if f.radio:
        last = f.radio[-1]
        res["radio_status"] = {
            "sysid": last[0],
            "rssi": last[1],
            "remrssi": last[2],
            "noise": last[3],
            "remnoise": last[4],
            "rxerrors": last[5],
        }
    res["duration_s"] = round(time.time() - f.t0, 1)
    print("RESULT " + json.dumps(res), flush=True)
    if not res["landed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
