#!/usr/bin/env python3
"""Throttle the radio stream, then fly a circle through mLRS."""

import math
import socket
import subprocess
import time

from pymavlink import mavutil

KEEP = {
    1: 1000000,    # SYS_STATUS
    24: 1000000,   # GPS_RAW_INT
    30: 500000,    # ATTITUDE
    33: 500000,    # GLOBAL_POSITION_INT
    74: 1000000,   # VFR_HUD
    193: 1000000,  # EKF_STATUS_REPORT
}
DROP = (
    27, 29, 36, 42, 62, 65, 108, 116, 125, 129, 137, 147,
    152, 163, 164, 178, 241, 242, 2, 136,
)


def bridge_port():
    out = subprocess.check_output(["ss", "-ulnp"], text=True)
    ps = subprocess.check_output(["ps", "-eo", "pid,cmd"], text=True)
    pid = None
    for line in ps.splitlines():
        if "mlrs-bridge.py" in line:
            pid = line.split()[0]
            break
    if pid is None:
        raise SystemExit("mlrs bridge is not running")
    for line in out.splitlines():
        if f"pid={pid}," not in line or "127.0.0.1:" not in line:
            continue
        addr = next(part for part in line.split() if part.startswith("127.0.0.1:"))
        return int(addr.rsplit(":", 1)[1])
    raise SystemExit("bridge has no udp socket")


class UdpOut:
    def __init__(self, port):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addr = ("127.0.0.1", port)

    def write(self, data):
        self.sock.sendto(data, self.addr)
        return len(data)

    def flush(self):
        pass


def dist_m(lat1, lon1, lat2, lon2):
    r = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dphi / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * r * math.asin(math.sqrt(a))


def main():
    port = bridge_port()
    print(f"radio bridge udp {port}", flush=True)
    link = mavutil.mavlink_connection("tcp:127.0.0.1:5800", source_system=255, source_component=191)
    hb = link.wait_heartbeat(timeout=15)
    if hb is None:
        raise SystemExit("no heartbeat on serial0")
    sysid, comp = link.target_system, link.target_component
    print(f"vehicle {sysid} state={hb.system_status} mode={hb.custom_mode}", flush=True)

    radio = mavutil.mavlink.MAVLink(UdpOut(port), srcSystem=255, srcComponent=190)

    def cmd(command, p1=0, p2=0, p3=0, p4=0, p5=0, p6=0, p7=0):
        radio.command_long_send(sysid, comp, command, 0, p1, p2, p3, p4, p5, p6, p7)

    def param(name, value):
        radio.param_set_send(sysid, comp, name.encode(), float(value), mavutil.mavlink.MAV_PARAM_TYPE_REAL32)

    def mode(custom):
        cmd(mavutil.mavlink.MAV_CMD_DO_SET_MODE, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, custom)

    for msgid, interval in KEEP.items():
        cmd(mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, msgid, interval)
        time.sleep(0.15)
    for msgid in DROP:
        cmd(mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, msgid, -1)
        time.sleep(0.08)
    param("ARMING_CHECK", 0)
    param("FS_THR_ENABLE", 0)
    param("FLTMODE_CH", 0)
    param("CIRCLE_RADIUS", 1500)
    param("CIRCLE_RATE", 20)
    print("stream trimmed, mode switch off, arming checks off", flush=True)
    link.mav.request_data_stream_send(sysid, comp, mavutil.mavlink.MAV_DATA_STREAM_ALL, 5, 1)

    pos = None
    ekf = 0
    gps_ok = False
    deadline = time.time() + 40
    while time.time() < deadline:
        msg = link.recv_match(
            type=["GLOBAL_POSITION_INT", "EKF_STATUS_REPORT", "GPS_RAW_INT", "STATUSTEXT"],
            blocking=True, timeout=1,
        )
        if msg is None:
            continue
        kind = msg.get_type()
        if kind == "STATUSTEXT" and ("PreArm" in msg.text or "Arm" in msg.text):
            print("status:", msg.text, flush=True)
        elif kind == "EKF_STATUS_REPORT":
            ekf = msg.flags
        elif kind == "GPS_RAW_INT":
            gps_ok = msg.fix_type >= 3
            if gps_ok and pos is None:
                print(f"gps fix {msg.fix_type} sats {msg.satellites_visible}", flush=True)
        elif kind == "GLOBAL_POSITION_INT":
            pos = msg
        if pos is not None and gps_ok and (ekf & 0x10):
            break
    if pos is None or not (ekf & 0x10):
        raise SystemExit(f"no position, ekf flags 0x{ekf:x}")
    lat = pos.lat / 1e7
    lon = pos.lon / 1e7
    print(f"ready lat {lat:.6f} lon {lon:.6f} ekf 0x{ekf:x}", flush=True)

    link.mav.param_set_send(
        sysid, comp, b"FLTMODE_CH", 0, mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
    )
    guided = False
    msg = None
    deadline = time.time() + 12
    while time.time() < deadline:
        mode(4)
        msg = link.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
        if msg is not None and msg.custom_mode == 4:
            guided = True
            break
    if not guided:
        seen = msg.custom_mode if msg is not None else "none"
        raise SystemExit(f"stayed in mode {seen}")
    print("guided", flush=True)

    radio.command_long_send(
        sysid, comp, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0, 1, 21196, 0, 0, 0, 0, 0,
    )
    armed = False
    deadline = time.time() + 20
    while time.time() < deadline:
        msg = link.recv_match(type=["HEARTBEAT", "STATUSTEXT"], blocking=True, timeout=1)
        if msg is None:
            continue
        if msg.get_type() == "STATUSTEXT":
            print("status:", msg.text, flush=True)
        elif msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
            armed = True
            break
    if not armed:
        raise SystemExit("did not arm")
    print("armed", flush=True)

    cmd(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 15)
    print("takeoff 15 m", flush=True)
    alt = 0.0
    deadline = time.time() + 45
    while time.time() < deadline:
        msg = link.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=2)
        if msg is None:
            continue
        alt = msg.relative_alt / 1000.0
        print(f"climb {alt:.1f}", flush=True)
        if alt > 12:
            break
    if alt < 12:
        raise SystemExit(f"climb failed at {alt:.1f} m")

    mode(7)
    print("circle mode, radius 15 m, 20 deg/s", flush=True)

    samples = []
    t0 = time.time()
    next_print = 0.0
    while time.time() - t0 < 50:
        msg = link.recv_match(type=["GLOBAL_POSITION_INT", "STATUSTEXT", "HEARTBEAT"], blocking=True, timeout=2)
        if msg is None:
            continue
        kind = msg.get_type()
        if kind == "STATUSTEXT":
            print("status:", msg.text, flush=True)
            continue
        if kind == "HEARTBEAT":
            continue
        alt = msg.relative_alt / 1000.0
        radius = dist_m(lat, lon, msg.lat / 1e7, msg.lon / 1e7)
        now = time.time() - t0
        samples.append((round(now, 1), round(alt, 1), round(radius, 1)))
        if now >= next_print:
            print(f"circle t={now:.0f} alt={alt:.1f} r={radius:.1f} mode={link.flightmode}", flush=True)
            next_print = now + 2

    mode(9)
    print("land", flush=True)
    landed = False
    deadline = time.time() + 45
    while time.time() < deadline:
        msg = link.recv_match(type=["GLOBAL_POSITION_INT", "HEARTBEAT"], blocking=True, timeout=2)
        if msg is None:
            continue
        if msg.get_type() == "GLOBAL_POSITION_INT":
            alt = msg.relative_alt / 1000.0
            print(f"descent {alt:.1f}", flush=True)
            if alt < 0.8:
                landed = True
                break
        elif not (msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
            landed = True
            break

    radii = [s[2] for s in samples if s[0] > 15]
    if radii:
        print(
            f"RESULT landed={landed} points={len(samples)} radius {min(radii):.1f}-{max(radii):.1f} m",
            flush=True,
        )
    else:
        print(f"RESULT landed={landed} no circle samples", flush=True)


if __name__ == "__main__":
    main()
