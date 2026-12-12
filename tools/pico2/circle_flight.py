#!/usr/bin/env python3
"""One SITL circle flight over the mLRS link, run through a ground station.

ArduCopter SITL (SERIAL1 = Rx probe UART) ~ radio ~ Tx -> udp_router -> 14551 (this script)
                                                                 \\-> 14550 (QGC)

GUIDED, arm, takeoff, CIRCLE until one full turn is done, RTL, wait for disarm.
All commands go through the link. Prints one JSON line with the result.

  circle_flight.py [--conn udpin:127.0.0.1:14551] [--alt 15] [--turns 1]
"""
import argparse
import json
import math
import time

from pymavlink import mavutil

COPTER = {'GUIDED': 4, 'RTL': 6, 'CIRCLE': 7, 'LAND': 9}


def dist_m(lat1, lon1, lat2, lon2):
    r = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    a = (math.sin(math.radians(lat2 - lat1) / 2) ** 2
         + math.cos(p1) * math.cos(p2) * math.sin(math.radians(lon2 - lon1) / 2) ** 2)
    return 2 * r * math.asin(math.sqrt(a))


class Flight:
    def __init__(self, conn):
        self.m = mavutil.mavlink_connection(conn, source_system=254, source_component=191)
        self.t0 = time.time()
        self.armed = False
        self.mode = None
        self.pos = None
        self.ekf = 0
        self.gps_fix = 0
        self.radio = []      # RADIO_STATUS from the mLRS Tx (sysid 51) or the Rx
        self.acks = {}
        self.texts = []
        self.hb_fc = 0
        self.last_hb = 0.0
        self.max_hb_gap = 0.0
        self.msgs = 0

    def log(self, s):
        print(f'[{time.time() - self.t0:6.1f}s] {s}', flush=True)

    def pump(self, timeout=0.1):
        t_end = time.time() + timeout
        while True:
            left = t_end - time.time()
            msg = self.m.recv_match(blocking=True, timeout=max(0.0, left))
            if msg is not None:
                self.handle(msg)
            if time.time() >= t_end:
                return

    def handle(self, msg):
        t = msg.get_type()
        if t == 'BAD_DATA':
            return
        self.msgs += 1
        sysid = msg.get_srcSystem()
        if t == 'HEARTBEAT' and sysid == 1 and msg.get_srcComponent() == 1:
            now = time.time()
            if self.last_hb:
                self.max_hb_gap = max(self.max_hb_gap, now - self.last_hb)
            self.last_hb = now
            self.hb_fc += 1
            self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            self.mode = msg.custom_mode
        elif t == 'GLOBAL_POSITION_INT' and sysid == 1:
            self.pos = msg
        elif t == 'EKF_STATUS_REPORT' and sysid == 1:
            self.ekf = msg.flags
        elif t == 'GPS_RAW_INT' and sysid == 1:
            self.gps_fix = msg.fix_type
        elif t == 'RADIO_STATUS':
            self.radio.append((sysid, msg.rssi, msg.remrssi, msg.noise, msg.remnoise, msg.rxerrors))
        elif t == 'COMMAND_ACK' and sysid == 1:
            self.acks[msg.command] = msg.result
        elif t == 'STATUSTEXT' and sysid == 1:
            self.texts.append(msg.text)
            self.log(f'FC: {msg.text}')

    def heartbeat(self):
        self.m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)

    def command(self, cmd, p, tries=8):
        self.acks.pop(cmd, None)
        for i in range(tries):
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
        t_end = time.time() + timeout
        while time.time() < t_end:
            self.command(mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                         (mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, want, 0, 0, 0, 0, 0), tries=1)
            self.pump(0.5)
            if self.mode == want:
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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--conn', default='udpin:127.0.0.1:14551')
    ap.add_argument('--alt', type=float, default=15.0)
    ap.add_argument('--turns', type=float, default=1.0)
    ap.add_argument('--circle', type=float, default=None, help='ignored, kept for old callers')
    ap.add_argument('--label', default='')
    a = ap.parse_args()

    f = Flight(a.conn)
    res = {'label': a.label, 'link': False, 'ready': False, 'guided': False, 'armed': False,
           'takeoff': False, 'circle': False, 'turns': 0.0, 'rtl': False, 'landed': False, 'home_dist_m': None,
           'radius': None, 'max_hb_gap_s': None,
           'error': None}
    try:
        if not f.wait(lambda: f.hb_fc >= 2, 30):
            raise RuntimeError('no FC heartbeat over the link')
        res['link'] = True
        f.log('FC heartbeat over the link')
        f.m.mav.request_data_stream_send(1, 1, mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1)

        if not f.wait(lambda: f.pos is not None and f.gps_fix >= 3 and (f.ekf & 0x10), 90):
            raise RuntimeError(f'no position: gps {f.gps_fix} ekf 0x{f.ekf:x}')
        res['ready'] = True
        home = (f.pos.lat / 1e7, f.pos.lon / 1e7)
        f.log(f'position ok, ekf 0x{f.ekf:x}')

        if not f.set_mode('GUIDED'):
            raise RuntimeError(f'GUIDED not accepted, mode {f.mode}')
        res['guided'] = True

        for _ in range(10):
            f.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, (1, 0, 0, 0, 0, 0, 0), tries=1)
            if f.wait(lambda: f.armed, 3):
                break
        if not f.armed:
            raise RuntimeError('did not arm')
        res['armed'] = True
        f.log('armed')

        f.command(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, (0, 0, 0, 0, 0, 0, a.alt))
        if not f.wait(lambda: f.pos is not None and f.pos.relative_alt / 1000.0 > a.alt * 0.85, 60):
            alt = f.pos.relative_alt / 1000.0 if f.pos else -1
            raise RuntimeError(f'takeoff stalled at {alt:.1f} m')
        res['takeoff'] = True
        f.log(f'at {f.pos.relative_alt / 1000.0:.1f} m')

        # CIRCLE flies around a centre CIRCLE_RADIUS ahead of the vehicle; track the
        # bearing from the estimated centre and integrate it until one full turn is done
        if not f.set_mode('CIRCLE'):
            raise RuntimeError(f'CIRCLE not accepted, mode {f.mode}')
        f.log('circle')
        pts = []
        t_end = time.time() + 120  # 20 m radius at 20 deg/s needs ~18 s per turn plus the run-in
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
                b = math.atan2((lat - clat), (lon - clon) * math.cos(math.radians(clat)))
                if prev is not None:
                    d = b - prev
                    while d > math.pi:
                        d -= 2 * math.pi
                    while d < -math.pi:
                        d += 2 * math.pi
                    ang += d
                prev = b
            turns = abs(ang) / (2 * math.pi)
            res['turns'] = round(turns, 2)
            if time.time() > t_print:
                r = dist_m(clat, clon, f.pos.lat / 1e7, f.pos.lon / 1e7)
                f.log(f'circle turns={turns:.2f} r={r:.1f} m alt={f.pos.relative_alt / 1000.0:.1f} m')
                t_print = time.time() + 5
            if turns >= a.turns and f.mode == COPTER['CIRCLE']:
                radii = [dist_m(clat, clon, p[0], p[1]) for p in pts[len(pts) // 3:]]
                res['radius'] = [round(min(radii), 1), round(max(radii), 1)]
                res['circle'] = True
                break
        if not res['circle']:
            raise RuntimeError(f'circle incomplete, {res["turns"]} turns, mode {f.mode}')
        f.log(f'{res["turns"]} turns done')

        if not f.set_mode('RTL'):
            raise RuntimeError(f'RTL not accepted, mode {f.mode}')
        res['rtl'] = True
        f.log('RTL')
        if not f.wait(lambda: not f.armed, 120):
            raise RuntimeError('did not disarm after RTL')
        res['landed'] = True
        res['home_dist_m'] = round(dist_m(home[0], home[1], f.pos.lat / 1e7, f.pos.lon / 1e7), 1)
        f.log(f'landed by RTL, {res["home_dist_m"]} m from home')
    except RuntimeError as e:
        res['error'] = str(e)
        f.log(f'FAIL: {e}')
        if f.armed:
            f.set_mode('LAND', timeout=5)

    res['max_hb_gap_s'] = round(f.max_hb_gap, 2)
    res['fc_heartbeats'] = f.hb_fc
    res['msgs'] = f.msgs
    if f.radio:
        last = f.radio[-1]
        res['radio_status'] = {'sysid': last[0], 'rssi': last[1], 'remrssi': last[2],
                               'noise': last[3], 'remnoise': last[4], 'rxerrors': last[5]}
    res['duration_s'] = round(time.time() - f.t0, 1)
    print('RESULT ' + json.dumps(res), flush=True)


if __name__ == '__main__':
    main()
