#!/usr/bin/env python3
"""Upload and fly a small AUTO mission in ArduCopter SITL, for watching it in a GCS.

Mission: takeoff to --alt, N waypoints on a circle of --radius around the current
position, RTL. The vehicle is armed in GUIDED and switched to AUTO right away, so
DISARM_DELAY (auto-disarm on the ground) never fires.

  sitl_mission.py [--conn tcp:127.0.0.1:5760] [--alt 20] [--radius 40] [--points 6]
"""
import argparse
import math
import time

from pymavlink import mavutil

ap = argparse.ArgumentParser()
ap.add_argument('--conn', default='tcp:127.0.0.1:5760')
ap.add_argument('--alt', type=float, default=20)
ap.add_argument('--radius', type=float, default=40)
ap.add_argument('--points', type=int, default=6)
a = ap.parse_args()

m = mavutil.mavlink_connection(a.conn, source_system=254, source_component=191)
m.wait_heartbeat(timeout=20)
m.mav.request_data_stream_send(1, 1, mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1)
t0 = time.time()


def log(s):
    print(f'[{time.time() - t0:6.1f}s] {s}', flush=True)


pos = m.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=10)
lat0, lon0 = pos.lat / 1e7, pos.lon / 1e7
log(f'home {lat0:.6f} {lon0:.6f}')

F = mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
items = [(mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 0, 0, 0)]  # seq 0 = home, overwritten by the FC
items.append((mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, a.alt))
for i in range(a.points + 1):  # back to the first point closes the circle
    ang = 2 * math.pi * (i % a.points) / a.points
    dn, de = a.radius * math.cos(ang), a.radius * math.sin(ang)
    lat = lat0 + dn / 6371000.0 * 180 / math.pi
    lon = lon0 + de / (6371000.0 * math.cos(math.radians(lat0))) * 180 / math.pi
    items.append((mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, lat, lon, a.alt))
items.append((mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0))

m.mav.mission_clear_all_send(1, 1)
m.recv_match(type='MISSION_ACK', blocking=True, timeout=3)
m.mav.mission_count_send(1, 1, len(items), 0)
sent = set()
while True:
    req = m.recv_match(type=['MISSION_REQUEST_INT', 'MISSION_REQUEST', 'MISSION_ACK'], blocking=True, timeout=5)
    if req is None:
        raise SystemExit('mission upload timed out')
    if req.get_type() == 'MISSION_ACK':
        log(f'mission uploaded, {len(items)} items, ack {req.type}')
        break
    cmd, lat, lon, alt = items[req.seq]
    m.mav.mission_item_int_send(1, 1, req.seq, F, cmd, 0, 1, 0, 0, 0, 0,
                                int(lat * 1e7), int(lon * 1e7), alt, 0)
    sent.add(req.seq)

m.set_mode('GUIDED')
time.sleep(1)
# bench SITL: the copter disarms 2 s after arming while the throttle is low, which can beat
# the takeoff when the EKF is still aligning the yaw; turn auto-disarm off for the run
m.mav.param_set_send(1, 1, b'DISARM_DELAY', 0, mavutil.mavlink.MAV_PARAM_TYPE_INT8)
time.sleep(0.5)
m.mav.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
m.recv_match(type='COMMAND_ACK', blocking=True, timeout=3)
m.set_mode('AUTO')
m.mav.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_MISSION_START, 0, 0, 0, 0, 0, 0, 0, 0)
log('armed, AUTO, mission start')

armed_seen = False
t_end = time.time() + 300
t_print = 0
while time.time() < t_end:
    x = m.recv_match(type=['HEARTBEAT', 'MISSION_CURRENT', 'GLOBAL_POSITION_INT', 'STATUSTEXT'],
                     blocking=True, timeout=1)
    if x is None:
        continue
    k = x.get_type()
    if k == 'STATUSTEXT':
        log(f'FC: {x.text}')
    elif k == 'MISSION_CURRENT' and time.time() > t_print:
        log(f'waypoint {x.seq}')
    elif k == 'GLOBAL_POSITION_INT' and time.time() > t_print:
        log(f'alt {x.relative_alt / 1000:.1f} m')
        t_print = time.time() + 5
    elif k == 'HEARTBEAT' and x.get_srcSystem() == 1 and x.get_srcComponent() == 1:
        armed = bool(x.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        if armed:
            armed_seen = True
        elif armed_seen:
            log('landed and disarmed')
            break
m.mav.param_set_send(1, 1, b'DISARM_DELAY', 2, mavutil.mavlink.MAV_PARAM_TYPE_INT8)
