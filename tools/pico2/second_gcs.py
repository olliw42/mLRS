#!/usr/bin/env python3
"""Second ground station on another port: counts what arrives and sends its own GCS traffic.

Used to check that the mLRS Tx router serves two ports at once (Tx Ser Port + Tx Ser Port2).
Listens on a UDP port fed by a second udp_router.py, sends a GCS HEARTBEAT (sysid 253)
every second and asks for AUTOPILOT_VERSION every 5 s. Writes counters as JSON to --out.

  second_gcs.py --conn udpin:127.0.0.1:14552 --out gcs2.json
"""
import argparse
import collections
import json
import time

from pymavlink import mavutil

ap = argparse.ArgumentParser()
ap.add_argument('--conn', default='udpin:127.0.0.1:14552')
ap.add_argument('--out', default='gcs2.json')
a = ap.parse_args()

m = mavutil.mavlink_connection(a.conn, source_system=253, source_component=190)
cnt = collections.Counter()
acks = collections.Counter()
last = {}
t_hb = t_req = t_out = 0.0
t0 = time.time()
while True:
    msg = m.recv_match(blocking=True, timeout=0.2)
    now = time.time()
    if msg is not None and msg.get_type() != 'BAD_DATA':
        t = msg.get_type()
        cnt[f'{msg.get_srcSystem()}:{t}'] += 1
        if t == 'HEARTBEAT' and msg.get_srcSystem() == 1:
            last['fc_hb'] = round(now - t0, 1)
            last['fc_mode'] = msg.custom_mode
            last['fc_armed'] = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        elif t == 'GLOBAL_POSITION_INT':
            last['alt_m'] = round(msg.relative_alt / 1000.0, 1)
        elif t == 'AUTOPILOT_VERSION':
            last['autopilot_version_t'] = round(now - t0, 1)
        elif t == 'COMMAND_ACK' and msg.get_srcSystem() == 1:
            acks[f'{msg.command}:{msg.result}'] += 1
    if m.target_system and now - t_hb > 1.0:  # target known once something arrived
        t_hb = now
        m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
    if m.target_system and now - t_req > 5.0:
        t_req = now
        m.mav.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0, 148, 0, 0, 0, 0, 0, 0)
    if now - t_out > 1.0:
        t_out = now
        with open(a.out, 'w') as f:
            json.dump({'t': round(now - t0, 1), 'last': last, 'acks_to_gcs2': acks,
                       'counts': dict(cnt.most_common(25))}, f)
