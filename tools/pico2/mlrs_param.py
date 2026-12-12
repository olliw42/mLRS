#!/usr/bin/env python3
"""Set mLRS Tx/Rx parameters over MAVLink (the Tx's own component 51/68), then PSTORE.

Works through any Tx serial port with a MAVLink GCS link, e.g. the router on the Tx
UART (udpin:127.0.0.1:14552 after udp_router.py ... 14552). The Tx sends the Rx
settings over the link before storing, like 'pstore' in the CLI.

  mlrs_param.py RF_BAND=2 MODE=1 [--conn udpin:127.0.0.1:14552] [--no-store]
  mlrs_param.py --get RF_BAND MODE
"""
import argparse
import time

from pymavlink import mavutil

ap = argparse.ArgumentParser()
ap.add_argument('sets', nargs='*')
ap.add_argument('--conn', default='udpin:127.0.0.1:14552')
ap.add_argument('--get', nargs='*', default=[])
ap.add_argument('--no-store', action='store_true')
a = ap.parse_args()

m = mavutil.mavlink_connection(a.conn, source_system=255, source_component=190)
t_end = time.time() + 20
while time.time() < t_end:
    hb = m.recv_match(type='HEARTBEAT', blocking=True, timeout=1)
    if hb and hb.get_srcComponent() == 68:
        break
    m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
else:
    raise SystemExit('no heartbeat from the mLRS Tx component (68)')
sysid = hb.get_srcSystem()
print(f'mLRS Tx component {sysid}/68')


def read(name):
    for _ in range(5):
        m.mav.param_request_read_send(sysid, 68, name.encode(), -1)
        t = time.time() + 1.5
        while time.time() < t:
            r = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=0.3)
            if r and r.get_srcComponent() == 68 and r.param_id == name:
                return r.param_value
    return None


for name in a.get:
    print(f'{name} = {read(name)}')

for s in a.sets:
    name, val = s.split('=')
    val = float(val)
    for _ in range(5):
        m.mav.param_set_send(sysid, 68, name.encode(), val, mavutil.mavlink.MAV_PARAM_TYPE_UINT8)
        r = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=1.5)
        while r and not (r.get_srcComponent() == 68 and r.param_id == name):
            r = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=1.5)
        if r:
            print(f'{name} -> {r.param_value}')
            break

if a.sets and not a.no_store:
    m.mav.param_set_send(sysid, 68, b'PSTORE', 1, mavutil.mavlink.MAV_PARAM_TYPE_UINT8)
    print('PSTORE sent; Tx and Rx store and restart')
