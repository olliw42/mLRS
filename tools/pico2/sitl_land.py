#!/usr/bin/env python3
"""LAND the SITL copter and wait until it disarms.  sitl_land.py [--conn tcp:127.0.0.1:5760]"""
import argparse
import time

from pymavlink import mavutil

ap = argparse.ArgumentParser()
ap.add_argument('--conn', default='tcp:127.0.0.1:5760')
a = ap.parse_args()

m = mavutil.mavlink_connection(a.conn, source_system=254, source_component=191)
m.wait_heartbeat(timeout=10)
m.set_mode('LAND')
t = time.time()
while time.time() - t < 90:
    h = m.recv_match(type='HEARTBEAT', blocking=True, timeout=2)
    if h and h.get_srcSystem() == 1 and h.get_srcComponent() == 1:
        if not (h.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
            print(f'disarmed after {time.time() - t:.0f} s')
            break
