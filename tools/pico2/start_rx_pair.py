#!/usr/bin/env python3
"""Put the mLRS receiver into bind mode with MAV_CMD_START_RX_PAIR.

The Rx handles this command only when it comes from the flight controller side
(its serial port), not over the radio: ArduPilot never routes a message back out of
the channel it came in on. So the GCS must talk to the FC directly, e.g. SITL
SERIAL0 tcp:5760 (or a real FC over USB). Note the Tx answers with DENIED for the
same sysid/compid (51/68) when the command is sent over the link.

Target sysid 51 (+ Rx MavlinkSystemID), compid 68, param7 = 1234321, sent twice:
confirmation = 1 arms it, confirmation = 2 executes it (bind starts ~1 s later).

  start_rx_pair.py [--conn tcp:127.0.0.1:5760] [--sysid 51]
"""
import argparse
import time

from pymavlink import mavutil

MAGIC = 1234321

ap = argparse.ArgumentParser()
ap.add_argument('--conn', default='tcp:127.0.0.1:5760')
ap.add_argument('--sysid', type=int, default=51)
a = ap.parse_args()

m = mavutil.mavlink_connection(a.conn, source_system=254, source_component=191)
m.wait_heartbeat(timeout=20)
print('link up, heartbeat from', m.target_system, flush=True)

cmd = mavutil.mavlink.MAV_CMD_START_RX_PAIR
for conf in (1, 2):
    acks = []
    for _ in range(5):
        m.mav.command_long_send(a.sysid, mavutil.mavlink.MAV_COMP_ID_TELEMETRY_RADIO, cmd, conf,
                                0, 0, 0, 0, 0, 0, MAGIC)
        t_end = time.time() + 1.0
        while time.time() < t_end:
            msg = m.recv_match(type='COMMAND_ACK', blocking=True, timeout=0.2)
            if msg and msg.command == cmd:
                acks.append((msg.get_srcSystem(), msg.get_srcComponent(), msg.result))
        if any(x[2] == 0 for x in acks):  # ACCEPTED from the Rx
            break
    print(f'confirmation {conf}: acks {acks}', flush=True)
