#!/usr/bin/env python
'''
*******************************************************
 Copyright (c) MLRS project
 GPL3
 https://www.gnu.org/licenses/gpl-3.0.de.html
*******************************************************
 sitl_test_flight.py
 scripted test flight of ArduCopter SITL over the mLRS link:
 GUIDED, arm, takeoff, goto, RTL, wait for disarm
 expects ArduCopter with system id 1, and the mLRS Tx with system id 51
 works on Linux and Windows, requires pymavlink
********************************************************
usage:
  python3 sitl_test_flight.py                         (Linux, via serial_udp_router.py, udpin:127.0.0.1:14551)
  python sitl_test_flight.py COM7 --baud 115200       (Windows, directly on the Tx serial port)
'''
import argparse
import math
import sys
import time

try:
    from pymavlink import mavutil
except ImportError:
    raise SystemExit('pymavlink is required: python3 -m pip install pymavlink (Windows: python -m pip ...)')

ALT = 20.0
GOTO_N, GOTO_E = 70.0, 70.0
COPTER_MODES = {'GUIDED': 4, 'RTL': 6, 'LAND': 9}

parser = argparse.ArgumentParser(description='ArduCopter SITL test flight over the mLRS link')
parser.add_argument('connection', nargs='?', default='udpin:127.0.0.1:14551',
                    help='MAVLink connection, e.g. udpin:127.0.0.1:14551, /dev/ttyUSB1 or COM7')
parser.add_argument('--baud', type=int, default=115200, help='baudrate if connection is a serial port')
args = parser.parse_args()
m = mavutil.mavlink_connection(args.connection, baud=args.baud, source_system=254, source_component=191)
t_start = time.time()
state = {'pos': None, 'home': None, 'armed': False, 'mode': None, 'radio': None, 'gps': None}
acks = {}

def log(s):
    print(f'[{time.time()-t_start:6.1f}s] {s}', flush=True)

def pump(timeout=0.1):
    t_end = time.time() + timeout
    while True:
        msg = m.recv_match(blocking=True, timeout=max(0.0, t_end - time.time()))
        if msg is None:
            return
        t = msg.get_type()
        sysid, compid = msg.get_srcSystem(), msg.get_srcComponent()
        if t == 'HEARTBEAT' and sysid == 1 and compid == 1:
            state['armed'] = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            state['mode'] = msg.custom_mode
        elif t == 'GLOBAL_POSITION_INT' and sysid == 1:
            state['pos'] = msg
            if state['home'] is None:
                state['home'] = (msg.lat, msg.lon)
        elif t == 'GPS_RAW_INT' and sysid == 1:
            state['gps'] = msg
        elif t == 'RADIO_STATUS' and sysid == 51:
            state['radio'] = msg
        elif t == 'COMMAND_ACK' and sysid == 1:
            acks[msg.command] = msg.result
        elif t == 'STATUSTEXT' and sysid == 1:
            log(f'FC: {msg.text}')
        if time.time() >= t_end:
            return

def heartbeat():
    m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)

def command(cmd, p=(0, 0, 0, 0, 0, 0, 0), name='', tries=10):
    acks.pop(cmd, None)
    for i in range(tries):
        m.mav.command_long_send(1, 1, cmd, i, *p)
        t_end = time.time() + 1.5
        while time.time() < t_end:
            pump(0.1)
            if cmd in acks:
                res = acks[cmd]
                log(f'{name}: ack result={res} ({"ACCEPTED" if res == 0 else "rejected"}) after {i+1} try')
                return res == 0
        heartbeat()
    log(f'{name}: no ack after {tries} tries')
    return False

def set_mode(name):
    return command(mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                   (mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, COPTER_MODES[name], 0, 0, 0, 0, 0), f'mode {name}')

def dist_m(lat1, lon1, lat2, lon2):
    dn = (lat2 - lat1) * 1e-7 * 111319.5
    de = (lon2 - lon1) * 1e-7 * 111319.5 * math.cos(math.radians(lat1 * 1e-7))
    return math.hypot(dn, de)

def status_line(extra=''):
    p, r = state['pos'], state['radio']
    alt = p.relative_alt / 1000 if p else float('nan')
    d = dist_m(*state['home'], p.lat, p.lon) if (p and state['home']) else float('nan')
    rs = f'rssi={r.rssi} rem={r.remrssi} rxerr={r.rxerrors} txbuf={r.txbuf}' if r else 'radio=?'
    log(f'alt={alt:5.1f}m dist={d:6.1f}m armed={int(state["armed"])} mode={state["mode"]} {rs} {extra}')

def wait_until(cond, timeout, every=2.0, label=''):
    t_end = time.time() + timeout
    t_next = 0
    while time.time() < t_end:
        pump(0.2)
        if time.time() > t_next:
            heartbeat(); status_line(label); t_next = time.time() + every
        if cond():
            return True
    return False

log('waiting for vehicle heartbeat over mLRS ...')
m.wait_heartbeat(timeout=30)
while state['pos'] is None or state['gps'] is None:
    heartbeat()
    m.mav.request_data_stream_send(1, 1, mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1)
    pump(1.0)
log(f'vehicle online, gps fix={state["gps"].fix_type} sats={state["gps"].satellites_visible}')

if not set_mode('GUIDED'): sys.exit(1)
armed = False
for _ in range(20):
    if command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, (1, 0, 0, 0, 0, 0, 0), 'arm', tries=3):
        armed = True; break
    pump(2.0)
if not armed: sys.exit(1)
if not command(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, (0, 0, 0, 0, 0, 0, ALT), f'takeoff {ALT:.0f}m'): sys.exit(1)

wait_until(lambda: state['pos'] and state['pos'].relative_alt / 1000 > ALT - 1.0, 60, label='climbing')
log('reached takeoff altitude')

h_lat, h_lon = state['home']
t_lat = int(h_lat + GOTO_N / 111319.5 * 1e7)
t_lon = int(h_lon + GOTO_E / (111319.5 * math.cos(math.radians(h_lat * 1e-7))) * 1e7)
log(f'goto {GOTO_N:.0f}m N, {GOTO_E:.0f}m E ({math.hypot(GOTO_N, GOTO_E):.0f}m)')
def goto_send():
    m.mav.set_position_target_global_int_send(0, 1, 1, mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                                              0b0000111111111000, t_lat, t_lon, ALT, 0, 0, 0, 0, 0, 0, 0, 0)
goto_send()
t_resend = time.time() + 3
def at_target():
    global t_resend
    if time.time() > t_resend: goto_send(); t_resend = time.time() + 3
    p = state['pos']
    return p is not None and dist_m(p.lat, p.lon, t_lat, t_lon) < 2.0
wait_until(at_target, 90, label='flying to target')
log('reached target')
pump(3.0)

if not set_mode('RTL'): set_mode('LAND')
wait_until(lambda: not state['armed'], 180, every=3.0, label='RTL')
status_line('landed and disarmed' if not state['armed'] else 'TIMEOUT')
