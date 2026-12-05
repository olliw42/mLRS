#!/usr/bin/env python3
#*******************************************************
# mLRS serial <-> UDP router
#*******************************************************
# Raw byte forwarding between the mLRS Tx serial port and several UDP clients,
# e.g. QGroundControl on 14550 and a script on 14551.
#
# usage: mlrs_udp_router.py [serial device] [baudrate] [udp port ...]
#   defaults: /dev/ttyUSB1 115200 14550 14551
import socket
import selectors
import sys
import serial

SER_DEV = sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyUSB1'
SER_BAUD = int(sys.argv[2]) if len(sys.argv) > 2 else 115200
OUT_PORTS = [int(p) for p in sys.argv[3:]] or [14550, 14551]
LOCAL_PORT = 14540

outs = [('127.0.0.1', p) for p in OUT_PORTS]

ser = serial.Serial(SER_DEV, SER_BAUD, timeout=0)
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(('127.0.0.1', LOCAL_PORT))
sock.setblocking(False)

sel = selectors.DefaultSelector()
sel.register(ser.fileno(), selectors.EVENT_READ, 'ser')
sel.register(sock, selectors.EVENT_READ, 'udp')
print(f'router {SER_DEV}@{SER_BAUD} <-> udp {OUT_PORTS} (local {LOCAL_PORT})', flush=True)

while True:
    for key, _ in sel.select(timeout=1.0):
        if key.data == 'ser':
            data = ser.read(4096)
            for out in outs:
                try:
                    sock.sendto(data, out)
                except OSError:
                    pass
        else:
            try:
                data, _ = sock.recvfrom(4096)
            except OSError:
                continue # also ICMP port unreachable from a client which is not yet listening
            ser.write(data)
