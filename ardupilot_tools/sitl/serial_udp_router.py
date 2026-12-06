#!/usr/bin/env python
'''
*******************************************************
 Copyright (c) MLRS project
 GPL3
 https://www.gnu.org/licenses/gpl-3.0.de.html
*******************************************************
 serial_udp_router.py
 forwards raw bytes between the serial port of a mLRS transmitter and several UDP ports,
 so that a ground control station and a script can use the link at the same time
 works on Linux and Windows
********************************************************
usage:
  python3 serial_udp_router.py /dev/ttyUSB1             (Linux)
  python serial_udp_router.py COM7 --baud 115200        (Windows)
  default UDP ports are 14550 (GCS) and 14551 (sitl_test_flight.py)
'''
import argparse
import socket
import threading
import time

try:
    import serial
except ImportError:
    raise SystemExit('pyserial is required: python3 -m pip install pyserial (Windows: python -m pip ...)')


LOCAL_PORT = 14540


def serial_to_udp(ser, sock, outs):
    while True:
        data = ser.read(ser.in_waiting or 1)
        if not data:
            continue
        for out in outs:
            try:
                sock.sendto(data, out)
            except OSError:
                pass


def udp_to_serial(ser, sock):
    while True:
        try:
            data, _ = sock.recvfrom(4096)
        except OSError:
            continue # e.g. port unreachable, when a client is not yet listening
        ser.write(data)


def main():
    parser = argparse.ArgumentParser(description='mLRS Tx serial <-> UDP router')
    parser.add_argument('port', help='serial port of the mLRS transmitter, e.g. /dev/ttyUSB1 or COM7')
    parser.add_argument('--baud', type=int, default=115200, help='must match Tx Ser Baudrate (default 115200)')
    parser.add_argument('--udp', type=int, nargs='+', default=[14550, 14551], help='UDP ports to send to')
    args = parser.parse_args()

    ser = serial.Serial(args.port, args.baud, timeout=0.05)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('127.0.0.1', LOCAL_PORT))
    outs = [('127.0.0.1', p) for p in args.udp]

    threading.Thread(target=serial_to_udp, args=(ser, sock, outs), daemon=True).start()
    threading.Thread(target=udp_to_serial, args=(ser, sock), daemon=True).start()
    print(f'router {args.port}@{args.baud} <-> udp {args.udp} (local {LOCAL_PORT}), Ctrl-C to stop', flush=True)
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
