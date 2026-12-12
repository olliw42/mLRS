#!/usr/bin/env python3
"""Serial <-> UDP router for the mLRS ground side.

Raw byte forwarding (no MAVLink parsing) between the mLRS Tx serial port
and several UDP clients, e.g. QGroundControl on 14550 and the test
script on 14551. Whatever a client sends goes back to the serial port.

  udp_router.py <serial> <baud> [udp port ...] [--no-dtr] [--stats file]

  default ports 14550 14551. For the Tx USB CDC0 the baud is ignored.
  --no-dtr keeps DTR low, as some Android GCS apps do.
Counts bytes per direction into <stats file> once a second if --stats is given.
"""
import json
import os
import selectors
import socket
import sys
import termios
import time

from cdc import open_port

BAUD = {57600: termios.B57600, 115200: termios.B115200, 230400: termios.B230400}


def main():
    args = sys.argv[1:]
    stats_path = None
    if '--stats' in args:
        i = args.index('--stats')
        stats_path = args[i + 1]
        del args[i:i + 2]
    dtr = '--no-dtr' not in args
    args = [x for x in args if x != '--no-dtr']
    local_port = 14540
    if '--local' in args:
        i = args.index('--local')
        local_port = int(args[i + 1])
        del args[i:i + 2]
    dev, baud = args[0], int(args[1])
    ports = [int(p) for p in args[2:]] or [14550, 14551]

    fd = open_port(dev, dtr=dtr)
    a = termios.tcgetattr(fd)
    a[4] = a[5] = BAUD[baud]
    termios.tcsetattr(fd, termios.TCSANOW, a)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('127.0.0.1', local_port))
    sock.setblocking(False)
    outs = [('127.0.0.1', p) for p in ports]

    sel = selectors.DefaultSelector()
    sel.register(fd, selectors.EVENT_READ, 'ser')
    sel.register(sock, selectors.EVENT_READ, 'udp')
    print(f'router {dev}@{baud} dtr={dtr} <-> udp {ports} (local {local_port})', flush=True)

    cnt = {'ser_to_udp': 0, 'udp_to_ser': 0}
    t_stats = time.time()
    while True:
        for key, _ in sel.select(timeout=0.5):
            if key.data == 'ser':
                try:
                    data = os.read(fd, 4096)
                except BlockingIOError:
                    continue
                cnt['ser_to_udp'] += len(data)
                for out in outs:
                    try:
                        sock.sendto(data, out)
                    except OSError:
                        pass
            else:
                try:
                    data, _ = sock.recvfrom(4096)
                except OSError:
                    continue  # ICMP port unreachable from a client not listening yet
                cnt['udp_to_ser'] += len(data)
                os.write(fd, data)
        if stats_path and time.time() - t_stats > 1.0:
            t_stats = time.time()
            with open(stats_path, 'w') as f:
                json.dump(cnt, f)


if __name__ == '__main__':
    main()
