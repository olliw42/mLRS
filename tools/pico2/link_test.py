#!/usr/bin/env python3
"""Byte-exact test over the radio link between two serial ports.

  link_test.py                      Tx CDC0 <-> Rx CDC0 (Ser Port = serial)
  link_test.py --uart               probe UARTs on GP0/GP1 (Ser Port = serial2)
  link_test.py A B [baudA baudB]    any two ports

Rx Ser Link Mode must be transparent. Sends a pattern each way at a
fixed rate and checks what arrives on the other side.
"""
import glob
import os
import sys
import termios
import time

from cdc import open_port, read_for

TX_PROBE_UART = '/dev/serial/by-id/usb-Raspberry_Pi_Debug_Probe__CMSIS-DAP__E6647C7403571D2C-if01'
RX_PROBE_UART = '/dev/serial/by-id/usb-Raspberry_Pi_Debugprobe_on_Pico__CMSIS-DAP__E660B440072C1A2A-if01'

BAUD = {57600: termios.B57600, 115200: termios.B115200, 230400: termios.B230400}


def cdc_port(role, itf):
    g = glob.glob(f'/dev/serial/by-id/usb-mLRS_Pico2_Core2021_{role}_*-if0{itf}')
    if len(g) != 1:
        sys.exit(f'{role} if0{itf}: found {g}')
    return g[0]


def open_baud(path, baud):
    fd = open_port(path)
    if baud:
        a = termios.tcgetattr(fd)
        a[4] = a[5] = BAUD[baud]
        termios.tcsetattr(fd, termios.TCSANOW, a)
    return fd


def run(src, dst, label, total=4000, chunk=40, rate_bps=3000, bsrc=None, bdst=None):
    payload = bytes((i * 7 + 13) & 0xFF for i in range(total))
    fs, fd = open_baud(src, bsrc), open_baud(dst, bdst)
    read_for(fs, 0.3)
    read_for(fd, 0.3)
    got = b''
    t0 = time.time()
    for i in range(0, total, chunk):
        os.write(fs, payload[i:i + chunk])
        time.sleep(chunk / rate_bps)
        try:
            got += os.read(fd, 4096)
        except BlockingIOError:
            pass
    got += read_for(fd, 2.5)
    dt = time.time() - t0
    os.close(fs)
    os.close(fd)
    ok = got == payload
    pre = 0
    while pre < min(len(got), len(payload)) and got[pre] == payload[pre]:
        pre += 1
    print(f'{label}: sent {total} B, got {len(got)} B, identical={ok}, '
          f'matching prefix {pre} B, {total / dt:.0f} B/s', flush=True)
    return ok


if __name__ == '__main__':
    args = sys.argv[1:]
    if args[:1] == ['--uart']:
        a, b, ba, bb = TX_PROBE_UART, RX_PROBE_UART, 115200, 57600
        la, lb = 'Tx UART', 'Rx UART'
    elif len(args) >= 2:
        a, b = args[0], args[1]
        ba = int(args[2]) if len(args) > 2 else None
        bb = int(args[3]) if len(args) > 3 else None
        la, lb = a, b
    else:
        a, b, ba, bb = cdc_port('Tx', 0), cdc_port('Rx', 0), None, None
        la, lb = 'Tx CDC0', 'Rx CDC0'
    r1 = run(a, b, f'{la} -> radio -> {lb}', bsrc=ba, bdst=bb)
    r2 = run(b, a, f'{lb} -> radio -> {la}', bsrc=bb, bdst=ba)
    sys.exit(0 if r1 and r2 else 1)
