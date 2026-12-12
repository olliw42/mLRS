#!/usr/bin/env python3
"""Talk to a CDC port without pyserial: raw tty, DTR/RTS on."""
import os, sys, time, tty, fcntl, struct, termios

def open_port(path, dtr=True):
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    tty.setraw(fd)
    if dtr:
        fcntl.ioctl(fd, 0x5416, struct.pack('I', 0x006))  # TIOCMBIS DTR|RTS
    else:
        # Linux raises DTR on open (HUPCL); drop it to behave like a GCS that never sets it
        fcntl.ioctl(fd, 0x5417, struct.pack('I', 0x006))  # TIOCMBIC DTR|RTS
    return fd

def read_for(fd, sec):
    t = time.time(); buf = b''
    while time.time() - t < sec:
        try:
            buf += os.read(fd, 4096)
        except BlockingIOError:
            time.sleep(0.02)
    return buf

def cmd(path, text, wait=1.0):
    fd = open_port(path)
    read_for(fd, 0.3)
    os.write(fd, text.encode())
    out = read_for(fd, wait)
    os.close(fd)
    return out

if __name__ == '__main__':
    port, text = sys.argv[1], sys.argv[2].replace('\\n', '\n')
    wait = float(sys.argv[3]) if len(sys.argv) > 3 else 1.0
    sys.stdout.write(cmd(port, text, wait).decode(errors='replace'))
