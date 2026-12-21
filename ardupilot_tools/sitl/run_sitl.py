#!/usr/bin/env python
'''
*******************************************************
 Copyright (c) MLRS project
 GPL3
 https://www.gnu.org/licenses/gpl-3.0.de.html
*******************************************************
 run_sitl.py
 runs ArduCopter SITL with its SERIAL1 connected to a mLRS receiver
 works on Linux (x86_64) and Windows
 downloads the SITL binary and default parameters on first run
********************************************************
usage:
  python3 run_sitl.py /dev/ttyUSB0     (Linux)
  python run_sitl.py COM5              (Windows)
  python run_sitl.py -h                (all options)
'''
import argparse
import os
import platform
import re
import shutil
import socket
import subprocess
import sys
import threading
import time
import urllib.request


LINUX_BIN_URL = 'https://firmware.ardupilot.org/Copter/stable/SITL_x86_64_linux_gnu/arducopter'
WIN_BIN_URL = 'https://firmware.ardupilot.org/Tools/MissionPlanner/sitl/CopterStable/'
WIN_BIN_FILES = [
    'cygatomic-1.dll', 'cyggcc_s-1.dll', 'cyggcc_s-seh-1.dll', 'cyggomp-1.dll', 'cygiconv-2.dll',
    'cygintl-8.dll', 'cygquadmath-0.dll', 'cygssp-0.dll', 'cygstdc++-6.dll', 'cygwin1.dll',
]
DEFAULT_PARAMS_URL = 'https://raw.githubusercontent.com/ArduPilot/ardupilot/master/Tools/autotest/default_params/copter.parm'
MLRS_PARAMS = 'sitl_mlrs.parm'
WIN_SERIAL1_TCP_PORT = 5872 # Windows: SITL SERIAL1 on this TCP port, bridged to the COM port

IS_WINDOWS = platform.system() == 'Windows'


def download(url, path):
    print('downloading', url)
    with urllib.request.urlopen(url) as r, open(path, 'wb') as f:
        shutil.copyfileobj(r, f)


def install(sitl_dir, update):
    os.makedirs(sitl_dir, exist_ok=True)
    if IS_WINDOWS:
        exe = os.path.join(sitl_dir, 'ArduCopter.exe')
        if update or not os.path.exists(exe):
            download(WIN_BIN_URL + 'ArduCopter.elf', exe) # it's a cygwin exe despite its name
            for f in WIN_BIN_FILES:
                download(WIN_BIN_URL + f, os.path.join(sitl_dir, f))
    else:
        if platform.machine() not in ('x86_64', 'AMD64'):
            sys.exit('error: prebuilt SITL binaries are only available for x86_64')
        exe = os.path.join(sitl_dir, 'arducopter')
        if update or not os.path.exists(exe):
            download(LINUX_BIN_URL, exe)
            os.chmod(exe, 0o755)
    parm = os.path.join(sitl_dir, 'copter.parm')
    if update or not os.path.exists(parm):
        download(DEFAULT_PARAMS_URL, parm)
    shutil.copy(os.path.join(os.path.dirname(os.path.abspath(__file__)), MLRS_PARAMS), sitl_dir)
    return exe


def open_com_port(port, baud):
    # Windows: SITL is a cygwin program. When it opens the COM port itself (--serial1 uart:/dev/ttySn),
    # it can hang in the USB-UART driver; the process then cannot be terminated, and the COM port
    # stays blocked until Windows is restarted. We therefore open the COM port here with pyserial,
    # and connect it to SITL via TCP.
    if not re.fullmatch(r'(?i)com\d+', port):
        sys.exit(f'error: {port} is not a COM port name, expected e.g. COM5')
    try:
        import serial
    except ImportError:
        sys.exit('pyserial is required: python -m pip install pyserial')
    try:
        return serial.Serial(port, baud, timeout=0.05, write_timeout=1)
    except serial.SerialException as e:
        sys.exit(f'error: {e}')


def tcp_serial_bridge(ser, tcp_port, stop):
    # forwards raw bytes between the SITL TCP port and the serial port, reconnects if needed
    while not stop.is_set():
        try:
            sock = socket.create_connection(('127.0.0.1', tcp_port), timeout=2)
        except OSError:
            time.sleep(0.5) # SITL not yet listening
            continue
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        sock.settimeout(0.2)
        lost = threading.Event()

        def serial_to_tcp():
            while not stop.is_set() and not lost.is_set():
                data = ser.read(ser.in_waiting or 1)
                if not data:
                    continue
                try:
                    sock.sendall(data)
                except OSError:
                    lost.set()

        t = threading.Thread(target=serial_to_tcp, daemon=True)
        t.start()
        while not stop.is_set() and not lost.is_set():
            try:
                data = sock.recv(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            if not data:
                break
            ser.write(data)
        lost.set()
        t.join(1)
        sock.close()


def run_linux(cmd, port, args):
    if not os.path.exists(port):
        sys.exit(f'error: {port} not found')
    cmd += ['--serial1', f'uart:{port}:{args.baud}']
    print(' '.join(cmd), flush=True)
    try:
        subprocess.run(cmd, cwd=args.dir)
    except KeyboardInterrupt:
        pass


def run_windows(cmd, port, args):
    ser = open_com_port(port, args.baud)
    cmd += ['--serial1', f'tcp:{WIN_SERIAL1_TCP_PORT}']
    print(' '.join(cmd), flush=True)
    print(f'SERIAL1 tcp:{WIN_SERIAL1_TCP_PORT} <-> {port}@{args.baud}', flush=True)
    stop = threading.Event()
    sitl = subprocess.Popen(cmd, cwd=args.dir)
    bridge = threading.Thread(target=tcp_serial_bridge, args=(ser, WIN_SERIAL1_TCP_PORT, stop), daemon=True)
    bridge.start()
    try:
        while sitl.poll() is None:
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        if sitl.poll() is None:
            sitl.terminate()
            try:
                sitl.wait(5)
            except subprocess.TimeoutExpired:
                sitl.kill()
        bridge.join(2)
        ser.close()


def main():
    parser = argparse.ArgumentParser(description='ArduCopter SITL with SERIAL1 on a mLRS receiver')
    parser.add_argument('port', help='serial port of the mLRS receiver, e.g. /dev/ttyUSB0 or COM5')
    parser.add_argument('--baud', type=int, default=57600, help='must match Rx Ser Baudrate (default 57600)')
    parser.add_argument('--home', default='47.397742,8.545594,488,0', help='lat,lon,alt,heading')
    parser.add_argument('--speedup', type=float, default=1, help='simulation speed factor')
    parser.add_argument('--dir', default=os.path.join(os.path.expanduser('~'), 'mlrs_sitl'),
                        help='working directory for SITL binary, parameters and eeprom (default ~/mlrs_sitl)')
    parser.add_argument('--update', action='store_true', help='download SITL binary and default parameters again')
    parser.add_argument('--wipe', action='store_true', help='wipe the SITL eeprom, i.e. reset all parameters')
    args = parser.parse_args()

    if IS_WINDOWS and not re.fullmatch(r'(?i)com\d+', args.port):
        sys.exit(f'error: {args.port} is not a COM port name, expected e.g. COM5')
    exe = install(args.dir, args.update)
    cmd = [exe, '--model', '+', '--speedup', str(args.speedup), '--home', args.home,
           '--defaults', f'copter.parm,{MLRS_PARAMS}', '--serial0', 'tcp:5760', '-I0']
    if args.wipe:
        cmd.append('-w')
    if IS_WINDOWS:
        run_windows(cmd, args.port, args)
    else:
        run_linux(cmd, args.port, args)


if __name__ == '__main__':
    main()
