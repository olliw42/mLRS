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
  python run_sitl.py /dev/ttyUSB0      (Linux)
  python run_sitl.py COM5              (Windows)
  python run_sitl.py -h                (all options)
'''
import argparse
import os
import platform
import re
import shutil
import subprocess
import sys
import urllib.request


LINUX_BIN_URL = 'https://firmware.ardupilot.org/Copter/stable/SITL_x86_64_linux_gnu/arducopter'
WIN_BIN_URL = 'https://firmware.ardupilot.org/Tools/MissionPlanner/sitl/CopterStable/'
WIN_BIN_FILES = [
    'cygatomic-1.dll', 'cyggcc_s-1.dll', 'cyggcc_s-seh-1.dll', 'cyggomp-1.dll', 'cygiconv-2.dll',
    'cygintl-8.dll', 'cygquadmath-0.dll', 'cygssp-0.dll', 'cygstdc++-6.dll', 'cygwin1.dll',
]
DEFAULT_PARAMS_URL = 'https://raw.githubusercontent.com/ArduPilot/ardupilot/master/Tools/autotest/default_params/copter.parm'
MLRS_PARAMS = 'sitl_mlrs.parm'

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


def sitl_uart(port):
    # SITL on Windows is a cygwin program, which names COMn as /dev/ttyS(n-1)
    if IS_WINDOWS:
        m = re.fullmatch(r'(?i)com(\d+)', port)
        if not m:
            sys.exit(f'error: {port} is not a COM port name, expected e.g. COM5')
        return f'/dev/ttyS{int(m.group(1)) - 1}'
    if not os.path.exists(port):
        sys.exit(f'error: {port} not found')
    return port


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

    uart = sitl_uart(args.port)
    exe = install(args.dir, args.update)
    cmd = [exe, '--model', '+', '--speedup', str(args.speedup), '--home', args.home,
           '--defaults', f'copter.parm,{MLRS_PARAMS}',
           '--serial0', 'tcp:5760', '--serial1', f'uart:{uart}:{args.baud}', '-I0']
    if args.wipe:
        cmd.append('-w')
    print(' '.join(cmd), flush=True)
    try:
        subprocess.run(cmd, cwd=args.dir)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
