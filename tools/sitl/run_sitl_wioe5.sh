#!/usr/bin/env bash
#*******************************************************
# ArduCopter SITL connected to a mLRS receiver
#*******************************************************
# SITL SERIAL1 <-> mLRS Rx serial (e.g. Wio-E5 Mini built with MLRS_FEATURE_SERIAL_ON_USB)
# SITL SERIAL0 = tcp:5760, does not wait for a connection
#
# usage: run_sitl_wioe5.sh [rx serial device] [home]
#   env: SITL_DIR (default ~/sitl), SITL_SPEEDUP (default 1)
set -euo pipefail

RX_DEV="${1:-/dev/ttyUSB0}"
HOME_LOC="${2:-47.397742,8.545594,488,0}"
SITL_DIR="${SITL_DIR:-$HOME/sitl}"
SPEEDUP="${SITL_SPEEDUP:-1}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

mkdir -p "$SITL_DIR"
if [ ! -x "$SITL_DIR/arducopter" ]; then
    curl -fsSL -o "$SITL_DIR/arducopter" https://firmware.ardupilot.org/Copter/stable/SITL_x86_64_linux_gnu/arducopter
    chmod +x "$SITL_DIR/arducopter"
fi
if [ ! -f "$SITL_DIR/copter.parm" ]; then
    curl -fsSL -o "$SITL_DIR/copter.parm" https://raw.githubusercontent.com/ArduPilot/ardupilot/master/Tools/autotest/default_params/copter.parm
fi

if [ ! -e "$RX_DEV" ]; then
    echo "error: $RX_DEV not found" >&2
    exit 1
fi

cd "$SITL_DIR"
exec ./arducopter \
    --model + \
    --speedup "$SPEEDUP" \
    --home "$HOME_LOC" \
    --defaults "copter.parm,$SCRIPT_DIR/mlrs.parm" \
    --serial0 tcp:5760 \
    --serial1 "uart:$RX_DEV:57600" \
    -I0
