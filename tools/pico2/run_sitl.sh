#!/usr/bin/env bash
# ArduCopter SITL with SERIAL1 on the Rx probe UART (Pico 2 Rx GP0/GP1, 57600).
# SERIAL0 stays on tcp:5760 for a second GCS / MAVProxy.
#
#   run_sitl.sh [state dir]
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SITL_BIN=${SITL_BIN:-$HOME/mlrs_sitl/arducopter}
COPTER_PARM=${COPTER_PARM:-$HOME/mlrs_sitl/copter.parm}
RX_UART=${RX_UART:-/dev/serial/by-id/usb-Raspberry_Pi_Debugprobe_on_Pico__CMSIS-DAP__E660B440072C1A2A-if01}
STATE=${1:-${TMPDIR:-/tmp}/sitl-pico2}
HOME_LOC=${HOME_LOC:-47.397742,8.545594,488,0}

mkdir -p "$STATE"
cd "$STATE"
exec "$SITL_BIN" \
    --model + \
    --speedup 1 \
    --home "$HOME_LOC" \
    --defaults "$COPTER_PARM,$HERE/sitl_mlrs.parm" \
    --serial0 tcp:5760 \
    --serial1 "uart:$RX_UART:57600" \
    -I0
