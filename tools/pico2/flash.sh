#!/usr/bin/env bash
# Flash / reset the Pico 2 boards over the two debug probes.
#
#   flash.sh tx|rx|both [build dir]   program + full chip reset
#   flash.sh reset tx|rx|both         full chip reset only
#
# The reset writes PSM WDSEL (everything except the oscillators) and then
# triggers the watchdog, as watchdog_reboot() does. A bare WATCHDOG_CTRL
# trigger or OpenOCD "reset run" can leave core 1 parked in the bootrom,
# and USB (TinyUSB on core 1) never enumerates.
set -euo pipefail

TX_PROBE=${TX_PROBE:-E6647C7403571D2C}   # serial of the probe on the Tx board
RX_PROBE=${RX_PROBE:-E660B440072C1A2A}   # serial of the probe on the Rx board
BUILD=${BUILD:-$(cd "$(dirname "$0")" && pwd)/build}
OO=${OO:-$HOME/.pico-sdk/openocd/0.12.0+dev}
# openocd of the pico-sdk vscode extension may need libhidapi-hidraw.so.0 from OCD_LIBS
export LD_LIBRARY_PATH=${OCD_LIBS:-$HOME/.local/lib/ocd}${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}

ocd() {
    timeout 90 "$OO/openocd" -s "$OO/scripts" -f interface/cmsis-dap.cfg \
        -c "adapter serial $1; adapter speed 5000" "${@:2}"
}

chip_reset() {
    ocd "$1" -c "set USE_CORE 0" -f target/rp2350.cfg \
        -c "init; write_memory 0x40018008 32 0x01fffff3; write_memory 0x400d8000 32 0x80000000; shutdown" \
        >/dev/null 2>&1
}

program() {
    local probe=$1 elf=$2
    ocd "$probe" -f target/rp2350.cfg -c "program $elf verify; shutdown" 2>&1 | grep -E "Verified|Error" || true
    chip_reset "$probe"
}

roles() {
    case "$1" in
        tx) echo tx ;; rx) echo rx ;; both) echo "tx rx" ;;
        *) echo "unknown role $1" >&2; exit 2 ;;
    esac
}

probe_of() { [ "$1" = tx ] && echo $TX_PROBE || echo $RX_PROBE; }

if [ "${1:-}" = reset ]; then
    for r in $(roles "${2:-both}"); do chip_reset "$(probe_of $r)"; done
else
    BUILD=${2:-$BUILD}
    for r in $(roles "${1:-both}"); do
        echo "$r: $(program "$(probe_of $r)" "$BUILD/mlrs-$r-pico2-core2021.elf")"
    done
fi

# wait for the USB devices to drop off and come back after the reset
sleep 3
for _ in $(seq 1 30); do
    n=$(ls /dev/serial/by-id/ 2>/dev/null | grep -c 'mLRS_Pico2_Core2021_.*-if00' || true)
    [ "$n" -ge 2 ] && break
    sleep 0.5
done
ls /dev/serial/by-id/ | grep mLRS_Pico2 || echo "no mLRS USB devices"
