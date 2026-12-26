# mLRS two-SDR packet bench

Host-side V1 frame test, not the live Tx or Rx firmware. `frames.cpp` uses the real packed structures in `frame_types.h` and FastMavlink CRC routines, generating deterministic normal frames with a synthetic bench ID, privacy off, no commands. ETH sends 91-byte Tx frames with changing RC data and 64 serial bytes. USB sends 91-byte Rx frames with 82 serial bytes. The demodulator receives no expected payload. After checking sync, type, length, CRC1 (Tx) and CRC, compare every byte and the ordering. Received I/Q is buffered during transmission and decoded afterwards. The packet bench does not implement binding, hopping or ARQ. Separate scripts below support local simulator tests.

## Setup

Requires Python 3.11+, NumPy, SciPy, pymavlink for the SITL tests, g++ and libiio 0.26 Python bindings for hardware. The public PHY submodule is pinned to version 0.2.0. From the repository root:

```sh
git submodule update --init -- mLRS/modules/fastmavlink tools/sdr/lora_flrc_sdr
cd tools/sdr
g++ -std=c++17 -Wall -Werror -O2 -shared -fPIC frames.cpp -o frames.so
export OPENBLAS_NUM_THREADS=1
python -m unittest -q
```

## Local SITL and QGroundControl (no RF)

The SITL tools require Linux with readable `/proc` socket and process information. Run the bridge and `arducopter` as the same user, with the exact simulator options below. Use only a dedicated simulator. The bridge checks the simulator endpoint before forwarding commands. These local checks are not authentication. The flight test requires fresh position, RTL, on-ground and disarmed telemetry to confirm landing.

Install pymavlink in addition to the dependencies above. The bridge takes SERIAL0 from a dedicated local ArduCopter SITL, fragments the actual byte stream into normal V1 frames, synthesizes and decodes each waveform in memory, verifies each decoded frame and forwards MAVLink in both directions. No slot pacing, radio impairments, ARQ or hopping. This is not a hardware test. Use a fresh simulation directory with no other vehicles or GCS links. From tools/sdr in separate shells:

```sh
OPENBLAS_NUM_THREADS=1 python sitl_bridge.py 2440-50
# Set SITL_BIN and COPTER_PARM to absolute paths first.
HERE=$PWD; cd "$(mktemp -d)"
"$SITL_BIN" --model + --speedup 1 --home 47.397742,8.545594,488,0 \
  --defaults "$COPTER_PARM,$HERE/sitl_test.parm" \
  --serial0 udpclient:127.0.0.1:14680 --serial1 none --serial2 none -I0
# After QGC connects on UDP 14550, from tools/sdr:
python sitl_circle.py
```

The circle script uses 14551 for MAVLink commands via the bridge. It supplies simulated pilot input directly to SITL RCIN on loopback UDP 5501: minimum throttle before arming, neutral for altitude hold during CIRCLE, minimum after RTL. The SITL-only delay avoids auto-disarming before takeoff. Require the RESULT line to show one full turn, RTL, landing and disarm. The bridge counters are (frames, errors, payload bytes) for uplink and downlink.

## Physical two-Pluto MAVLink bridge

`rf_bridge.py` is a host bench, not LR2021 firmware. It uses simultaneous independent FLRC 650 kbit/s CR 1/2 BT1 streams on two frequencies so the transmitter on each board does not mask its receiver. ETH TX1 -> USB RX at 2440 MHz carries the GCS uplink. USB TX -> ETH RX1 at 2460 MHz carries telemetry. This is FDD with 9 ms frame spacing, **not** the firmware's single-frequency TDD or FHSS. Both paths require separate verified 80 dB pads. No antennas or external amplifiers. Serial IDs, disabled DDS and disabled loopback are checked. The 2.4 MS/s resampling and carrier offsets (-1700 and +1720 Hz) are specific to this bench. The streams use regular V1 frames without retransmissions; gaps are estimated modulo 8, not a calibrated PER. Logs show (sent, received, inferred gaps, payload bytes, pending chunks), uplink then downlink. Counts include empty frames and in-flight DMA buffers.

Stop `sitl_bridge.py` first. Use the same QGC/SITL endpoints as above. Run a bounded 4000-byte transparent check before bridging a dedicated simulator:

```sh
python rf_bridge.py --two-80db-cables --eth "$ETH_URI" "$ETH_SERIAL" --usb "$USB_URI" "$USB_SERIAL" --seconds 5
# Only after both byte comparisons pass, with SITL disarmed:
python rf_bridge.py --two-80db-cables --eth "$ETH_URI" "$ETH_SERIAL" --usb "$USB_URI" "$USB_SERIAL" --seconds 195 --sitl
# In another shell after telemetry appears:
python sitl_circle.py --label mLRS-FLRC-ETH-USB-RF
```

Only the radio bridge should own the loopback ports. MAVLink commands and telemetry traverse the RF path. The virtual pilot throttle is injected separately into SITL, not over the radio. Stop with Ctrl+C after disarm and check both TX LO powerdown readbacks.

## Hardware SITL sweep

With the same two cables, disarmed local SITL and QGC, stop all other bridges and run from tools/sdr. This sends commands to the simulator; do not connect a real vehicle. Pass an optional `--window` X11 window ID to capture QGC at CIRCLE entry. The output directory must be new.

```sh
python sitl_sweep.py --two-80db-cables --eth "$ETH_URI" "$ETH_SERIAL" --usb "$USB_URI" "$USB_SERIAL" "$OUT" 868-19 868-31 868-19x 868-fsk 2440-50 2440-31 2440-19 2440-flrc
```

Each mode first checks 4000 bytes in both directions. The pilot runs one CIRCLE turn and RTL only after this check. Results are appended to results.jsonl. A failed byte check skips that flight and causes a nonzero final exit status. In the lower band the two conducted carriers are 868 and 888 MHz; in the upper band they are 2440 and 2460 MHz. This is not an over-the-air configuration. Modes other than FLRC use a restricted telemetry set with selected periodic messages rate-limited to fit the smaller channel; `filtered` is not an RF loss count. Receiver gaps are inferred from 3-bit sequence numbers and do not measure absolute LQ, RSSI or SNR. The 7x profile uses the SX127x-compatible SF6 format.

## Conducted only

Two separate cables: ETH TX1 -> 40 + 40 dB -> USB RX, USB TX -> 40 + 40 dB -> ETH RX1. No antennas or external amplifiers. Check ratings and connections, stop other IIO users. One sender at a time; each run uses 16 frames at the configured interval, bounded to one second of waveform. LO powerdown is checked after TX. SIGINT/SIGTERM request cancellation; in-flight IIO calls may delay shutdown. Use a new directory outside the repository. Example:

```sh
python bench.py --two-80db-cables --eth "$ETH_URI" "$ETH_SERIAL" --usb "$USB_URI" "$USB_SERIAL" eth 868-31 57 1550 "$OUT/eth-868-31"
python replay.py "$OUT"  # after recording every {eth,usb}-MODE directory
```

Record fresh captures for `868-19x` and `868-fsk` before running `replay.py`. Older bench captures used the ordinary SF6 waveform for `868-19x` and a different preamble for `868-fsk`; those captures are not compatible with these profiles.

Modes from `mLRS/Common/setup.h` and `mLRS/Common/sx-drivers/lr20xx_driver.h`. Fixed 868 and 2440 MHz, 4 MS/s. Gain and carrier corrections are bench settings, not measured RF power.

| Sender | MHz | RX gain (dB) | TX setting (dB) | Correction (Hz) |
|---|---:|---:|---:|---:|
| eth | 868 | 57 | -18 | +1550 |
| usb | 868 | 61 | -18 | -1550 |
| eth | 2440 | 54 | -5 | +4330 |
| usb | 2440 | 60 | -5 | -4330 |
