# Pico 2 + Core2021-HF: mode test with ArduCopter SITL

Date: 2026-12-12, branch `Pico2`. Bench: two Pico 2 boards, Core2021-HF (LR2021) modules,
antennas on both IPEX connectors, boards ~0.5 m apart, Tx and Rx power 1 mW.

```
ArduCopter SITL 4.7.3 --SERIAL1 57600--> Debugprobe UART --> Rx Pico2 UART0 (GP0/GP1, Rx Ser Port = serial2)
   ~~~ LR2021 radio ~~~
Tx Pico2 UART0 (GP0/GP1, Tx Ser Port = serial2) --> Debug Probe UART 115200 --> udp_router.py
   --> 14560 logging proxy --> QGroundControl (udp 14550)
   --> 14551 circle_flight.py
```

Rx Ser Link Mode = mavlinkX, Rx Snd RcChannel = off (no RC on the bench).
Every flight command goes over the radio: GUIDED, arm, takeoff 15 m, CIRCLE (radius 10 m)
for one full turn, RTL, landing and disarm.

## Results

| Band | Mode | Modulation | Status | LQ Tx/Rx % | RSSI Tx/Rx dBm | SNR dB | Downlink B/s | Turns | Circle radius m | RTL landing from home m | Max FC heartbeat gap s |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 868 MHz | 31 Hz | LoRa SF5 BW500 | PASS | 100 / 100 | -58 / -70 | 10 | 1954 | 1.02 | 9.0-11.0 | 0.0 | 1.38 |
| 868 MHz | 19 Hz | LoRa SF6 BW500 | PASS | 100 / 100 | -59 / -70 | 13 | 1163 | 1.02 | 9.2-10.8 | 0.0 | 1.48 |
| 868 MHz | 19 Hz 7x | LoRa SF6 BW500 | PASS | 100 / 100 | -58 / -69 | 13 | 1221 | 1.03 | 9.0-11.1 | 0.0 | 1.48 |
| 868 MHz | FSK 50 Hz | FSK | PASS | 100 / 100 | -63 / -71 | 31 | 3249 | 1.00 | 9.2-10.9 | 0.0 | 1.22 |
| 868 MHz | 50 Hz | LoRa | not offered | - | - | - | - | - | - | - | - |
| 868 MHz | FLRC | FLRC | not offered | - | - | - | - | - | - | - | - |
| 2.4 GHz | 50 Hz | LoRa SF5 BW812 | PASS | 100 / 100 | -55 / -57 | 11 | 3245 | 1.01 | 9.2-10.9 | 0.0 | 1.22 |
| 2.4 GHz | 31 Hz | LoRa SF6 BW812 | PASS | 100 / 100 | -53 / -56 | 14 | 1931 | 1.03 | 9.2-10.9 | 0.0 | 1.38 |
| 2.4 GHz | 19 Hz | LoRa SF7 BW812 | PASS | 100 / 100 | -55 / -57 | 15 | 1143 | 1.01 | 9.2-10.9 | 0.0 | 1.48 |
| 2.4 GHz | FLRC 111 Hz | FLRC | PASS | 99.3 / 99.5 | -50 / -52 | 0 (not reported) | 3740 | 1.02 | 9.2-10.9 | 0.0 | 1.01 |
| 2.4 GHz | FSK | FSK | not offered | - | - | - | - | - | - | - | - |
| 2.4 GHz | 19 Hz 7x | LoRa | not offered | - | - | - | - | - | - | - | - |

"not offered": mLRS does not allow this mode on this band for LR20xx (`setup.h`,
`Mode_allowed_mask`): 868 MHz gets 31 Hz, 19 Hz, FSK, 19 Hz 7x; 2.4 GHz gets 50 Hz, 31 Hz, 19 Hz, FLRC.
915 MHz FCC was not tested (outside the EU band).

## Run 2: GCS on the Tx USB, second GCS on the Tx UART at the same time

Same SITL and Rx side. Tx settings: `Tx Ser Port = serial` (USB CDC0), `Tx Ser Port2 = serial2`
(UART0 GP0/GP1, 115200). Tx Ser Port2 is now enabled for RP2350 in `setup.h`.

- USB CDC0 (`...Tx_...-if00`) opened **without DTR**, like an Android GCS app:
  `udp_router.py ... --no-dtr` -> QGC (via proxy) + `circle_flight.py`. All flight commands go over USB.
- UART0 -> Debug Probe UART -> second `udp_router.py` -> `second_gcs.py` (sysid 253): sends a GCS
  heartbeat each second and REQUEST_MESSAGE(AUTOPILOT_VERSION) every 5 s.

| Band | Mode | Modulation | Status | LQ Tx/Rx % | RSSI Tx/Rx dBm | SNR dB | Downlink B/s | Turns | Circle radius m | RTL landing from home m | Max FC heartbeat gap s |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 868 MHz | 31 Hz | LoRa | PASS | 100 / 100 | -56 / -68 | 10 | 1981 | 1.03 | 9.2-10.8 | 0.0 | 1.38 |
| 868 MHz | 19 Hz | LoRa | PASS | 100 / 100 | -57 / -69 | 13 | 1208 | 1.01 | 9.2-10.9 | 0.0 | 1.48 |
| 868 MHz | 19 Hz 7x | LoRa | PASS | 100 / 100 | -57 / -69 | 13 | 1239 | 1.02 | 9.2-10.9 | 0.0 | 1.48 |
| 868 MHz | FSK 50 Hz | FSK | PASS | 100 / 100 | -58 / -69 | 36 | 3252 | 1.00 | 9.2-10.9 | 0.0 | 1.22 |
| 2.4 GHz | 50 Hz | LoRa | PASS | 99.4 / 100 | -53 / -55 | 12 | 3225 | 1.00 | 9.2-10.8 | 0.0 | 1.20 |
| 2.4 GHz | 31 Hz | LoRa | PASS | 100 / 100 | -47 / -50 | 14 | 1942 | 1.01 | 9.1-10.9 | 0.0 | 1.38 |
| 2.4 GHz | 19 Hz | LoRa | PASS | 99.1 / 100 | -51 / -53 | 15 | 1213 | 1.02 | 9.2-10.9 | 0.0 | 1.48 |
| 2.4 GHz | FLRC 111 Hz | FLRC | PASS | 99.5 / 99.9 | -54 / -57 | 0 (not reported) | 3767 | 1.01 | 9.2-10.9 | 0.0 | 1.04 |

Second GCS on the UART during the whole run (~17 min, all 8 cases): it got the full FC stream
(e.g. 2807 ATTITUDE, 2349 GLOBAL_POSITION_INT, FC heartbeats until the end) and 195 COMMAND_ACK
(accepted) for its own REQUEST_MESSAGE, plus the AUTOPILOT_VERSION replies. So the Tx MAVLink
router served USB and UART at the same time, in both directions, in every mode.

Not yet tested: a real Android phone. The phone case was simulated by opening the USB port
without DTR.

LQ, RSSI, SNR, bytes/s: mean of the Tx CLI `stats` stream over 8 s before each flight
(Tx column = what the Tx receives, Rx column = what the Rx reports back).
Turns / radius / RTL distance / heartbeat gap: `circle_flight.py`, measured from
GLOBAL_POSITION_INT and FC HEARTBEAT that arrived over the radio.

## QGroundControl

QGC (AppImage) was connected through a logging UDP proxy for the whole run. After connecting
it started a parameter download over MAVLink FTP (38 FTP requests) and asked for the mission
(MISSION_REQUEST_LIST) over the link. Whether the parameter download finished was not checked.
During each flight QGC received FC HEARTBEAT and GLOBAL_POSITION_INT (101-300 per flight) and
sent 72-81 messages back over the link. QGC only watched the flights: the script sent all commands.

## Notes

- RSSI in the table is about -50..-70 dBm at 1 mW, 0.5 m. No range or higher power test yet.
- FLRC: the LR2021 driver reports SNR 0 in FLRC mode.
- The first 2.4 GHz / 50 Hz run in the batch was marked "not offered" by mistake: the script
  changed band and mode in one go, and the mode list still belonged to 868 MHz. `sweep.py` now
  stores the band first. A separate 2.4 GHz / 50 Hz run passed (row above).

## Reproduce

```
tools/pico2/flash.sh both                       # program both boards + full chip reset
tools/pico2/run_sitl.sh &                        # SITL on the Rx probe UART
python3 tools/pico2/udp_router.py <Tx probe UART> 115200 14560 14551 &
mavlink_udp_proxy_log.py --vport 14560 --gport 14550 --out proxy.json &   # optional, for QGC
QGroundControl &
python3 tools/pico2/sweep.py                     # all band/mode cases, results in sweep_results.jsonl
```

Raw results (one JSON line per case): `docs/data/pico2-sweep-uart.jsonl` (run 1), `docs/data/pico2-sweep-usb.jsonl` (run 2).
