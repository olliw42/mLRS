# mLRS link simulation (ns-3)

Range, link quality (LQ), failsafes and serial throughput of mLRS on a Semtech LR20xx (LR2021) for
every mode mLRS offers on that radio, on 868 MHz, 915 MHz FCC and 2.4 GHz, at several transmit
powers, with and without fading and interference.

The radio model is the `lr20xx` module in the ns-3 fork
[ipmgroup/ns-3-dev-git](https://github.com/ipmgroup/ns-3-dev-git), branch `lr20xx-sim`: the ns-3
merge requests !3161 (smooth-earth propagation) and !3163 (`lr20xx` module), plus the `mlrs-link`
example. Upstream ns-3 has no LR20xx model (and no FLRC). The module is a packet-level model: time
on air from the Semtech LR20xx driver, sensitivity from the LR20xx datasheet, a bit error model
anchored at that sensitivity, adjacent channel and blocking rejection, Rician fading for a moving
vehicle, and a spherical-earth propagation model (ITU-R P.526). Details and limits:
`src/lr20xx/doc/lr20xx.rst` there. The ns-3 code is GPL-2.0-only and is not part of mLRS; this
directory only calls its example program.

## Run

`results/` was produced with ns-3 commit `ba4469f4fcf5` (also printed at the top of
`results/summary.md`); check it out to reproduce the tables exactly.

```sh
git clone -b lr20xx-sim https://github.com/ipmgroup/ns-3-dev-git.git ns-3-dev
cd ns-3-dev
git checkout ba4469f4fcf5     # optional: the commit results/ was made with
./ns3 configure -d optimized --enable-examples --enable-tests \
    --enable-modules=lr20xx,propagation,mobility,network,core
./ns3 build && ./test.py -s lr20xx
cd ../mLRS
NS3_DIR=../ns-3-dev python3 sim/ns3/sweep.py /tmp/mlrs_sweep            # full sweep
NS3_DIR=../ns-3-dev python3 sim/ns3/sweep.py /tmp/mlrs_sweep --quick    # 10 s per point, 1 seed
```

`sweep.py` needs only Python 3 (standard library). One point by hand:

```sh
$NS3_DIR/build/src/lr20xx/examples/ns3-dev-mlrs-link-optimized --mode=31hz --band=868 \
    --txPower=22 --prop=smoothearth-rician --vehicleHeight=100 --distances=5000,10000,20000
```

`--help` lists every option (antenna gain, heights, speed, K factor, hop channels, interferer
type/power/distance/duty/bandwidth/frequency).

## What is modelled

| mLRS mode | Band | Radio setting (lr20xx_driver.h) | Frame period | Time on air, 91 bytes |
|---|---|---|---|---|
| 31 Hz | 868 / 915 | LoRa SF5 BW500 CR 4/5, implicit, preamble 12 | 32 ms | 13.2 ms |
| 19 Hz, 19 Hz 7x | 868 / 915 | LoRa SF6 BW500 CR 4/5, implicit, preamble 12 | 53 ms | 22.6 ms |
| FSK 50 Hz | 868 / 915 | FSK 100 kbit/s, preamble 16 bit, sync 16 bit | 20 ms | 7.6 ms |
| 50 Hz | 2.4 GHz | LoRa SF5 BW812 CR LI 4/5, implicit, preamble 12 | 20 ms | 7.9 ms |
| 31 Hz | 2.4 GHz | LoRa SF6 BW812 CR LI 4/5 | 32 ms | 13.4 ms |
| 19 Hz | 2.4 GHz | LoRa SF7 BW812 CR LI 4/5 | 53 ms | 23.5 ms |
| FLRC 111 Hz | 2.4 GHz | FLRC 650 kbit/s CR 1/2 | 9 ms | 2.4 ms |

The times on air match the `TimeOverAir` values in `lr20xx_driver.h` within 10 us. 19 Hz 7x is
19 Hz plus the LR20xx SX127x compatibility setting (`EnableSx127xCompatibility`), the same radio
setting for the link budget, so it simulates the same.

- Per frame period one 91-byte frame up (ground Tx) and, right after it, one 91-byte frame down
  (vehicle Rx). The frame carries its own CRC (radio CRC off) and has no FEC: one wrong byte makes
  it invalid.
- Frequency hopping, one channel per frame: 6 of the 10 channels on 868 MHz, 25 of 43 on 915 MHz,
  24/18/12 of 80 on 2.4 GHz (50/31/19 Hz and FLRC), as `FHSS_NUM_*` in `common_conf.h`; the bind
  channel is not used for hopping (`fhss.cpp`).
- Receiver connection as `CommonRx/mlrs-rx.cpp`: LISTEN on one channel, SYNC on a valid frame,
  CONNECTED after max(5, channels / 2) valid frames for the first connect and 5
  (`CONNECT_SYNC_CNT`) for a reconnect, failsafe (back to LISTEN) after 1250 ms without a valid
  frame. The receiver only transmits when not listening.
- LQ = share of valid frames per direction. Range = last distance where the receiver never goes to
  failsafe, is connected for at least 90 % of the run, and has a mean LQ >= 80 % in both
  directions. Serial throughput counts 64 bytes per valid uplink frame and 82 per valid downlink
  frame (the most mLRS can carry; real MAVLink traffic fills less). The per-point values
  (`lq_up_pct`, `lq_down_pct`, `lq_up_min_pct` = worst 1 s window as `LQ_AVERAGING_MS`,
  `connected_pct`, failsafes, throughput) are columns of the `mlrs-link` output and of the
  `raw.csv` that `sweep.py` writes (not committed).
- Power: `--txPower` is at the antenna connector, both ends. The LR2021 alone gives up to +22 dBm
  sub-GHz and +12 dBm at 2.4 GHz; the higher sweep powers assume an external PA.
- Propagation: `fspl` (free space), `tworay-rician` (flat-earth two-ray + Rician fading, K 6 dB,
  Doppler from 20 m/s), `smoothearth` (spherical earth k = 4/3: two-ray with divergence factor,
  ITU-R P.526 diffraction beyond that, checked against pycraf) and `smoothearth-rician`. No terrain,
  clutter or ducting.

## Model limits

- The PER curve slope near the sensitivity was measured on an LR2021 bench at 868 MHz only for
  FLRC 520 kbit/s and LoRa SF5 BW1000. mLRS uses other settings (LoRa SF5/6 BW500, BW812 with long
  interleaving, FLRC 650, FSK 100 kbit/s): their slopes are taken from those measurements (LoRa,
  FLRC) or set to 1 (FSK). The edge of range is therefore a corridor of a few km, not an exact
  number.
- Long interleaving changes only the time on air in the model; its sensitivity is taken from the
  CR 4/5 table (the datasheet gives no LI values).
- FSK sensitivity is the datasheet's 100 kbit/s row (50 kHz deviation, 333 kHz filter), given at
  0.1 % BER; mLRS runs 100 kbit/s with 50 kHz deviation and a 307.7 kHz filter.
- The Wi-Fi cases (20 MHz, 18 dBm, 30 % airtime, 20 or 100 m from the ground station) depend on the
  datasheet blocking and adjacent channel figures applied to a continuous noise-like interferer;
  treat them as a worst case. A narrow (1 MHz) interferer at the band edge has no effect in the
  model. mLRS's option to exclude the Wi-Fi band from hopping is not modelled.
- No antenna diversity, no RC failsafe timing, no MAVLink flow control or packet sizes, no
  receiver turnaround measurement (0.5 ms assumed).
- Interferers are noise-like; a second mLRS transmitter is modelled as packets on its own random
  hop sequence, without capture.

The model is calibrated on datasheet sensitivities and a bench PER slope; check it against flight
logs before trusting absolute ranges. Comparisons between modes, bands and powers are the useful
part.

## Results

`results/summary.md` and `results/range.csv` are from the default sweep (2 dBi per side, vehicle
100 m, ground 2 m, 30 s per point x 3 seeds).
