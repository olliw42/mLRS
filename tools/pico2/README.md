# mLRS on Raspberry Pi Pico 2 (RP2350) + Waveshare Core2021-HF (LR2021)

Targets: `tx-pico2-core2021`, `rx-pico2-core2021` (868 MHz, 915 MHz FCC, 2.4 GHz).
Wiring and pinout: `docs/Pico2-Core2021-pinout.md`. Test results: `docs/Pico2-Core2021-mode-test.md`,
`docs/Pico2-Core2021-bind-test.md`.

- mLRS runs on core 0, TinyUSB on core 1.
- USB is one composite device with two CDC ports:
  - CDC0 (`-if00`) = Ser Port `serial` (MAVLink / GCS, sends without DTR, works with Android QGC)
  - CDC1 (`-if02`) = CLI on the Tx, debug output on the Rx
- UART0 on GP0/GP1 = Ser Port `serial2`. On the Tx, `Tx Ser Port2 = serial2` gives a second GCS port
  next to USB (MAVLink router).

## Build

```
export PICO_SDK_PATH=~/pico/pico-sdk                 # pico-sdk 2.2.0
export PATH=~/.pico-sdk/toolchain/14_2_Rel1/bin:$PATH
cmake -S tools/pico2 -B tools/pico2/build -DPICO_BOARD=pico2 -Dpicotool_DIR=~/.pico-sdk/picotool/2.2.0-a4/picotool
make -C tools/pico2/build -j8
```

Gives `mlrs-{tx,rx}-pico2-core2021.{elf,uf2}`. Copy the `.uf2` to the Pico in BOOTSEL mode, or flash over
SWD with a Raspberry Pi Debug Probe: `tools/pico2/flash.sh tx|rx|both [build dir]` (edit the probe serial
numbers at the top). Test builds with extra defines:
`-DMLRS_EXTRA_DEFS="RX_BIND_MODE_AFTER_POWERUP;RX_BIND_MODE_AFTER_POWERUP_TIME_SEC=10"`.

## Bench tools

| Script | What it does |
|---|---|
| `cdc.py <port> 'cmd\n'` | talk to the CLI on CDC1 without pyserial |
| `link_test.py [--uart]` | byte-exact transparent link test (Rx Ser Link Mode = transparent) |
| `run_sitl.sh` | ArduCopter SITL with SERIAL1 on the Rx serial (`RX_UART=...`) |
| `udp_router.py` | serial <-> UDP for QGC and the test scripts |
| `circle_flight.py`, `sweep.py` | one circle + RTL flight; all band/mode combos with results in JSON lines |
| `sitl_mission.py`, `sitl_land.py` | AUTO mission (takeoff, 6 waypoints, RTL) / land |
| `second_gcs.py` | second GCS on Tx Ser Port2 |
| `mlrs_param.py` | set mLRS parameters over MAVLink (component 68) and PSTORE |
| `start_rx_pair.py` | MAV_CMD_START_RX_PAIR from the flight controller side |
| `lr2021_probe/` | minimal SPI probe: reads the LR2021 version |
