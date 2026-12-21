# Pico 2 + Core2021-HF: bind test

Date: 2026-12-12, branch `Pico2`. Same bench as `Pico2-Core2021-mode-test.md`
(2.4 GHz FLRC, 1 mW, ~0.5 m). Bind buttons: GP2 (pin 4) to GND (pin 3) on each board,
active low with the internal pull-up; hold > 4 s (`BIND_BUTTON_TMO_MS`).

Method for every case: give the Tx a new bind phrase while the Rx is halted over SWD
(otherwise `pstore` would also send the phrase to the Rx over the link), restart the Rx,
check the link is gone, then bind. Pass = the link comes back and the Tx CLI shows the
Rx with the new phrase.

| # | Start of bind | Tx side | Rx side | Phrase change | Result |
|---|---|---|---|---|---|
| 1, 2 | buttons | button > 4 s | button > 4 s | `mlrs.0` -> `pico2b` | PASS: link back, LQ 100/99-100 |
| 3 | Tx CLI + Rx button | `bind` on Tx CDC1 | button > 4 s | `pico2b` -> `mlrs.0` | PASS: link back, LQ 99-100 |
| 4 | Tx leaves bind mode | after a successful bind | - | - | PASS: Tx goes back to normal operation by itself |
| 4b | Tx bind without an Rx | `bind`, no Rx in bind | - | - | Tx stays in bind (no timeout in mLRS); a Tx restart leaves bind mode, link comes back with the stored phrase |
| 5 | MAVLink `MAV_CMD_START_RX_PAIR` | `bind` on Tx CDC1 | command from the FC side | `mlrs.0` -> `pico2c` | PASS: Rx ACK ACCEPTED (51/68, result 0) for confirmation 1 and 2, link back |
| 6 | Rx bind after power-up | `bind` on Tx CDC1 | test build `RX_BIND_MODE_AFTER_POWERUP`, 10 s | phrase unchanged | PASS: Rx entered bind 10-13 s after reset, link back |
| 7 | new phrase reaches the Rx | | | all of the above | PASS |
| 8 | survives restart | reset both | | `pico2b`, `pico2c` | PASS: link back with the bound phrase |
| 9 | normal use after bind | | | | PASS: SITL circle flight over USB (1.00 turn, RTL, 0.0 m from home) |

## Notes

- **START_RX_PAIR only works from the flight-controller side.** The Rx handles the command
  when it arrives on its serial port. Sent from a GCS over the radio it does not reach the Rx
  handler: the Tx answers it itself with DENIED (same sysid 51 / compid 68), and ArduPilot does
  not route a message back out of the channel it came in on. In the test it was sent to SITL
  SERIAL0 (tcp:5760), i.e. like a GCS on the FC's USB: `tools/pico2/start_rx_pair.py`.
  Command: target 51/68, param7 = 1234321, confirmation 1 then 2; bind starts ~1 s later.
- **Rx bind after power-up** (`RX_BIND_MODE_AFTER_POWERUP`) is off in mLRS by default
  (`common_conf.h`). It is only active until the first connection after power-up. Test build:
  ```
  cmake -S tools/pico2 -B build-autobind ... "-DMLRS_EXTRA_DEFS=RX_BIND_MODE_AFTER_POWERUP;RX_BIND_MODE_AFTER_POWERUP_TIME_SEC=10"
  ```
  `common_conf.h` now takes `RX_BIND_MODE_AFTER_POWERUP_TIME_SEC` from the build if set.
  The normal Rx firmware was flashed back after the test.
- Explicit bind stop (`TASK_BIND_STOP`) is only reachable over CRSF / mBridge (radio
  transmitter), not from the CLI, so it was not tested here.
- Each Tx and Rx button was not tested alone: cases 1/2 pressed both, case 3 only the Rx button.
