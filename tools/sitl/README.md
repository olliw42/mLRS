# mLRS - ArduPilot SITL Test Bench #

This folder contains scripts for testing a real mLRS link with ArduPilot SITL: the simulated flight controller talks MAVLink through a mLRS receiver, over the air to a mLRS transmitter, and on to a ground control station.

```
ArduCopter SITL --- Air (mLRS Rx) ~~~ radio ~~~ Ground (mLRS Tx) --- router --- QGroundControl (udp 14550)
  SERIAL1 57600      /dev/ttyUSB0                  /dev/ttyUSB1       115200   \-- test script (udp 14551)
```

The scripts were tested with two SeeedStudio Wio-E5 Mini boards, but any mLRS Tx/Rx pair with serial ports accessible from the PC can be used.

## Files

- run_sitl_wioe5.sh: starts ArduCopter SITL with SERIAL1 on the receiver's serial port. Downloads the SITL binary and copter.parm into ~/sitl if not present.
- mlrs.parm: ArduPilot parameters loaded on top of copter.parm.
- mlrs_udp_router.py: forwards the transmitter's serial port to several UDP clients (raw bytes, no MAVLink parsing).
- sitl_test_flight.py: GUIDED test flight over the link: arm, takeoff to 20 m, fly ~100 m, RTL, wait for disarm.

Requirements: Linux x86_64, python3 with pyserial and pymavlink, QGroundControl.

## Wio-E5 Mini Setup

The Wio-E5 Mini boards have a USB-UART bridge on the USB-C plug, connected to UART1 (PB6,PB7). With the standard firmware, the MAVLink serial port is on UART2 (PA2,PA3, pins TX2,RX2), and the USB-C plug carries the CLI (Tx) or the debug output (Rx). For the test bench, both boards are configured such that MAVLink goes through the USB-C plug, so no additional USB-UART adapters are needed.

Ground (Tx):
- flash the standard tx-Wio-E5-Mini-wle5jc firmware
- in the CLI on the USB-C plug, set 'Tx Ser Port' = 'com' and store:
  ```
  p tx_ser_port = 3
  pstore
  ```
  Note: the CLI accepts list parameters only by their index, see 'p tx_ser_port = ?'.
- restart the board. The USB-C plug now carries MAVLink at 'Tx Ser Baudrate' (115200 by default), and the CLI is on PA2,PA3.

Air (Rx):
- build the rx-Wio-E5-Mini-wle5jc firmware with the MLRS_FEATURE_SERIAL_ON_USB option, which puts the serial port on the USB-C plug and the debug output on PA2,PA3:
  ```
  cd tools
  python3 run_make_firmwares.py -t rx-wio-e5-mini-wle5jc -D MLRS_FEATURE_SERIAL_ON_USB -np
  ```
- flash tools/build/firmware/rx-Wio-E5-Mini-wle5jc-*.hex, e.g. with STM32CubeProgrammer:
  ```
  STM32_Programmer_CLI -c port=SWD mode=UR reset=HWrst -e all -w <file>.hex -v -rst
  ```
- the USB-C plug now carries MAVLink at 'Rx Ser Baudrate' (57600 by default).

Note: Factory Wio-E5 modules come with read-out protection (RDP level 1). It must be removed with STM32CubeProgrammer before the first flashing, which erases the factory AT firmware.

## Running

1. Start SITL on the receiver's serial port:
   ```
   tools/sitl/run_sitl_wioe5.sh /dev/ttyUSB0
   ```
   SITL SERIAL0 is on tcp:5760 and does not wait for a connection; it can be used for a second GCS or MAVProxy.
2. Start the router on the transmitter's serial port:
   ```
   python3 tools/sitl/mlrs_udp_router.py /dev/ttyUSB1 115200
   ```
3. Start QGroundControl. It connects automatically via UDP 14550. Disable serial autoconnect in QGroundControl, so it does not open the serial ports used by SITL and the router.
4. Optionally run the test flight:
   ```
   python3 tools/sitl/sitl_test_flight.py
   ```

Which /dev/ttyUSBx belongs to which board can be found with 'ls -l /dev/serial/by-id/'.
