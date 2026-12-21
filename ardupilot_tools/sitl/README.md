# mLRS - ArduPilot SITL Test Bench #

This folder contains scripts to test a mLRS link with a simulated ArduPilot vehicle, on the bench, without an aircraft.

Works on Linux (x86_64) and Windows. Requires Python 3.8 or later.

## What is SITL? ##

SITL ("Software In The Loop") is the ArduPilot flight controller firmware compiled to run on a PC. The physics of the vehicle are simulated, but everything else is the normal ArduPilot code: parameters, flight modes, failsafes, and MAVLink on its serial ports. ArduPilot provides prebuilt SITL binaries, so nothing needs to be compiled.

A SITL serial port can be mapped to a real serial port of the PC. Here SITL's SERIAL1 (TELEM1) is connected to a real mLRS receiver. All MAVLink traffic between the simulated vehicle and the ground control station then goes through the mLRS radio link, exactly as with a real flight controller:

```
 PC                                                                                PC
 ArduCopter SITL                                                                   GCS
 SERIAL1 --- USB-UART --- mLRS Rx ~~~~~ radio link ~~~~~ mLRS Tx --- USB-UART --- Mission Planner,
                                                                                   QGroundControl,
                                                                                   sitl_test_flight.py
```

The Rx and the Tx can be connected to the same PC, or to two different PCs.

ArduPilot's SITL documentation: https://ardupilot.org/dev/docs/sitl-simulator-software-in-the-loop.html

## Hardware ##

- A mLRS receiver whose serial port is connected to the PC.
  - Usually via a USB-UART adapter (3.3 V) on the receiver's serial pins: adapter TX to Rx RX, adapter RX to Rx TX, GND to GND.
  - Some receivers can put the serial port on their USB plug with 'Rx Ser Port' = 'serial2'. Example: Wio-E5 Mini (USB plug = UART1).
- A mLRS transmitter whose serial port is connected to the PC.
  - Via its USB port or a USB-UART adapter.
  - On transmitters where USB is the CLI/com port, 'Tx Ser Port' = 'com' swaps serial and com, so that MAVLink is on USB. Example: Wio-E5 Mini Tx.

## mLRS Settings ##

- 'Rx Ser Baudrate' = 57600 (default). Must match the --baud option of run_sitl.py, and SERIAL1_BAUD in sitl_mlrs.parm.
- 'Rx Ser Link Mode' = 'mavlinkX' (default) or 'mavlink'.
- 'Tx Ser Baudrate' = 115200 (default). Must match the baudrate used by the GCS or by serial_udp_router.py.

## Software ##

On Linux, Python is started with `python3`. On Windows, it is started with `python`. The commands below are given for both.

Install the Python packages:

Linux:
```
python3 -m pip install pyserial pymavlink
```
or, on distributions which don't allow pip for the system Python (e.g. Ubuntu 23.04 and later), in a virtual environment:
```
python3 -m venv ~/mlrs_venv
~/mlrs_venv/bin/pip install pyserial pymavlink
source ~/mlrs_venv/bin/activate
```
The last command must be repeated in each new terminal before running the scripts.

Windows:
```
python -m pip install pyserial pymavlink
```

A ground control station: Mission Planner (Windows) or QGroundControl (Linux, Windows).

## Usage ##

In the following, the receiver is on /dev/ttyUSB0 or COM5, and the transmitter is on /dev/ttyUSB1 or COM7. Replace with the ports of your system. On Linux, use `ls /dev/serial/by-id/`. On Windows, look in the Device Manager.

### 1. Start SITL ###

Linux:
```
python3 run_sitl.py /dev/ttyUSB0
```

Windows:
```
python run_sitl.py COM5
```

On the first run, the SITL binary (7 to 11 MB) and ArduPilot's default parameters are downloaded into the folder ~/mlrs_sitl. SITL keeps its parameters in this folder too (eeprom.bin). Use --wipe to reset them, and --update to download a newer SITL binary.

Windows: the SITL binary is the same one that Mission Planner's simulation uses (a Cygwin program). run_sitl.py does not pass the COM port to SITL, since the Cygwin SITL can hang in the USB-UART driver when it opens a COM port itself, and the COM port then stays blocked until Windows is restarted. Instead, SITL's SERIAL1 is put on TCP port 5872, and run_sitl.py forwards it to the COM port. Windows may ask whether to allow network access, which is needed for the TCP ports 5760 and 5872.

SITL runs until stopped with Ctrl-C. It does not display anything except some status messages.

### 2. Connect the GCS to the mLRS Tx ###

The simplest is to connect the GCS directly to the transmitter's serial port, at 115200 baud. The GCS should then show the simulated vehicle at the home location (default: Zurich), with GPS fix, and with the mLRS link statistics.

Alternatively, serial_udp_router.py makes the link available on UDP ports 14550 and 14551, so that a GCS and the test flight script can be used at the same time:

Linux:
```
python3 serial_udp_router.py /dev/ttyUSB1
```

Windows:
```
python serial_udp_router.py COM7
```

and then connect the GCS to UDP port 14550. QGroundControl does this automatically, but it also auto-connects to serial ports, which conflicts with the router. Disable the AutoConnect options for serial devices in QGroundControl's Application Settings, and keep only UDP.

### 3. Fly ###

The simulated vehicle can be flown from the GCS like a real one, e.g. Arm, Takeoff, and guided flight by clicking on the map.

sitl_test_flight.py does a scripted flight: GUIDED, arm, takeoff to 20 m, fly 70 m north and 70 m east, RTL, landing and disarm. It prints the vehicle state and the mLRS RADIO_STATUS every few seconds.

With serial_udp_router.py running:
```
python3 sitl_test_flight.py     (Linux)
python sitl_test_flight.py      (Windows)
```

Without router, directly on the Tx serial port (the GCS must not be connected to this port):
```
python3 sitl_test_flight.py /dev/ttyUSB1     (Linux)
python sitl_test_flight.py COM7              (Windows)
```

### Notes ###

- SITL's SERIAL0 is available on TCP port 5760. A GCS connected to it talks to SITL directly, bypassing mLRS. This can be useful for comparison.
- --speedup runs the simulation faster than real time. Keep it at 1 to get realistic data rates on the mLRS link.
- --home sets the start location, as lat,lon,alt,heading.
