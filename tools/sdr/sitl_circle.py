"""Run the circle test with verified local ArduCopter SITL pilot input."""

import socket
import struct

import circle_flight


def main():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as rc:
        rc.bind(("127.0.0.1", 0))
        rc.connect(("127.0.0.1", 5501))

        def throttle(pwm):
            rc.send(struct.pack("<8H", 1500, 1500, pwm, 1500, 1000, 1000, 1000, 1000))

        # Drive RC from verified heartbeat state, never from log text.
        circle_flight.main(throttle=throttle)


if __name__ == "__main__":
    main()
