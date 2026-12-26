"""Local-only SITL to QGC via packed mLRS frames and software I/Q. No RF."""

import argparse
import ctypes as ct
import selectors
import socket
import time
from collections import Counter

from modem import MODES, Modem, lib

lib.pack_serial.argtypes = [ct.c_char_p, ct.c_int, ct.c_bool, ct.c_char_p, ct.c_uint]
lib.pack_serial.restype = ct.c_bool


class Link:
    def __init__(self, mode, down):
        self.p = Modem(mode)
        self.down = down
        self.cap = 82 if down else 64
        self.count = self.errors = self.nbytes = 0

    def transfer(self, data):
        result = bytearray()
        for i in range(0, len(data), self.cap):
            chunk = data[i : i + self.cap]
            out = ct.create_string_buffer(91)
            if not lib.pack_serial(out, self.count, self.down, chunk, len(chunk)):
                raise ValueError("frame overflow")
            self.count += 1
            decoded = self.p.receive(self.p.signal([out.raw]), self.down)
            if decoded != [out.raw]:
                self.errors += 1
                raise ValueError("frame mismatch")
            pkt = decoded[0]
            offset = 7 if self.down else 25
            result.extend(pkt[offset : offset + (pkt[6] >> 1)])
        self.nbytes += len(result)
        return bytes(result)


def main():
    from pymavlink.dialects.v20 import ardupilotmega as mav

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=MODES)
    a = parser.parse_args()
    up, down = Link(a.mode, False), Link(a.mode, True)
    local = "127.0.0.1"
    fc = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    fc.bind((local, 14680))
    ground = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    ground.bind((local, 14681))
    sel = selectors.DefaultSelector()
    sel.register(fc, selectors.EVENT_READ)
    sel.register(ground, selectors.EVENT_READ)
    peer = None
    stats = Counter()
    parsers = {}
    now = time.monotonic()
    start = now
    while True:
        for key, _ in sel.select(0.2):
            sock = key.fileobj
            data, addr = sock.recvfrom(65535)
            if sock is fc:
                if peer is None:
                    from circle_flight import checked_peer, sitl_identity

                    peer = sitl_identity()
                if peer[0] != addr:
                    continue
                label = "sitl"
                link = down
            else:
                if not peer or addr[0] != local or addr[1] not in (14550, 14551):
                    continue
                label = "qgc" if addr[1] == 14550 else "flight"
                link = up
            if label not in parsers:
                parsers[label] = mav.MAVLink(None)
                parsers[label].robust_parsing = True
            # Reassemble byte streams only after decoding the waveform.
            payload = link.transfer(data)
            for msg in parsers[label].parse_buffer(payload) or []:
                typ = msg.get_type()
                stats[label + ":" + typ] += 1
                if typ == "BAD_DATA":
                    continue
                packet = msg.get_msgbuf()
                if sock is fc:
                    for port in (14550, 14551):
                        ground.sendto(packet, (local, port))
                else:
                    fc.sendto(packet, checked_peer(peer))
        if time.monotonic() - now > 5:
            now = time.monotonic()
            print(
                round(now - start),
                [(l.count, l.errors, l.nbytes) for l in (up, down)],
                {
                    k: v
                    for k, v in stats.items()
                    if not k.startswith("sitl:")
                    or k
                    in (
                        "sitl:HEARTBEAT",
                        "sitl:COMMAND_ACK",
                        "sitl:GLOBAL_POSITION_INT",
                        "sitl:BAD_DATA",
                    )
                },
                flush=True,
            )


if __name__ == "__main__":
    main()
