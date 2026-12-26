import unittest

import numpy as np

from rf_bridge import RadioLink, pack, unpack


class Duplex(unittest.TestCase):
    def test_tdd_leakage(self):
        radio = RadioLink(True)
        ds = [pack(i, True, b"telemetry") for i in range(6)]
        # Same sync, stronger local request 3.2 ms before each reply.
        x = np.concatenate(
            [
                3 * radio.encode(pack(i, False, b"up")) + np.roll(radio.encode(d), 7680)
                for i, d in enumerate(ds)
            ]
        )
        self.assertEqual(list(radio.decode(x)), ds)

    def test_backpressure(self):
        from collections import Counter

        from rf_bridge import Path, Router

        r = Router.__new__(Router)
        r.stats = Counter()
        r.down = Path(True)
        for _ in range(256):
            r.down.source.put_nowait(b"x")
        r.enqueue(r.down, b"new")
        self.assertEqual(r.stats["telemetry_dropped"], 1)
        self.assertEqual(r.down.source.qsize(), 256)

    def test_all_modes(self):
        from modem import MODES
        from rf_bridge import stream

        for mode in MODES:
            with self.subTest(mode=mode):
                p = stream(mode, True)
                ds = [pack(i, True, bytes([i]) * 64) for i in range(5)]
                x = np.concatenate(
                    [np.zeros(11977, dtype="F")]
                    + [p.encode(d) for d in ds]
                    + [np.zeros(130000, dtype="F")]
                )
                got = []
                for i in range(0, len(x), 86400):
                    got.extend(p.decode(x[i : i + 86400]))
                self.assertEqual(got, ds)

    def test_budget(self):
        from rf_bridge import telemetry

        self.assertTrue(telemetry("COMMAND_ACK", False))
        self.assertTrue(telemetry("GLOBAL_POSITION_INT", True))
        self.assertFalse(telemetry("RAW_IMU", True))
        self.assertTrue(telemetry("RAW_IMU", False))

    def test_packets(self):
        for down in (True, False):
            n = 82 if down else 64
            for size in (1, n - 1, n):
                data = bytes(range(size))
                d = pack(4, down, data)
                self.assertEqual(unpack(d, down), data)
                self.assertRaises(ValueError, unpack, d, not down)
            self.assertRaises(ValueError, pack, 1, down, bytes(n + 1))

    def test_stream(self):
        for down in (True, False):
            p = RadioLink(down)
            ds = [pack(i, down, bytes([i]) * 40) for i in range(7)]
            x = np.concatenate(
                [np.zeros(18480, dtype="F")]
                + [p.encode(d) for d in ds]
                + [np.zeros(32000, dtype="F")]
            )
            out = []
            for i in range(0, len(x), 43200):
                out.extend(p.decode(x[i : i + 43200]))
            self.assertEqual(out, ds)
