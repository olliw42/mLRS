import unittest

import numpy as np

from modem import frame, valid


class Bench(unittest.TestCase):
    def test_native(self):
        for down in (False, True):
            a = frame(5, down)
            self.assertEqual(len(a), 91)
            self.assertEqual(a[2] & 0x77, 5 + 16 * down)
            self.assertTrue(valid(a, down))
            self.assertFalse(valid(a, not down))
            for i in [0, 5, 9, 13, 35, 90]:
                b = bytearray(a)
                b[i] ^= 1
                self.assertFalse(valid(bytes(b), down))

    def test_modes(self):
        from modem import MODES, Modem

        for mode in MODES:
            with self.subTest(mode=mode):
                p = Modem(mode)
                ds = [frame(i, False) for i in range(3)]
                x = np.pad(p.signal(ds), (1301, 2200))
                self.assertEqual(p.receive(x, False), ds)
                self.assertEqual(p.receive(x, True), [])

    def test_noisy_fsk(self):
        from modem import Modem

        p = Modem("868-fsk")
        ds = [frame(i, False) for i in range(3)]
        x = p.signal(ds)
        rng = np.random.default_rng(42)
        x += 0.08 * (rng.standard_normal(len(x)) + 1j * rng.standard_normal(len(x)))
        self.assertEqual(p.receive(x, False), ds)

    def test_flrc_sync_only(self):
        from modem import Modem

        p = Modem("2440-flrc")
        self.assertLessEqual(len(p.ref), int(85 * 8000 / 650) - 16)

    def test_flrc_late_peak(self):
        from modem import Modem

        p = Modem("2440-flrc")
        data = frame(0, True)
        q = np.pad(p.native(data), (3000, 3000))
        self.assertEqual(p.decode_at(q, 3000 + 1687), data)

    def test_lr2021_air_format(self):
        from modem import Modem

        p = Modem("868-19x")
        self.assertEqual(len(p.phy.start), 16 * 256 + 64)
        self.assertEqual(
            list(p.phy.encode(frame(0, True))[:8]), [5, 21, 33, 9, 33, 13, 57, 21]
        )
        q = Modem("868-fsk").native(frame(0, True))[:640].reshape(-1, 40)
        self.assertEqual(
            np.packbits((q[:, 30] * q[:, 10].conj()).imag > 0).tobytes(), b"\x55\x55"
        )

    def test_transfer(self):
        from bench import blocks, measure
        from modem import Modem

        p = Modem("868-31")
        ds = [frame(i, False) for i in range(4)]
        self.assertEqual(measure(ds, [ds[0], ds[0], ds[3]]), (2, 1, 2))
        self.assertFalse(any(blocks(p.signal(ds), 0)[-1]))
        with self.assertRaises(ValueError):
            blocks(np.ones(4000001), 0)
