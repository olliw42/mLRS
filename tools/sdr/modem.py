"""mLRS SDR profiles for fixed-frequency, two-radio bench testing."""

import ctypes as ct
import sys
from pathlib import Path

import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.signal import find_peaks, oaconvolve, resample_poly

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "lora_flrc_sdr"))
import lora_flrc as phy

if Path(phy.__file__).resolve().parent != HERE / "lora_flrc_sdr/lora_flrc":
    raise ImportError("initialize the PHY submodule")
lib = ct.CDLL(str(HERE / "frames.so"))
lib.build.argtypes = [ct.c_char_p, ct.c_int, ct.c_bool]
lib.build.restype = None
lib.valid_frame.argtypes = [ct.c_char_p, ct.c_bool]
lib.valid_frame.restype = ct.c_bool
lib.sync16.restype = ct.c_uint16


def frame(index, down):
    out = ct.create_string_buffer(91)
    lib.build(out, index, down)
    return out.raw


def valid(data, down):
    return len(data) == 91 and lib.valid_frame(data, down)


FS = 4_000_000
# setup.h: frame period (ms), spreading factor or modulation name.
MODES = {
    "868-31": (32, 5),
    "868-19": (53, 6),
    "868-19x": (53, 6),
    "868-fsk": (20, "fsk"),
    "2440-50": (20, 5),
    "2440-31": (32, 6),
    "2440-19": (53, 7),
    "2440-flrc": (9, "flrc"),
}


class CompatibleSF6(phy.FixedLoRa):
    """SX127x-compatible implicit SF6: reduced first block and two SFD chirps."""

    def __init__(self):
        super().__init__(6, 500000, 91, False, False, 0x12)
        self.symbols = 8 + 5 * ((2 * self.n - 4 + 5) // 6)

    def encode(self, d):
        from lora_flrc._css import interleave, whiten
        from lora_flrc._li import nibbles

        if len(d) != self.size:
            raise ValueError("frame size")
        a = nibbles(whiten(d))
        tail = a[4:]
        return np.r_[
            interleave(a[:4], 6, 4, 4),
            interleave(np.pad(tail, (0, -len(tail) % 6), constant_values=15), 6, 6, 1),
        ]

    def unpack(self, power):
        from lora_flrc._css import deinterleave, whiten

        a = np.r_[
            deinterleave(power[:8], 6, 4, 4),
            deinterleave(power[8 : self.symbols], 6, 6, 1),
        ][: 2 * self.n]
        return whiten((a[::2] + 16 * a[1::2]).astype("u1").tobytes())


class WideSF7(phy.FixedLoRa):
    # Experimental implicit LI: first eight symbols carry SF-2 bits each.
    def __init__(self):
        from lora_flrc._css import CSS

        CSS.__init__(self, 7, 812000, 1, 4, 0x12)
        self.size = self.n = 91
        self.crc = False
        self.long = True
        self.symbols = 8 + (910 - 40 + 6) // 7

    def encode(self, d):
        from lora_flrc._css import whiten, words
        from lora_flrc._li import nibbles

        a = words(1)[nibbles(whiten(d))].T.ravel()

        def symbols(bits, w):
            v = bits.reshape(-1, w) @ (1 << np.arange(w))
            for k in (1, 2, 4):
                v ^= v >> k
            return ((v << (7 - w)) + 1) % 128

        return np.r_[symbols(a[:40], 5), symbols(np.r_[a[40:], a[:5]], 7)]

    def unpack(self, power):
        from lora_flrc._css import whiten, words

        def bits(p, w):
            k = np.arange(1 << w)
            g = k ^ (k >> 1)
            v = p[:, ((k << (7 - w)) + 1) % 128]
            out = []
            for i in range(w):
                mask = ((g >> i) & 1).astype(bool)
                out.append(v[:, mask].max(1) - v[:, ~mask].max(1))
            return np.array(out).T.ravel()

        ll = np.r_[bits(power[:8], 5), bits(power[8 : self.symbols], 7)][:910]
        a = (ll.reshape(5, -1).T @ words(1).T).argmax(1)
        return whiten((a[::2] + 16 * a[1::2]).astype("u1").tobytes())


def whiten_fsk(data):
    state = 0x100
    out = bytearray()
    for byte in data:
        for bit in range(8):
            byte ^= (state & 1) << (7 - bit)
            state = (state >> 1) | (((state ^ (state >> 5)) & 1) << 8)
        out.append(byte)
    return bytes(out)


class Modem:
    def __init__(self, name):
        ms, self.kind = MODES[name]
        self.slot = ms * 4000
        self.band = int(name.split("-")[0])
        self.wide = self.band == 2440
        if self.kind == "flrc":
            self.phy = phy.FLRC(650, "1/2", 91, bt=1, sync=0x5A31B847, crc=False)
            self.ratio = (2, 1)
            self.ref = self.phy.tx(bytes(91))[8:1000]
        elif self.kind == "fsk":
            self.ratio = (1, 1)
            self.ref = self.fsk(bytes(91))[:1240]
        else:
            self.phy = (
                WideSF7()
                if self.kind == 7
                else phy.FixedLoRa(
                    self.kind,
                    812000 if self.wide else 500000,
                    91,
                    self.wide,
                    False,
                    0x12,
                )
            )
            if name == "868-19x":
                self.phy = CompatibleSF6()
            p = self.phy
            p.start = np.r_[
                np.tile(p.up, 12),
                p.chirps(np.array([8, 16])),
                np.tile(p.up.conj(), 5)[
                    : (4 if self.kind < 7 and name != "868-19x" else 2) * p.L + p.L // 4
                ],
            ]
            p.pre = 12
            self.ratio = (13, 16) if self.wide else (1, 2)
            self.ref = p.up
        self.length = len(self.native(bytes(91)))

    def fsk(self, d):
        b = np.unpackbits(
            np.frombuffer(
                b"\x55\x55" + lib.sync16().to_bytes(2, "big") + whiten_fsk(d), "u1"
            )
        )
        freq = gaussian_filter1d(
            np.repeat(2.0 * b - 1, 40), 20 * np.sqrt(np.log(2)) / np.pi, mode="nearest"
        )
        return np.exp(2j * np.pi * 50000 / FS * np.cumsum(freq))

    def native(self, d):
        return self.fsk(d) if self.kind == "fsk" else self.phy.tx(d)

    def signal(self, ds):
        x = np.zeros(len(ds) * self.slot, np.complex64)
        for i, d in enumerate(ds):
            a = resample_poly(self.native(d), *self.ratio[::-1])
            x[i * self.slot : i * self.slot + len(a)] = a
        if self.wide and self.kind != "flrc":
            x = x.conj()
        return x

    def decode_at(self, y, i):
        # FLRC can have a stronger payload peak than the sync correlation.
        guard = 3072 if self.kind == "flrc" else 128
        return self.phy.rx(y[max(0, i - guard) : i + self.length + guard])

    def receive(self, x, down):
        if self.wide and self.kind != "flrc":
            x = x.conj()
        y = resample_poly(x, *self.ratio)
        r = self.ref.astype("F")
        L = len(r)
        v = abs(oaconvolve(y, r[::-1].conj(), "valid")) ** 2
        if isinstance(self.kind, int):
            n = len(v) - 11 * L
            v = sum(v[i * L : i * L + n] for i in range(12))
        starts = (
            find_peaks(
                np.r_[-1.0, v, -1.0],
                distance=int(0.85 * self.length),
                height=max(1e-8, 5 * v.mean()),
            )[0]
            - 1
        )
        out = []
        for i in starts:
            if self.kind == "flrc":
                i -= 8
            try:
                if self.kind == "fsk":
                    q = y[i : i + self.length]
                    if len(q) < self.length:
                        continue
                    symbols = q.reshape(-1, 40)
                    # Average differential phase over each symbol at a quarter-bit lag.
                    bits = (symbols[:, 10:] * symbols[:, :-10].conj()).imag.sum(
                        axis=1
                    ) > 0
                    d = whiten_fsk(np.packbits(bits[32:]).tobytes())
                else:
                    d = self.decode_at(y, i)
            except ValueError:
                continue
            if valid(d, down):
                out.append(d)
        return out
