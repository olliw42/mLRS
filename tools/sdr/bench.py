"""Conducted SDR checks. Two separate 80 dB paths; only one TX at a time."""

import argparse
import json
import signal
import time
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from pathlib import Path

import numpy as np

from modem import FS, MODES, Modem, frame

N = 262144


def measure(sent, got):
    n = sum((Counter(sent) & Counter(got)).values())
    return n, len(got) - n, len(sent) - n


def blocks(x, offset):
    if not 0 < len(x) <= FS or not np.isfinite(x).all() or abs(x).max() > 1.4:
        raise ValueError("invalid waveform")
    data = []
    for i in range(0, len(x), N):
        y = x[i : i + N] * np.exp(
            2j * np.pi * offset * np.arange(i, min(len(x), i + N)) / FS
        )
        q = np.zeros((N, 2), "<i2")
        q[: len(y)] = np.rint(np.c_[y.real, y.imag] * 22000)
        data.append(bytearray(q.tobytes()))
    return data + [bytearray(N * 4)]


def put(a, v):
    a.value = str(v)
    s = a.value.split()[0]
    if s != str(v) and abs(float(s) - float(v)) > (5 if float(v) > 100000000 else 1e-3):
        raise RuntimeError((s, v))


@contextmanager
def board(uri, serial, tx, band, gain):
    import iio

    c = iio.Context(uri)
    c.set_timeout(4000)
    p = c.find_device("ad9361-phy")
    dac = c.find_device("cf-ad9361-dds-core-lpc")
    if c.attrs["hw_serial"] != serial or p.debug_attrs["loopback"].value != "0":
        raise RuntimeError("identity or loopback")
    if any(
        float(ch.attrs["scale"].value)
        for ch in dac.channels
        if ch.id.startswith("altvoltage")
    ):
        raise RuntimeError("active DDS")
    off = p.find_channel("altvoltage1", True).attrs["powerdown"]
    put(off, 1)
    dev = dac if tx else c.find_device("cf-ad9361-lpc")
    for ch in dev.channels:
        if ch.scan_element:
            ch.enabled = ch.id in ("voltage0", "voltage1")
    r = p.find_channel("voltage0", tx).attrs
    other = p.find_channel("voltage1", True)
    lo = p.find_channel("altvoltage1" if tx else "altvoltage0", True).attrs["frequency"]
    setup = []
    if tx and other is not None:
        setup.append((other.attrs["hardwaregain"], -89))
    if not tx:
        setup.append((r["gain_control_mode"], "manual"))
    setup.extend(
        [
            (r["hardwaregain"], gain),
            (r["sampling_frequency"], FS),
            (lo, band * 1000000),
            (r["rf_bandwidth"], 2000000),
        ]
    )
    old = [a.value.split()[0] for a, v in setup]
    try:
        for a, v in setup:
            put(a, v)
        buf = iio.Buffer(dev, N if tx else N // 2, False)
        try:
            yield buf, off
        finally:
            put(off, 1)
            del buf
    finally:
        put(off, 1)
        for (a, v), prev in reversed(list(zip(setup, old))):
            a.value = prev


def send(buf, off, data, stop):
    try:
        if stop():
            return
        put(off, 0)
        time.sleep(0.02)
        start = time.monotonic()
        for block in data:
            if stop():
                return
            if time.monotonic() - start > 2:
                raise TimeoutError("TX timeout")
            if buf.write(block) != len(block):
                raise RuntimeError("short DMA")
            if stop():
                return
            buf.push()
        while not stop() and time.monotonic() - start < len(data) * N / FS + 0.1:
            time.sleep(0.01)
    finally:
        put(off, 1)


def run(a, stop):
    p = Modem(a.mode)
    down = a.tx == "usb"
    tx, rx = (a.usb, a.eth) if down else (a.eth, a.usb)
    if tx[0] == rx[0] or tx[1] == rx[1]:
        raise ValueError("need two boards")
    sent = [frame(i, down) for i in range(16)]
    data = blocks(p.signal(sent), a.offset)
    chunks = []
    with (
        board(*tx, True, p.band, -18 if p.band == 868 else -5) as (tb, off),
        board(*rx, False, p.band, a.gain) as (rb, _),
        ThreadPoolExecutor(1) as pool,
    ):
        for _ in range(5):
            rb.refill()
        bg = bytes(rb.read())
        job = pool.submit(send, tb, off, data, stop)
        while not job.done():
            rb.refill()
            chunks.append(bytes(rb.read()))
        job.result()
        for _ in range(3):
            rb.refill()
            chunks.append(bytes(rb.read()))
        if off.value != "1":
            raise RuntimeError("LO not muted")
        del tb, rb
    if stop():
        raise SystemExit("cancelled")
    x = np.frombuffer(b"".join(chunks), "<i2").astype("f").view("F")
    x -= x.mean()
    noise = np.frombuffer(bg, "<i2").astype("f").view("F")
    bg_frames = p.receive(noise - noise.mean(), down)
    np.savez(a.output / "capture.npz", x=x, bg=noise)
    got = p.receive(x, down)
    ok, bad, lost = measure(sent, got)
    result = {
        "mode": a.mode,
        "tx": a.tx,
        "ok": ok,
        "bad": bad,
        "lost": lost,
        "ordered": got == sent,
        "background": len(bg_frames),
        "gain": a.gain,
        "offset": a.offset,
        "tx_off": True,
    }
    print(result)
    (a.output / "result.json").write_text(json.dumps(result) + "\n")
    (a.output / "received.bin").write_bytes(b"".join(got))
    if got != sent or bg_frames:
        raise SystemExit(1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--two-80db-cables", action="store_true", required=True)
    for name in ["eth", "usb"]:
        parser.add_argument(
            "--" + name, nargs=2, required=True, metavar=("URI", "SERIAL")
        )
    parser.add_argument("tx", choices=("eth", "usb"))
    parser.add_argument("mode", choices=MODES)
    parser.add_argument("gain", type=int, choices=range(72), metavar="RX_GAIN")
    parser.add_argument("offset", type=int)
    parser.add_argument("output", type=Path)
    a = parser.parse_args()
    a.output.mkdir(parents=True)
    cancelled = False

    def cancel(*_):
        nonlocal cancelled
        cancelled = True

    signal.signal(signal.SIGTERM, cancel)
    signal.signal(signal.SIGINT, cancel)
    run(a, lambda: cancelled)


if __name__ == "__main__":
    main()
