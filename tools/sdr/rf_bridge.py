"""Bounded conducted mLRS host bridge for a local ArduCopter simulator."""

import ctypes as ct

import numpy as np
from scipy.signal import find_peaks, oaconvolve, resample_poly

from modem import MODES, Modem, phy, valid, whiten_fsk
from sitl_bridge import lib

if not phy.__file__:
    raise ImportError("missing PHY")
from lora_flrc._fec import viterbi
from lora_flrc._flrc import coded, soft

FS = 2400000
SLOT = 21600
COUNT = 4
BYTE_MISMATCH = 3


def pack(seq, down, data):
    out = ct.create_string_buffer(91)
    if not lib.pack_serial(out, seq, down, data, len(data)):
        raise ValueError("overflow")
    return out.raw


def unpack(d, down):
    if not valid(d, down):
        raise ValueError("frame")
    k = 7 if down else 25
    return d[k : k + (d[6] >> 1)]


class RadioLink:
    def __init__(self, down):
        self.down = down
        self.p = phy.FLRC(650, "1/2", 91, bt=1, sync=0x5A31B847, crc=False)
        self.tail = np.array([], np.complex64)
        self.ref = self.p.ref[8:-8][::-1].conj().astype("F")
        self.total = 0
        self.last = -SLOT

    def encode(self, d):
        b = np.r_[self.p.pre, coded(d)]
        q = resample_poly(self.p._wave(b), 6, 13)
        x = np.zeros(SLOT, np.complex64)
        x[512 : 512 + len(q)] = q
        return x

    def decode(self, samples):
        x = np.r_[self.tail, samples]
        base = self.total - len(self.tail)
        self.total += len(samples)
        self.tail = x[-7000:].copy()
        if len(x) < 6000:
            return
        y = resample_poly(x, 13, 6)
        n = len(y) - 8 * self.p.count + 1
        v = abs(oaconvolve(y[8 : 8 + n + len(self.ref) - 1], self.ref, "valid"))
        # Normalize by local energy: a stronger TDD request shares the sync
        # word and must not suppress the reply before direction/CRC checks.
        energy = np.r_[
            0.0, np.cumsum(abs(y[8 : 8 + n + len(self.ref) - 1]) ** 2, dtype=np.float64)
        ]
        local = energy[len(self.ref) :] - energy[: -len(self.ref)]
        corr = v / np.sqrt(
            np.maximum(local * len(self.ref), max(1e-12, np.max(v) ** 2 * 1e-5))
        )
        starts = find_peaks(corr, distance=10000, height=0.46)[0]
        for k in starts:
            pos = base + round(k * 6 / 13)
            if pos - self.last < 16000:
                continue
            q = y[k : k + 8 * self.p.count]
            z = q[8:672] * self.ref[::-1]
            step = np.angle(np.vdot(z[:332], z[332:])) / 332
            q = q * np.exp(-1j * step * np.arange(len(q)))
            ll = soft(q, 0, self.p.count, self.p.pre, 20)
            if np.count_nonzero((ll[:85] > 0) != self.p.pre) > 5:
                continue
            d = viterbi(ll[85:])
            if valid(d, self.down):
                self.last = pos
                yield d


import argparse
import queue
import selectors
import signal
import socket
import threading
import time
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack, contextmanager

from bench import put


class PacketStream:
    def __init__(self, mode, down):
        self.down = down
        self.p = Modem(mode)
        self.tail = np.empty(0, "F")
        self.total = 0
        self.last = -FS
        self.slot = self.p.slot * 3 // 5
        self.ratio = (
            (5, 3) if self.p.kind == "fsk" else ((65, 48) if self.p.wide else (5, 6))
        )
        self.ref = self.p.ref.astype("F")

    def encode(self, d):
        z = resample_poly(self.p.native(d), *self.ratio[::-1])
        x = np.zeros(self.slot, "F")
        x[512 : 512 + len(z)] = z
        return x.conj() if self.p.wide else x

    def decode(self, samples):
        x = np.r_[self.tail, samples]
        base = self.total - len(self.tail)
        self.total += len(samples)
        n, m = self.ratio
        length = self.p.length * m // n
        self.tail = x[-length - 512 :].copy()
        if len(x) < length:
            return
        y = resample_poly(x.conj() if self.p.wide else x, n, m)
        size = len(y) - self.p.length + 1
        if size < 1:
            return
        L = len(self.ref)
        fsk = self.p.kind == "fsk"
        repeat = 1 if fsk else 12
        v = (
            abs(oaconvolve(y[: size + repeat * L - 1], self.ref[::-1].conj(), "valid"))
            ** 2
        )
        score = sum(v[j * L : j * L + size] for j in range(repeat))
        starts = (
            find_peaks(
                np.r_[-1.0, score, -1.0],
                distance=int(0.75 * self.slot * n / m),
                height=max(1e-8, 5 * score.mean()),
            )[0]
            - 1
        )
        for i in starts:
            pos = base + round(i * m / n)
            if pos - self.last < 0.75 * self.slot:
                continue
            try:
                if fsk:
                    symbols = y[i : i + self.p.length].reshape(-1, 40)
                    bits = (symbols[:, 10:] * symbols[:, :-10].conj()).imag.sum(
                        axis=1
                    ) > 0
                    d = whiten_fsk(np.packbits(bits[32:]).tobytes())
                else:
                    d = self.p.decode_at(y, i)
            except ValueError:
                continue
            if valid(d, self.down):
                self.last = pos
                yield d


def stream(mode, down):
    return RadioLink(down) if mode == "2440-flrc" else PacketStream(mode, down)


def geometry(mode):
    period = MODES[mode][0]
    return period * 2400, max(1, round(36 / period))


@contextmanager
def device(uri, serial, usb, mode):
    slot, count = geometry(mode)
    wide = mode.startswith("2440")
    import iio

    c = iio.Context(uri)
    c.set_timeout(2500)
    p = c.find_device("ad9361-phy")
    dac = c.find_device("cf-ad9361-dds-core-lpc")
    adc = c.find_device("cf-ad9361-lpc")
    if c.attrs["hw_serial"] != serial or p.debug_attrs["loopback"].value != "0":
        raise RuntimeError("identity or loopback")
    if any(
        float(ch.attrs["scale"].value)
        for ch in dac.channels
        if ch.id.startswith("altvoltage")
    ):
        raise RuntimeError("DDS")
    tl = p.find_channel("altvoltage1", True).attrs
    rl = p.find_channel("altvoltage0", True).attrs
    off = tl["powerdown"]
    put(off, 1)
    t = p.find_channel("voltage0", True).attrs
    r = p.find_channel("voltage0", False).attrs
    # Separate the two directions to reject local TX leakage.
    a, b = (2440000000, 2460000000) if not usb else (2460000000, 2440000000)
    if not wide:
        a, b = (868000000, 888000000) if not usb else (888000000, 868000000)
    setup = [
        (r["gain_control_mode"], "manual"),
        (r["hardwaregain"], (54 if usb else 60) if wide else (57 if usb else 61)),
        (t["hardwaregain"], -5 if wide else -18),
        (t["sampling_frequency"], FS),
        (tl["frequency"], a),
        (rl["frequency"], b),
        (r["rf_bandwidth"], 1600000),
        (t["rf_bandwidth"], 1600000),
    ]
    other = p.find_channel("voltage1", True)
    if other is not None:
        setup.append((other.attrs["hardwaregain"], -89))
    old = [k.value.split()[0] for k, v in setup]
    try:
        for k, v in setup:
            if v == FS:
                k.value = str(v)
                if abs(int(k.value) - FS) > 2:
                    raise RuntimeError("sample rate")
            else:
                put(k, v)
        for dev in [adc, dac]:
            for ch in dev.channels:
                if ch.scan_element:
                    ch.enabled = ch.id in ("voltage0", "voltage1")
        rb = iio.Buffer(adc, count * slot, False)
        tb = iio.Buffer(dac, count * slot, False)
        try:
            yield tb, rb, off
        finally:
            put(off, 1)
            del tb, rb
    finally:
        put(off, 1)
        for (k, v), prev in reversed(list(zip(setup, old))):
            k.value = prev
        value = off.value
        print("TX off", "usb" if usb else "eth", value, flush=True)
        if value != "1":
            raise RuntimeError("TX shutdown not verified")


class Path:
    def __init__(self, down, mode="2440-flrc"):
        self.mode = mode
        self.down = down
        self.cap = 82 if down else 64
        self.source = queue.Queue(256)
        self.dest = queue.Queue(256)
        self.sent = self.received = self.bytes = self.gaps = 0
        self.prev = None

    def tx(self, buf, stop):
        modem = stream(self.mode, self.down)
        slot, count = geometry(self.mode)
        offset = (
            (1720 if self.down else -1700)
            if self.mode.startswith("2440")
            else (620 if self.down else -605)
        )
        phase = np.exp(2j * np.pi * offset * np.arange(slot) / FS)
        pending = bytearray()
        start = time.monotonic()
        while not stop.is_set():
            q = np.zeros((count * slot, 2), "<i2")
            for i in range(count):
                while len(pending) < self.cap and not self.source.empty():
                    pending.extend(self.source.get_nowait())
                chunk = bytes(pending[: self.cap])
                del pending[: self.cap]
                d = pack(self.sent, self.down, chunk)
                self.sent += 1
                x = modem.encode(d) * phase
                q[i * slot : (i + 1) * slot] = np.rint(np.c_[x.real, x.imag] * 21000)
            if stop.is_set():
                break
            if buf.write(bytearray(q.tobytes())) != q.nbytes:
                raise RuntimeError("DMA")
            buf.push()
            stop.wait(max(0, start + self.sent * slot / FS - time.monotonic() - 0.055))

    def rx(self, buf, stop):
        modem = stream(self.mode, self.down)
        with ThreadPoolExecutor(1) as pool:
            pending = pool.submit(buf.refill)
            while not stop.is_set():
                pending.result()
                raw = buf.read()
                pending = pool.submit(buf.refill)
                q = np.frombuffer(raw, "<i2").astype("f").view("F")
                q -= q.mean()
                for d in modem.decode(q):
                    seq = d[2] & 7
                    if self.prev is not None:
                        self.gaps += (seq - self.prev - 1) % 8
                    self.prev = seq
                    self.received += 1
                    chunk = unpack(d, self.down)
                    self.bytes += len(chunk)
                    if chunk:
                        self.dest.put_nowait(chunk)


def telemetry(kind, limited):
    return not limited or kind in {
        "HEARTBEAT",
        "COMMAND_ACK",
        "STATUSTEXT",
        "GPS_RAW_INT",
        "GLOBAL_POSITION_INT",
        "ATTITUDE",
        "SYS_STATUS",
        "VFR_HUD",
        "EKF_STATUS_REPORT",
        "EXTENDED_SYS_STATE",
        "HOME_POSITION",
        "AUTOPILOT_VERSION",
        "MISSION_ACK",
        "MISSION_COUNT",
        "MISSION_ITEM_INT",
        "TIMESYNC",
        "SYSTEM_TIME",
        "BATTERY_STATUS",
    }


class Router:
    def __init__(self, up, down):
        from pymavlink.dialects.v20 import ardupilotmega as mav

        self.up, self.down = up, down
        self.peer = None
        self.stats = Counter()
        self.sel = selectors.DefaultSelector()
        self.fc = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.fc.bind(("127.0.0.1", 14680))
        self.gcs = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.gcs.bind(("127.0.0.1", 14681))
        for s in [self.fc, self.gcs]:
            self.sel.register(s, selectors.EVENT_READ)
        self.parsers = [mav.MAVLink(None), mav.MAVLink(None)]
        for p in self.parsers:
            p.robust_parsing = True
        self.inputs = {}
        self.fcstream = mav.MAVLink(None)
        self.fcstream.robust_parsing = True
        self.limited = down.mode != "2440-flrc"
        self.last_sent = {}

    def enqueue(self, path, data):
        try:
            path.source.put_nowait(data)
        except queue.Full:
            if path is not self.down:
                raise RuntimeError(
                    "uplink stalled; stopping instead of queuing stale commands"
                ) from None
            self.stats["telemetry_dropped"] += 1

    def pump(self):
        from pymavlink.dialects.v20 import ardupilotmega as mav

        from circle_flight import checked_peer, sitl_identity

        for _ in range(32):
            ready = self.sel.select(0)
            if not ready:
                break
            for key, _ in ready:
                sock = key.fileobj
                data, addr = sock.recvfrom(65535)
                if sock is self.fc:
                    if self.peer is None:
                        self.peer = sitl_identity()
                    if self.peer[0] == addr:
                        if not self.limited:
                            self.enqueue(self.down, data)
                            continue
                        for msg in self.fcstream.parse_buffer(data) or []:
                            kind = msg.get_type()
                            now = time.monotonic()
                            if not telemetry(kind, True) or (
                                kind
                                in (
                                    "GPS_RAW_INT",
                                    "ATTITUDE",
                                    "SYS_STATUS",
                                    "VFR_HUD",
                                    "BATTERY_STATUS",
                                    "EKF_STATUS_REPORT",
                                    "SYSTEM_TIME",
                                )
                                and now - self.last_sent.get(kind, 0) < 0.48
                            ):
                                self.stats["filtered"] += 1
                                continue
                            self.last_sent[kind] = now
                            self.enqueue(self.down, bytes(msg.get_msgbuf()))
                elif self.peer and addr[0] == "127.0.0.1" and addr[1] in (14550, 14551):
                    if addr not in self.inputs:
                        p = mav.MAVLink(None)
                        p.robust_parsing = True
                        self.inputs[addr] = p
                    for msg in self.inputs[addr].parse_buffer(data) or []:
                        if msg.get_type() != "BAD_DATA":
                            self.stats["qgc" if addr[1] == 14550 else "flight"] += 1
                            self.enqueue(self.up, bytes(msg.get_msgbuf()))
        for path, parser in zip([self.up, self.down], self.parsers):
            while not path.dest.empty():
                for msg in parser.parse_buffer(path.dest.get_nowait()) or []:
                    if msg.get_type() == "BAD_DATA":
                        self.stats["invalid"] += 1
                        continue
                    if msg.get_type() in (
                        "HEARTBEAT",
                        "COMMAND_ACK",
                        "COMMAND_LONG",
                        "GLOBAL_POSITION_INT",
                    ):
                        self.stats[msg.get_type()] += 1
                    if path.down:
                        for port in [14550, 14551]:
                            self.gcs.sendto(msg.get_msgbuf(), ("127.0.0.1", port))
                    elif self.peer:
                        self.fc.sendto(msg.get_msgbuf(), checked_peer(self.peer))


def power_down(eth, usb):
    try:
        put(eth, 1)
    finally:
        put(usb, 1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--two-80db-cables", action="store_true", required=True)
    for key in ["eth", "usb"]:
        parser.add_argument("--" + key, nargs=2, required=True)
    parser.add_argument("--seconds", type=int, required=True)
    parser.add_argument("--sitl", action="store_true")
    parser.add_argument("--mode", choices=MODES, default="2440-flrc")
    a = parser.parse_args()
    if not 1 <= a.seconds <= 240 or a.eth[1] == a.usb[1]:
        parser.error("invalid bench")
    stop = threading.Event()
    cancelled = False
    finished = False

    def cancel(*_):
        nonlocal cancelled
        cancelled = True

    def finish(*_):
        nonlocal finished
        finished = True

    for sig in [signal.SIGINT, signal.SIGTERM]:
        signal.signal(sig, cancel)
    if a.sitl:
        # Only the sweep's explicit post-flight stop is normal completion.
        signal.signal(signal.SIGUSR1, finish)
    up, down = Path(False, a.mode), Path(True, a.mode)
    with ExitStack() as stack:
        eth = stack.enter_context(device(*a.eth, False, a.mode))
        usb = stack.enter_context(device(*a.usb, True, a.mode))
        pool = stack.enter_context(ThreadPoolExecutor(4))
        jobs = []
        try:
            for path, tx, rx in [(up, eth, usb), (down, usb, eth)]:
                jobs.append(pool.submit(path.rx, rx[1], stop))
            for dev in [eth, usb]:
                if cancelled or finished:
                    raise SystemExit(130)
                put(dev[2], 0)
            for path, tx in [(up, eth), (down, usb)]:
                if cancelled or finished:
                    raise SystemExit(130)
                jobs.append(pool.submit(path.tx, tx[0], stop))
            start = last = time.monotonic()
            data = bytes(range(250)) * 16
            got = [bytearray(), bytearray()]
            loaded = False
            if a.sitl:
                router = Router(up, down)
            while (
                not cancelled and not finished and time.monotonic() - start < a.seconds
            ):
                time.sleep(0.005)
                for j in jobs:
                    if j.done():
                        j.result()
                        raise RuntimeError("worker stopped")
                if a.sitl:
                    router.pump()
                else:
                    if not loaded and time.monotonic() - start > 1:
                        for path in [up, down]:
                            path.source.put(data)
                        loaded = True
                    for path, buf in zip([up, down], got):
                        while not path.dest.empty():
                            buf.extend(path.dest.get_nowait())
                if time.monotonic() - last > 2:
                    last = time.monotonic()
                    print(
                        round(last - start, 1),
                        [
                            (p.sent, p.received, p.gaps, p.bytes, p.source.qsize())
                            for p in (up, down)
                        ],
                        router.stats if a.sitl else "",
                        flush=True,
                    )
        finally:
            stop.set()
            power_down(eth[2], usb[2])
            pool.shutdown()
            for job in jobs:
                job.result()
            del eth, usb, jobs
    if cancelled:
        raise SystemExit(130)
    if not a.sitl:
        print("byte checks", [(len(g), g == data) for g in got])
        if not loaded:
            raise RuntimeError("byte test did not start")
        if any(g != data for g in got):
            raise SystemExit(BYTE_MISMATCH)


if __name__ == "__main__":
    main()
