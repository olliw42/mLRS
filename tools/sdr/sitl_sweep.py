"""Run sequential hardware SITL checks. Local simulation only; conducted dual SDR."""

import argparse
import ast
import json
import os
import re
import signal
import subprocess as sp
import sys
from pathlib import Path

from pymavlink import mavutil

from modem import MODES
from rf_bridge import BYTE_MISMATCH


class Cancellation:
    def __init__(self):
        self.deferred = False
        self.pending = False

    def cancel(self, *_):
        self.pending = True
        if not self.deferred:
            self.deferred = True
            raise KeyboardInterrupt

    def checkpoint(self):
        self.deferred = False
        if self.pending:
            raise KeyboardInterrupt


def reap(child, timeout, group=False):
    try:
        child.wait(timeout=timeout)
    except sp.TimeoutExpired:
        if group:
            os.killpg(child.pid, signal.SIGKILL)
        else:
            child.kill()
        child.wait()
        raise


def shutdown_count(lines):
    reports = [line for line in lines if line.startswith("TX off")]
    if len(reports) > 2:
        return 0
    return len(set(reports) & {"TX off eth 1", "TX off usb 1"})


def run(a, mode, guard=None):
    guard = guard or Cancellation()
    root = a.output / mode
    root.mkdir()
    cmd = [
        sys.executable,
        "-u",
        "rf_bridge.py",
        "--two-80db-cables",
        "--eth",
        *a.eth,
        "--usb",
        *a.usb,
        "--mode",
        mode,
        "--seconds",
    ]
    result = {"mode": mode, "pass": False}
    print(mode, "transparent", flush=True)
    with (root / "bytes.log").open("w") as f:
        guard.deferred = True
        test = sp.Popen(cmd + ["7"], stdout=f, stderr=sp.STDOUT, start_new_session=True)
        try:
            guard.checkpoint()
            test.wait()
        except BaseException:
            guard.deferred = True
            test.terminate()
            reap(test, 20)
            raise
    result["byte_off"] = shutdown_count((root / "bytes.log").read_text().splitlines())
    if result["byte_off"] != 2:
        result["error"] = "byte test TX shutdown unverified"
        return result
    if test.returncode:
        result["byte_mismatch"] = test.returncode == BYTE_MISMATCH
        result["error"] = (
            "byte mismatch" if result["byte_mismatch"] else "byte bridge failed"
        )
        return result
    print(mode, "SITL", flush=True)
    with (root / "link.log").open("w") as f:
        guard.deferred = True
        proc = sp.Popen(
            cmd + ["195", "--sitl"], stdout=f, stderr=sp.STDOUT, start_new_session=True
        )
        complete = False
        flight = None
        try:
            guard.checkpoint()
            with mavutil.mavlink_connection("udpin:127.0.0.1:14551") as client:
                h = client.wait_heartbeat(timeout=22)
                if not h or h.get_srcSystem() != 1 or h.base_mode & 128:
                    raise RuntimeError("no disarmed SITL heartbeat")
            if proc.poll() is not None:
                raise RuntimeError("bridge stopped before flight")
            with (root / "flight.log").open("w") as log:
                guard.deferred = True
                flight = sp.Popen(
                    [sys.executable, "-u", "sitl_circle.py", "--label", "RF-" + mode],
                    stdout=sp.PIPE,
                    text=True,
                    start_new_session=True,
                )
                guard.checkpoint()
                for line in flight.stdout:
                    log.write(line)
                    log.flush()
                    if "] circle" in line and "turns" not in line and a.window:
                        sp.run(
                            check=False,
                            args=[
                                "ffmpeg",
                                "-v",
                                "error",
                                "-f",
                                "x11grab",
                                "-window_id",
                                a.window,
                                "-i",
                                ":0",
                                "-frames:v",
                                "1",
                                "-y",
                                str(root / "qgc.png"),
                            ],
                        )
                    if line.startswith("RESULT "):
                        result.update(json.loads(line[7:]))
                flight.wait()
            if flight.returncode or result.get("error") or not result.get("landed"):
                raise RuntimeError("no verified RTL disarm")
            if proc.poll() is not None:
                raise RuntimeError("bridge stopped before flight completion")
            guard.deferred = True
            complete = True
        finally:
            guard.deferred = True
            try:
                if proc.poll() is None:
                    proc.send_signal(signal.SIGUSR1 if complete else signal.SIGTERM)
            finally:
                try:
                    if flight is not None and flight.poll() is None:
                        os.killpg(flight.pid, signal.SIGTERM)
                        reap(flight, 5, group=True)
                finally:
                    reap(proc, 20)
        guard.checkpoint()
    lines = (root / "link.log").read_text().splitlines()
    result["off"] = shutdown_count(lines)
    last = next((line for line in reversed(lines) if "Counter(" in line), "")
    qgc = re.search(r"'qgc': (\d+)", last)
    result["qgc"] = int(qgc[1]) if qgc else 0
    if not last:
        result["error"] = "missing link counters"
        return result
    secs, counters = last.split(" [", 1)
    up, down = ast.literal_eval("[" + counters.split(" Counter")[0])
    result.update(
        up=up,
        down=down,
        seconds=float(secs),
    )
    result["pass"] = bool(
        result["qgc"]
        and result["off"] == 2
        and result.get("circle")
        and result.get("rtl")
        and result["landed"]
        and proc.returncode == 0
    )
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--two-80db-cables", action="store_true", required=True)
    for key in ("eth", "usb"):
        parser.add_argument("--" + key, nargs=2, required=True)
    parser.add_argument("--window")
    parser.add_argument("output", type=Path)
    parser.add_argument("modes", nargs="+", choices=MODES)
    a = parser.parse_args()
    failed = False
    try:
        a.output.mkdir(parents=True)
    except FileExistsError:
        parser.error("output directory must be new")

    guard = Cancellation()
    signal.signal(signal.SIGTERM, guard.cancel)
    signal.signal(signal.SIGINT, guard.cancel)
    for mode in a.modes:
        try:
            guard.checkpoint()
            result = run(a, mode, guard)
        except KeyboardInterrupt:
            result = {"mode": mode, "pass": False, "error": "cancelled"}
        except (
            OSError,
            RuntimeError,
            ValueError,
            SyntaxError,
            sp.SubprocessError,
        ) as exc:
            result = {"mode": mode, "pass": False, "error": type(exc).__name__}
        print(json.dumps(result), flush=True)
        with (a.output / "results.jsonl").open("a") as f:
            f.write(json.dumps(result) + "\n")
        failed |= not result["pass"]
        if not result["pass"] and not result.get("byte_mismatch"):
            break
    if failed:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
