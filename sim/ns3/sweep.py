#!/usr/bin/env python3
'''
*******************************************************
 Copyright (c) MLRS project
 GPL3
 https://www.gnu.org/licenses/gpl-3.0.de.html
*******************************************************
 sweep.py
 ns-3 link simulation of mLRS on an LR20xx (LR2021)
 version 19.12.2026
********************************************************

Sweeps the mLRS link on an LR20xx (LR2021) over modes, bands, TX powers, propagation and
interference with ns-3.

Runs the `mlrs-link` example of the ns-3 `lr20xx` module (fork ipmgroup/ns-3-dev-git, branch
lr20xx-sim: the ns-3 merge requests !3161 smooth earth and !3163 lr20xx, plus the mlrs-link
example; the ns-3 code is GPL-2.0-only and is not part of mLRS) and writes:
  OUT/raw.csv      every simulated point
  OUT/range.csv    range per case (see --lq-limit)
  OUT/summary.md   the tables in Markdown

Usage:
  NS3_DIR=/path/to/ns-3-dev python3 sim/ns3/sweep.py OUT [--quick]

NS3_DIR must point at a configured and built ns-3 tree with the lr20xx module and examples enabled:
  ./ns3 configure -d optimized --enable-examples --enable-tests \\
        --enable-modules=lr20xx,propagation,mobility,network,core && ./ns3 build
'''

import argparse
import csv
import io
import os
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

# mLRS modes the LR20xx offers per band (Common/setup.h, Mode_allowed_mask for DEVICE_HAS_LR20xx)
MODES = {
    "868": ["31hz", "19hz", "19hz7x", "fsk"],
    "915": ["31hz", "19hz", "19hz7x", "fsk"],
    "2g4": ["50hz", "31hz", "19hz", "flrc"],
}
# TX power at the antenna connector, dBm. LR2021 alone: up to +22 dBm sub-GHz, +12 dBm at 2.4 GHz;
# higher values assume an external PA.
POWERS = {"868": ["14", "22"], "915": ["22", "30"], "2g4": ["12", "20"]}

DIST = [500, 1000, 2000, 3000, 5000, 7000, 10000, 12500, 15000, 17500, 20000, 22500, 25000, 27500,
        30000, 32500, 35000, 37500, 40000, 42500, 45000, 47500, 50000, 55000, 60000, 70000, 80000,
        100000, 120000, 150000]

INTERFERENCE = [
    ("none", "868", []),
    # LoRaWAN-like device near the ground station: 14 dBm, 125 kHz, 1 % duty, 300 m away, on one
    # of our hop channels
    ("lorawan_14dBm_300m_1pct", "868",
     ["--intType=burst", "--intPower=14", "--intDist=300", "--intDuty=0.01", "--intBurstUs=60000",
      "--intBw=125000", "--intFreq=-1"]),
    # 868 MHz ISM device at 100 % duty, 25 mW, 200 kHz wide, 1 km, on one hop channel
    ("ism_14dBm_1km_100pct", "868",
     ["--intType=burst", "--intPower=14", "--intDist=1000", "--intDuty=1.0", "--intBurstUs=1000",
      "--intBw=200000", "--intFreq=-1"]),
    # a second mLRS ground transmitter, same mode, own hop sequence, 22 dBm, 500 m away
    ("mlrs_22dBm_500m", "868",
     ["--intType=same", "--intPower=22", "--intDist=500", "--intDuty=1.0"]),
    ("none", "915", []),
    ("none", "2g4", []),
    # Wi-Fi access point 100 m away, 20 dBm EIRP, 20 MHz on channel 6, 30 % airtime
    ("wifi_20dBm_100m_30pct", "2g4",
     ["--intType=burst", "--intPower=18", "--intDist=100", "--intDuty=0.3", "--intBurstUs=1500",
      "--intBw=20000000", "--intFreq=2437000000"]),
    # Wi-Fi at 20 m (ground station next to a router / phone hotspot)
    ("wifi_20dBm_20m_30pct", "2g4",
     ["--intType=burst", "--intPower=18", "--intDist=20", "--intDuty=0.3", "--intBurstUs=1500",
      "--intBw=20000000", "--intFreq=2437000000"]),
    ("mlrs_12dBm_500m", "2g4",
     ["--intType=same", "--intPower=12", "--intDist=500", "--intDuty=1.0"]),
]

# fspl / tworay-rician: flat earth, range capped at the radio horizon; smoothearth*: spherical
# earth (two-ray + ITU-R P.526 diffraction), no cap
PROPS = ("fspl", "tworay-rician", "smoothearth", "smoothearth-rician")
FLAT = ("fspl", "tworay-rician")


def binary(ns3_dir):
    b = os.path.join(ns3_dir, "build", "src", "lr20xx", "examples")
    names = [n for n in (os.listdir(b) if os.path.isdir(b) else [])
             if n.startswith("ns3") and "mlrs-link" in n]
    # prefer the optimized build when both exist
    for name in sorted(names, key=lambda n: (not n.endswith("-optimized"), n)):
        return os.path.join(b, name)
    sys.exit(f"mlrs-link example not built under {b}: configure ns-3 with --enable-examples "
             "and the lr20xx module, then ./ns3 build")


def ns3_commit(ns3_dir):
    try:
        return subprocess.run(["git", "-C", ns3_dir, "rev-parse", "--short=12", "HEAD"],
                              check=True, capture_output=True, text=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return "unknown"


def run(binpath, args):
    lib = os.path.join(os.path.dirname(binpath), "..", "..", "..", "lib")
    old = os.environ.get("LD_LIBRARY_PATH")
    env = {**os.environ, "LD_LIBRARY_PATH": lib + (os.pathsep + old if old else "")}
    out = subprocess.run([binpath] + args, check=True, capture_output=True, text=True,
                         env=env).stdout
    return list(csv.DictReader(io.StringIO(out)))


def link_ok(p, lq_limit):
    """Link holds at a point: the receiver never goes to failsafe after the first connect, is
    connected for at least 90 % of the run, and the mean LQ is high in both directions (uplink:
    RC/commands, downlink: telemetry)."""
    return (p["failsafes"] == 0 and p["connected_pct"] >= 90.0 and p["lq_up_pct"] >= lq_limit
            and p["lq_down_pct"] >= lq_limit)


def max_range(pooled, lq_limit):
    """Last distance where the link holds, and nearer distances where it does not (gaps)."""
    pts = sorted(pooled, key=lambda p: p["distance_m"])
    good = [p["distance_m"] for p in pts if link_ok(p, lq_limit)]
    if not good:
        return 0.0, []
    last = good[-1]
    gaps = [p["distance_m"] for p in pts if p["distance_m"] < last and not link_ok(p, lq_limit)]
    return last, gaps


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out")
    ap.add_argument("--antenna-gain", default="2", help="antenna gain - cable loss per side, dB")
    ap.add_argument("--vehicle-height", default="100")
    ap.add_argument("--ground-height", default="2")
    ap.add_argument("--speed", default="20", help="vehicle speed for the fading Doppler, m/s")
    ap.add_argument("--k-factor", default="6", help="Rician K, dB")
    ap.add_argument("--duration", default="30", help="simulated seconds per point")
    ap.add_argument("--seeds", type=int, default=3, help="independent runs per point (fading)")
    ap.add_argument("--lq-limit", type=float, default=80.0,
                    help="mean LQ %% (up and down) for the range, besides no failsafe")
    ap.add_argument("--quick", action="store_true", help="10 s per point and one seed")
    a = ap.parse_args()

    ns3 = os.environ.get("NS3_DIR")
    if not ns3:
        sys.exit("set NS3_DIR to the ns-3 tree with the lr20xx module "
                 "(ipmgroup/ns-3-dev-git, branch lr20xx-sim)")
    binpath = binary(ns3)
    commit = ns3_commit(ns3)
    os.makedirs(a.out, exist_ok=True)
    if a.quick:
        a.duration, a.seeds = "10", 1
    common = [f"--antennaGain={a.antenna_gain}", f"--vehicleHeight={a.vehicle_height}",
              f"--groundHeight={a.ground_height}", f"--speed={a.speed}",
              f"--kFactor={a.k_factor}", f"--duration={a.duration}",
              f"--distances={','.join(map(str, DIST))}"]

    jobs = []
    for case, band, extra in INTERFERENCE:
        props = PROPS if case == "none" else ("smoothearth-rician",)
        for mode in MODES[band]:
            for p in POWERS[band]:
                for prop in props:
                    seeds = [1] if prop in ("fspl", "smoothearth") else range(1, a.seeds + 1)
                    for s in seeds:
                        jobs.append((case, band, mode, p, prop, s,
                                     common + extra + [f"--mode={mode}", f"--band={band}",
                                                       f"--txPower={p}", f"--prop={prop}",
                                                       f"--seed={s}"]))

    def work(j):
        rows = run(binpath, j[6])
        for r in rows:
            r.update(case=j[0], seed=j[5])
        return j, rows

    results = []
    with ThreadPoolExecutor(max_workers=os.cpu_count() or 4) as ex:
        for i, (j, rows) in enumerate(ex.map(work, jobs), 1):
            results.append((j, rows))
            print(f"\r{i}/{len(jobs)}", end="", file=sys.stderr, flush=True)
    print(file=sys.stderr)
    if not any(rows for _, rows in results):
        sys.exit("mlrs-link produced no output")

    fields = ["case", "seed"] + [k for k in next(rows for _, rows in results if rows)[0].keys()
                                 if k not in ("case", "seed")]
    with open(os.path.join(a.out, "raw.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields, lineterminator="\n")
        w.writeheader()
        for _, rows in results:
            w.writerows(rows)

    # range per (case, band, mode, power, prop), pooled over seeds: mean LQ, any failsafe counts
    groups = {}
    for j, rows in results:
        key = (j[0], j[1], j[2], j[3], j[4])
        for r in rows:
            groups.setdefault(key, {}).setdefault(float(r["distance_m"]), []).append(r)
    hor_km = 4.12 * (float(a.vehicle_height) ** 0.5 + float(a.ground_height) ** 0.5)
    ranges = []
    for key, by_d in groups.items():
        pooled = []
        for d, rs in by_d.items():
            n = len(rs)
            pooled.append({"distance_m": d,
                           "lq_up_pct": sum(float(r["lq_up_pct"]) for r in rs) / n,
                           "lq_down_pct": sum(float(r["lq_down_pct"]) for r in rs) / n,
                           "connected_pct": min(float(r["connected_pct"]) for r in rs),
                           "failsafes": sum(int(r["failsafes"]) for r in rs),
                           "down_Bps": sum(float(r["down_Bps"]) for r in rs) / n,
                           "row": rs[0]})
        rng, gaps = max_range(pooled, a.lq_limit)
        first = pooled[0]["row"]
        at = {p["distance_m"]: p for p in pooled}
        capped = min(rng, hor_km * 1000) if key[4] in FLAT else rng
        ranges.append({"case": key[0], "band": key[1], "mode_arg": key[2], "mode": first["mode"],
                       "radio": first["radio"], "tx_dbm": key[3], "prop": key[4],
                       "range_km": round(capped / 1000, 1),
                       "gaps_km": " ".join(f"{g / 1000:g}" for g in gaps),
                       "horizon_km": round(hor_km, 1), "period_ms": first["period_ms"],
                       "toa_us": first["toa_us"], "hop": first["hop"],
                       "sens_dbm": first["sens_dbm"],
                       "lq_up_10km_pct": round(at[10000]["lq_up_pct"], 1) if 10000 in at else "",
                       "down_Bps_1km": round(at[1000]["down_Bps"]) if 1000 in at else ""})
    with open(os.path.join(a.out, "range.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(ranges[0].keys()), lineterminator="\n")
        w.writeheader()
        w.writerows(sorted(ranges, key=lambda r: (r["band"], r["case"], r["mode_arg"], r["prop"],
                                                  float(r["tx_dbm"]))))

    def fmt(r):
        return f"{r['range_km']:g}" + (f" (gaps {r['gaps_km']})" if r["gaps_km"] else "")

    seeds_txt = "1 seed" if a.seeds == 1 else f"{a.seeds} seeds"
    md = ["# mLRS on LR2021: ns-3 sweep\n",
          f"ns-3: ipmgroup/ns-3-dev-git @ {commit}. Antenna gain {a.antenna_gain} dB per side, "
          f"vehicle {a.vehicle_height} m, ground {a.ground_height} m, speed {a.speed} m/s, "
          f"Rician K {a.k_factor} dB, {a.duration} s per point x {seeds_txt} (fading cases). "
          f"Range = last distance where the receiver never goes to failsafe, is connected for "
          f">= 90 % of the run and has mean LQ >= {a.lq_limit:g} % up and down; nearer "
          f"distances that fail are listed as gaps. fspl and tworay-rician assume a flat earth "
          f"and are capped at the radio horizon {hor_km:.1f} km; smoothearth and "
          f"smoothearth-rician use a spherical earth (k = 4/3, two-ray + ITU-R P.526 "
          f"diffraction), no cap.\n"]
    idx = {(r["case"], r["band"], r["mode_arg"], r["tx_dbm"], r["prop"]): r for r in ranges}
    for band in ("868", "915", "2g4"):
        pw = POWERS[band]
        for prop in PROPS:
            md.append(f"\n## {band}, {prop}, no interference: range in km\n")
            md.append("| Mode | Radio | frame ms | ToA us | sens dBm | down B/s | "
                      + " | ".join(f"{p} dBm" for p in pw) + " |")
            md.append("|---|---|---|---|---|---|" + "---|" * len(pw))
            for mode in MODES[band]:
                rs = [idx[("none", band, mode, p, prop)] for p in pw]
                r0 = rs[0]
                md.append(f"| {r0['mode']} | {r0['radio']} | {float(r0['period_ms']):g} | "
                          f"{r0['toa_us']} | {r0['sens_dbm']} | {r0['down_Bps_1km']} | "
                          + " | ".join(fmt(r) for r in rs) + " |")
    md.append("\n## Interference, smoothearth-rician: range in km\n")
    md.append("| Band | Case | Mode | power 1 | power 2 |")
    md.append("|---|---|---|---|---|")
    for case, band, _ in INTERFERENCE:
        for mode in MODES[band]:
            rs = [idx[(case, band, mode, p, "smoothearth-rician")] for p in POWERS[band]]
            md.append(f"| {band} | {case} | {rs[0]['mode']} | "
                      + " | ".join(f"{r['tx_dbm']} dBm: {fmt(r)}" for r in rs) + " |")
    with open(os.path.join(a.out, "summary.md"), "w") as f:
        f.write("\n".join(md) + "\n")
    print("\n".join(md))


if __name__ == "__main__":
    main()
