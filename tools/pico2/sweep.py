#!/usr/bin/env python3
"""Run the SITL circle flight in every mLRS mode / band the LR2021 offers.

Needs running: run_sitl.sh, udp_router.py (Tx probe UART -> 14560 proxy/QGC + 14551),
optionally the QGC proxy on 14560. For each case:
  1. set RF Band + Mode on the Tx CLI (CDC1), pstore (also sets the Rx over the link)
  2. wait for the link, sample the CLI 'stats' for 8 s (LQ, RSSI, SNR, bytes/s)
  3. circle_flight.py over the link: takeoff, one circle, RTL
Appends one JSON line per case to --out.

  sweep.py [--out results.jsonl] [--only 868] [--cases "2:1,2:2"]
"""
import argparse
import glob
import json
import os
import re
import subprocess
import sys
import time

from cdc import open_port, read_for

HERE = os.path.dirname(os.path.abspath(__file__))
PY = os.path.expanduser('~/src/ardu/venv-ap/bin/python')

BANDS = {0: '2.4 GHz', 2: '868 MHz'}
MODES = {0: '50 Hz', 1: '31 Hz', 2: '19 Hz', 3: 'FLRC', 4: 'FSK', 5: '19 Hz 7x'}
MODULATION = {0: 'LoRa', 1: 'LoRa', 2: 'LoRa', 3: 'FLRC', 4: 'FSK', 5: 'LoRa'}
ALL = [(2, 1), (2, 2), (2, 5), (2, 4), (2, 0), (2, 3),
       (0, 0), (0, 1), (0, 2), (0, 3), (0, 4), (0, 5)]


def cli_port():
    g = glob.glob('/dev/serial/by-id/usb-mLRS_Pico2_Core2021_Tx_*-if02')
    return g[0] if g else None


def cli(cmd, wait=1.5):
    for _ in range(20):
        p = cli_port()
        if p:
            try:
                fd = open_port(p)
                read_for(fd, 0.2)
                os.write(fd, (cmd + '\n').encode())
                out = read_for(fd, wait)
                os.close(fd)
                return out.decode(errors='replace')
            except OSError:
                pass
        time.sleep(0.5)
    raise RuntimeError('Tx CLI port not available')


STATS_RE = re.compile(r'(\d+)\((\d+)\),(\d+), ([-\d]+)/ *([-\d]+),([-\d]+), +([-\d]+)/ *([-\d]+); (\d+), (\d+);')


def sample_stats(sec=8.0):
    p = cli_port()
    fd = open_port(p)
    read_for(fd, 0.2)
    os.write(fd, b'stats\n')
    out = read_for(fd, sec).decode(errors='replace')
    os.write(fd, b'x')
    read_for(fd, 0.5)
    os.close(fd)
    rows = [tuple(int(x) for x in m.groups()) for m in STATS_RE.finditer(out)]
    if not rows:
        return None
    rows = rows[1:] or rows  # first line can be partial

    def avg(i):
        return round(sum(r[i] for r in rows) / len(rows), 1)

    return {'lq_tx': avg(0), 'lq_rx': avg(2), 'rssi_tx': avg(3), 'rssi_rx': avg(5),
            'snr_tx': avg(6), 'bytes_up_s': avg(8), 'bytes_down_s': avg(9), 'samples': len(rows)}


def set_case(band, mode):
    # the allowed modes depend on the band, so store the band first, then pick the mode
    out = cli(f'p rf_band = {band}')
    cli('pstore', 5)
    wait_link()
    out += cli(f'p mode = {mode}')
    got_band = re.search(r'RF Band = ([^\[]+)\[(\d+)\]', out)
    got_mode = re.findall(r'Mode = ([^\[]+)\[(\d+)\]', out)
    allowed = cli('p mode = ?')
    if not re.search(rf'^\s*{mode} = ', allowed, re.M):
        return False, f'mode {mode} not offered on band {band}: ' + ' '.join(re.findall(r'(\d+ = [^\r\n]+)', allowed))
    if not got_band or int(got_band.group(2)) != band or not got_mode or int(got_mode[-1][1]) != mode:
        return False, f'set failed: {out!r}'
    cli('pstore', 5)
    return True, ''


def wait_link(timeout=40):
    t_end = time.time() + timeout
    while time.time() < t_end:
        time.sleep(2)
        try:
            out = cli('v', 1.5)
        except RuntimeError:
            continue
        if 'Rx: Pico2' in out:
            return True
    return False


def proxy_snapshot():
    try:
        return json.load(open(os.environ.get('QGC_PROXY_JSON', 'qgc_proxy.json')))
    except (OSError, ValueError):
        return None


def proxy_delta(a, b):
    if not a or not b:
        return None
    keys = ['HEARTBEAT', 'FILE_TRANSFER_PROTOCOL', 'MISSION_COUNT', 'COMMAND_ACK', 'GLOBAL_POSITION_INT']
    to_gcs = {k: b['to_gcs'].get(k, 0) - a['to_gcs'].get(k, 0) for k in keys}
    from_gcs = sum(b['from_gcs'].values()) - sum(a['from_gcs'].values())
    return {'to_qgc': to_gcs, 'from_qgc_msgs': from_gcs}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=os.path.join(HERE, 'sweep_results.jsonl'))
    ap.add_argument('--cases', default='')
    a = ap.parse_args()
    cases = ALL
    if a.cases:
        cases = [tuple(int(x) for x in c.split(':')) for c in a.cases.split(',')]

    for band, mode in cases:
        label = f'{BANDS[band]} / {MODES[mode]}'
        res = {'band': BANDS[band], 'mode': MODES[mode], 'modulation': MODULATION[mode],
               't': time.strftime('%H:%M:%S')}
        print(f'===== {label}', flush=True)
        ok, why = set_case(band, mode)
        if not ok:
            res['status'] = 'not offered' if 'not offered' in why else 'set failed'
            res['note'] = why
            print(json.dumps(res), flush=True)
            open(a.out, 'a').write(json.dumps(res) + '\n')
            continue
        if not wait_link():
            res['status'] = 'no link'
            print(json.dumps(res), flush=True)
            open(a.out, 'a').write(json.dumps(res) + '\n')
            continue
        res['stats'] = sample_stats()
        print('stats', res['stats'], flush=True)
        p0 = proxy_snapshot()
        r = subprocess.run([PY, '-u', os.path.join(HERE, 'circle_flight.py'), '--label', label],
                           capture_output=True, text=True, timeout=400)
        print(r.stdout[-2500:], flush=True)
        flight = None
        for line in r.stdout.splitlines():
            if line.startswith('RESULT '):
                flight = json.loads(line[7:])
        res['flight'] = flight
        res['qgc'] = proxy_delta(p0, proxy_snapshot())
        res['stats_after'] = sample_stats(5)
        res['status'] = 'pass' if flight and flight.get('circle') and flight.get('rtl') and flight.get('landed') else 'fail'
        print(json.dumps(res), flush=True)
        open(a.out, 'a').write(json.dumps(res) + '\n')


if __name__ == '__main__':
    sys.exit(main())
