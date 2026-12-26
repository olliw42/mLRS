import json
import sys
from pathlib import Path

import numpy as np

from modem import MODES, Modem, frame

root = Path(sys.argv[1])
rows = []
for m in MODES:
    for tx in ("eth", "usb"):
        path = root / (tx + "-" + m)
        r = json.loads((path / "result.json").read_text())
        down = tx == "usb"
        ds = [frame(i, down) for i in range(16)]
        with np.load(path / "capture.npz") as data:
            got = Modem(m).receive(data["x"], down)
        if (
            got != ds
            or (path / "received.bin").read_bytes() != b"".join(ds)
            or r["background"]
            or not r["tx_off"]
        ):
            raise RuntimeError(path)
        rows.append(r)
print(
    len(rows),
    sum(r["ok"] for r in rows),
    sum(r["lost"] for r in rows),
    sum(r["bad"] for r in rows),
)
print(sum(91 * r["ok"] for r in rows))
