"""Build a portable offline viewer of every paired TIAGo reach.

Each chart series is stored as little-endian 16-bit integers in increments
of 0.00005 in SI units. Decisions and summaries retain unrounded values.
"""

import argparse
import base64
import csv
import gzip
import json
import struct
from itertools import islice
from pathlib import Path

from audit_motion import GOALS
from verify import DATA, demand, read_json

ROOT = DATA.parent
WEB = Path(__file__).with_name("web")
UNITS = 20000


def encode(path, trials):
    demand(len(trials) == len(GOALS), "missing trials")
    encoded = []
    with gzip.open(path, "rt", encoding="utf-8", newline="") as stream:
        reader = csv.DictReader(stream)
        for i, trial in enumerate(trials):
            demand((trial["kind"], trial["case"]) == GOALS[i], "wrong trial label")
            raw = bytearray()
            for tick, row in enumerate(islice(reader, 1001)):
                demand(int(row["trial"]) == i and int(row["tick"]) == tick, "reordered trace")
                speed = round(abs(float(row["velocity"])) * UNITS)
                error = round(float(row["error_m"]) * UNITS)
                raw.extend(struct.pack("<HH", speed, error))
            demand(len(raw) == 4004, "expected reset and 1,000 steps")
            encoded.append(dict(trial, points=base64.b64encode(raw).decode("ascii")))
        demand(next(reader, None) is None, "unexpected trailing inputs")
    return encoded


def build(folder, dest):
    trials = read_json(folder / "trials.json")
    payload = {"units": UNITS, "summary": read_json(folder / "summary.json")}
    for side in ("before", "after"):
        payload[side] = encode(folder / f"{side}-motion.csv.gz", trials[side])
    html = (WEB / "tracking.html").read_text(encoding="utf-8")
    for name, text in {
        "STYLE": (WEB / "tracking.css").read_text(encoding="utf-8"),
        "SCRIPT": (WEB / "tracking.js").read_text(encoding="utf-8"),
        "DATA": json.dumps(payload, allow_nan=False, separators=(",", ":")).replace("<", r"\u003c"),
    }.items():
        pattern = f"<!--{name}-->"
        demand(html.count(pattern) == 1, "template placeholder missing")
        html = html.replace(pattern, text)
    dest.write_text(html, encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=DATA / "motion")
    parser.add_argument("--out", type=Path, default=ROOT / "tracking.html")
    args = parser.parse_args()
    build(args.data, args.out)
