"""Build a local lesson from the 20 Hz samples and 500 Hz comparison metrics."""
import argparse
import csv
import gzip
import json
from fractions import Fraction
from itertools import islice
from pathlib import Path

from audit_rounding import GRIDS, RATE_GRID, UM, rounded
from verify import DATA, demand, read_json

ROOT = DATA.parent
WEB = Path(__file__).with_name("web")


def gather(folder, side):
    trials = read_json(folder / "trials.json")[side]
    examples = []
    with gzip.open(folder / f"{side}-policy.csv.gz", "rt", encoding="utf-8", newline="") as f:
        reader = csv.DictReader(f)
        for i, trial in enumerate(trials):
            rows = list(islice(reader, 40))
            demand(len(rows) == 40 and all(int(r["trial"]) == i for r in rows), "incorrect trial order")
            q = [Fraction(rows[0]["torso_before"]) * UM] + [Fraction(r["torso_after"]) * UM for r in rows]
            v = [Fraction(0)] + [Fraction(r["torso_qvel"]) * UM for r in rows]
            examples.append(
                {
                    "sampled": trial["sampled_peak"],
                    "peak": trial["peak_speed"],
                    "peakTick": trial["peak_tick"],
                    "q": [rounded(q, grid) for grid in GRIDS],
                    "v": [y // RATE_GRID for y in rounded(v, RATE_GRID)],
                    "kind": trial["kind"],
                    "case": trial["case"],
                }
            )
        demand(next(reader, None) is None and len(examples) == 199, "expected 199 examples")
    return examples


def build(folder, dest):
    payload = {"grids": GRIDS, "before": gather(folder, "before"), "after": gather(folder, "after")}
    html = (WEB / "rounding.html").read_text(encoding="utf-8")
    for name, text in {
        "STYLE": (WEB / "rounding.css").read_text(encoding="utf-8"),
        "SCRIPT": (WEB / "rounding.js").read_text(encoding="utf-8"),
        "DATA": json.dumps(payload, allow_nan=False, separators=(",", ":")).replace("<", r"\u003c"),
    }.items():
        marker = f"<!--{name}-->"
        demand(html.count(marker) == 1, "template marker")
        html = html.replace(marker, text)
    dest.write_text(html, encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=DATA / "motion")
    parser.add_argument("--out", type=Path, default=ROOT / "rounding.html")
    args = parser.parse_args()
    build(args.data, args.out)
