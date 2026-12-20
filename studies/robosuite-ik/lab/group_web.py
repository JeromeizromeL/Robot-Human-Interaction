"""Encode every recorded GR1 response as sparse differences from calibration.

The browser restores the four complete observations in physical order before
diagnosis. Values round to 12 decimal places in radians. The catalogue
deduplicates identical rounded values. No membership labels are inputs
to the decoder.
"""

import csv
import gzip
import json
import math
from itertools import combinations


def gr1_data(root):
    path = root / "data" / "groups"

    def read(name):
        return json.loads((path / name).read_text(encoding="utf-8"))

    info = read("before/gr1.json")
    if info != read("after/gr1.json"):
        raise ValueError("reference mismatch between the two solvers")
    references = [p["reference"] for p in info["probes"]]
    steps = info["dt"] * info["limit"]
    names = [
        n.removeprefix("robot0_").replace("torso_", "").replace("_", " ").capitalize() for n in info["names"]
    ]
    scales = [b - a for a, b in info["bounds"]]
    radius = read("summary.json")["before"]["gr1"]["radius"]
    groups = list(combinations(range(len(names)), 3))
    values = {}

    def capture(tag):
        encoded = []
        with gzip.open(path / tag / "gr1.csv.gz", "rt", newline="", encoding="utf-8") as f:
            trial = csv.DictReader(f)
            for indices in groups:
                change = []
                for i, ref in enumerate(references):
                    row = next(trial)
                    if tuple(map(int, row["slots"].split())) != indices or int(row["probe"]) != i:
                        raise ValueError("wrong GR1 capture order")
                    for j, expected in enumerate(ref):
                        value = float(row[f"y{j}"])
                        if abs(value - expected) < 1e-12:
                            continue
                        rounded = round(value, 12)
                        if not math.isfinite(rounded) or abs(value - rounded) >= 1e-12:
                            raise ValueError("invalid rounded response")
                        change.extend([i * len(names) + j, values.setdefault(rounded, len(values))])
                if len(change) != 2 * 3 * len(references):
                    raise ValueError("unexpected number of informative columns")
                encoded.append(change)
            if next(trial, None) is not None:
                raise ValueError("unexpected extra capture")
        return encoded

    return {
        "names": names,
        "positions": info["q"],
        "references": references,
        "step": steps,
        "scale": scales,
        "radius": radius,
        "cases": groups,
        "before": capture("before"),
        "after": capture("after"),
        "values": list(values),
    }
