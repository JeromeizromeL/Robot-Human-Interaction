"""Audit the extended two-second reach experiments with the standard library.

The two compressed files for each version contain all trajectory samples
and the corresponding 20 Hz controller observations. Iterating one trial at
a time avoids materializing the entire collection to evaluate the metrics.
"""

import argparse
import csv
import gzip
import json
import math
from itertools import islice
from pathlib import Path
from statistics import median

from verify import DATA, close, column, demand, read_json, read_table

GOALS = [("vertical", i) for i in range(-100, 251, 5)] + [("pose", i) for i in range(128)]
DT = 0.002
TOL = 1e-10
RATE = 0.2


def reaches_band(errors, radius=0.025):
    """Report entry and a terminal 100 ms dwell at a strictly smaller distance."""
    elapsed = next((i for i, error in enumerate(errors) if error < radius), None)
    return elapsed, len(errors) >= 51 and max(errors[-51:]) < radius


def assess(index, goal, controls, trajectory):
    """Check IDs, requested positions, integration and sampling before reducing a trial."""
    kind, case = GOALS[index]
    demand(len(controls) == 40 and len(trajectory) == 1001, f"wrong sample count in {index}")
    demand((goal["kind"], int(goal["case"])) == (kind, case), "static goal label mismatch")
    for rows, field, start in ((controls, "step", 1), (trajectory, "tick", 0)):
        for j, row in enumerate(rows, start):
            demand((int(row["trial"]), row["kind"], int(row["case"])) == (index, kind, case), "wrong trial")
            demand(int(row[field]) == j, f"missing or reordered {field} in {index}")

    height = column(trajectory, "torso")
    velocity = column(trajectory, "velocity")
    errors = column(trajectory, "error_m")
    rates = column(controls, "torso_command")
    angles = column(controls, "error_rad")
    demand(min(errors) >= 0 and min(angles) >= 0, "negative hand error")
    close(height[0], 0.1)
    close(velocity[0], 0.0)
    if kind == "vertical":
        close(errors[0], abs(case) / 1000)
    close(rates[0], float(goal["torso_dq"]))
    close(float(controls[0]["torso_goal"]), float(goal["torso_des"]))
    for j in range(1, len(height)):
        close((height[j] - height[j - 1]) / DT, velocity[j])
    for i, row in enumerate(controls):
        start, end = i * 25, (i + 1) * 25
        close(float(row["end_time"]), end * DT)
        close(float(row["torso_before"]), height[start])
        close(float(row["torso_goal"]), min(0.35, max(0.0, height[start] + 0.1 * rates[i])))
        close(float(row["torso_after"]), height[end])
        close(float(row["torso_qvel"]), velocity[end])
        close(float(row["error_m"]), errors[end])
    # The final sampled velocity contributes one of the 25 displacements.
    # The other 24 must sum to the remainder. Their mean is a peak lower bound.
    means = [abs(((height[i] - height[i - 25]) / DT - velocity[i]) / 24) for i in range(25, len(height), 25)]
    first, sustained = reaches_band(errors)
    speeds = list(map(abs, velocity))
    peak = max(speeds)
    demand(max(means) <= peak + TOL, "interior mean exceeds the observed speed")
    return {
        "trial": index,
        "kind": kind,
        "case": case,
        "over_commands": sum(abs(v) > RATE + TOL for v in rates),
        "peak_command": max(map(abs, rates)),
        "peak_speed": peak,
        "peak_tick": speeds.index(peak),
        "sampled_peak": max(speeds[25::25]),
        "inferred_floor": max(max(speeds[::25]), max(means)),
        "max_jump": max(abs(x - y) for x, y in zip(velocity, velocity[1:])),
        "rms_m": math.sqrt(math.fsum(e**2 for e in errors) / len(errors)),
        "final_m": errors[-1],
        "final_rad": angles[-1],
        "first_below_tick": first,
        "terminal_100ms": sustained,
    }


def scan(root, side):
    saved = read_table(DATA / side / "goals.csv")
    demand(len(saved) == len(GOALS), "unexpected goal count")
    results = []
    with gzip.open(root / f"{side}-motion.csv.gz", "rt", newline="", encoding="utf-8") as fp, gzip.open(
        root / f"{side}-policy.csv.gz", "rt", newline="", encoding="utf-8"
    ) as cp:
        frames, commands = csv.DictReader(fp), csv.DictReader(cp)
        for i, goal in enumerate(saved):
            trace = list(islice(frames, 1001))
            control = list(islice(commands, 40))
            trial = assess(i, goal, control, trace)
            if GOALS[i] == ("vertical", 200):
                # The illustrated reach must match every state used in the original study.
                full = read_table(DATA / side / "physics.csv")
                demand(len(full) == len(trace), "illustrated trace length")
                for a, b in zip(full, trace):
                    for key in ("tick", "torso", "velocity", "error_m"):
                        close(float(a[key]), float(b[key]))
            results.append(trial)
        demand(next(frames, None) is None and next(commands, None) is None, "unexpected trailing rows")
    return results


def summarize(trials):
    def values(key):
        return [row[key] for row in trials]

    return dict(
        trials=len(trials),
        commands=len(trials) * 40,
        over_commands=sum(values("over_commands")),
        over_trials=sum(n > 0 for n in values("over_commands")),
        max_command=max(values("peak_command")),
        max_speed=max(values("peak_speed")),
        median_peak_speed=median(values("peak_speed")),
        speed_above_0p2=sum(x > RATE + TOL for x in values("peak_speed")),
        sampled_above_0p2=sum(x > RATE + TOL for x in values("sampled_peak")),
        floor_above_0p2=sum(x > RATE + TOL for x in values("inferred_floor")),
        median_rms_m=median(values("rms_m")),
        median_final_m=median(values("final_m")),
        median_final_rad=median(values("final_rad")),
        entered_25mm=sum(x is not None for x in values("first_below_tick")),
        last_100ms_below_25mm=sum(values("terminal_100ms")),
        forced_undercount=sum(r["inferred_floor"] > r["sampled_peak"] + TOL for r in trials),
        max_jump=max(values("max_jump")),
        worst_unseen=max(r["peak_speed"] - r["inferred_floor"] for r in trials),
        peak_undercount=sum(d > TOL for d in (r["peak_speed"] - r["sampled_peak"] for r in trials)),
        worst_undercount=max(r["peak_speed"] - r["sampled_peak"] for r in trials),
    )


def paired(before, after):
    """Use the same goal on each side. Differences within TOL count as ties."""
    demand(len(before) == len(after), "lengths differ")
    for a, b in zip(before, after):
        demand(all(a[key] == b[key] for key in ("trial", "kind", "case")), "pairing mismatch")
    changes = {}
    for key in ("peak_command", "peak_speed", "rms_m", "final_m", "final_rad"):
        delta = [b[key] - a[key] for a, b in zip(before, after)]
        changes[key] = dict(
            lower=sum(x < -TOL for x in delta),
            tied=sum(abs(x) <= TOL for x in delta),
            higher=sum(x > TOL for x in delta),
            median_change=median(delta),
            min_change=min(delta),
            max_change=max(delta),
        )
    return {
        "before": summarize(before),
        "after": summarize(after),
        "differences": changes,
        "both_terminal": sum(a["terminal_100ms"] and b["terminal_100ms"] for a, b in zip(before, after)),
        "lower_speed_higher_rms": sum(
            b["peak_speed"] < a["peak_speed"] - TOL and b["rms_m"] > a["rms_m"] + TOL
            for a, b in zip(before, after)
        ),
    }


def audit(root):
    before = scan(root, "before")
    after = scan(root, "after")
    results = {
        "all": paired(before, after),
        "vertical": paired(before[:71], after[:71]),
        "pose": paired(before[71:], after[71:]),
    }
    return results, {"before": before, "after": after}


def audit_files(root, write=False):
    results, trials = audit(root)
    for name, payload in (("summary", results), ("trials", trials)):
        path = root / f"{name}.json"
        if write:
            path.write_text(json.dumps(payload, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        else:
            cached = read_json(path)
            compare(payload, cached)
    return results


def compare(actual, expected):
    """Allow last-bit differences in aggregates when auditing on another machine."""
    if isinstance(actual, dict):
        demand(actual.keys() == expected.keys(), "summary keys differ")
        for key in actual:
            compare(actual[key], expected[key])
    elif isinstance(actual, list):
        demand(len(actual) == len(expected), "summary lengths differ")
        for a, b in zip(actual, expected):
            compare(a, b)
    elif isinstance(actual, float):
        close(actual, expected, tol=1e-12)
    else:
        demand(type(actual) is type(expected) and actual == expected, f"mismatch {actual} vs {expected}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=DATA / "motion")
    parser.add_argument("--write-summary", action="store_true")
    args = parser.parse_args()
    summary = audit_files(args.data, args.write_summary)
    for part, counts in summary.items():
        print(part)
        for side in ("before", "after"):
            group = counts[side]
            print(side, "commands over limit", group["over_commands"], "of", group["commands"])
        print("Peak speed after minus before", counts["differences"]["peak_speed"])
        print("Time-series RMS change", counts["differences"]["rms_m"])
