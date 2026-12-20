"""Reconstruct speed bounds from the low-rate TIAGo logs, then check them."""

import argparse
import json
from pathlib import Path

import numpy as np

from peak_bounds import peak_interval
from verify import DATA, close, column, demand, read_table

STEP = 0.002
COUNT = 25
CHANGE = 0.04


def estimate(controls, change):
    """Use only the 20 Hz log, exact zero reset velocity and integration convention."""
    prev = 0.0
    records = []
    for i, entry in enumerate(controls):
        close(float(entry["end_time"]), (i + 1) * COUNT * STEP)
        q0 = float(entry["torso_before"])
        q1 = float(entry["torso_after"])
        if i:
            close(q0, float(controls[i - 1]["torso_after"]))
        last = float(entry["torso_qvel"])
        obs = (prev, last, q1 - q0)
        plain = peak_interval(*obs, dt=STEP, steps=COUNT)
        bounded = peak_interval(*obs, dt=STEP, steps=COUNT, max_change=change)
        records.append(
            dict(
                interval=i,
                sampled=max(abs(prev), abs(last)),
                unrestricted_lower=plain.lower,
                lower=bounded.lower,
                upper=bounded.upper,
                slowest=bounded.slowest,
                fastest=bounded.fastest,
            )
        )
        prev = last
    return records


def inspect(side, data=DATA, change=CHANGE):
    folder = data / side
    commands = read_table(folder / "rollout.csv")
    records = estimate(commands, change)
    # Only now reveal what actually happened between the readings.
    series = read_table(folder / "physics.csv")
    velocity = np.asarray(column(series, "velocity"))
    demand(len(commands) == 40 and len(series) == 1001, "expected a complete two-second run")
    largest_jump = float(np.abs(np.diff(velocity)).max())
    demand(largest_jump <= change + 1e-12, "instrumented trajectory exceeds assumed increment")
    for i, row in enumerate(records):
        sample = velocity[i * COUNT : (i + 1) * COUNT + 1]
        true = float(np.abs(sample).max())
        close(row["sampled"], max(abs(sample[0]), abs(sample[-1])))
        demand(row["unrestricted_lower"] <= row["lower"] + 1e-12, "lower bound decreased")
        demand(row["lower"] - 1e-12 <= true <= row["upper"] + 1e-12, "peak outside inference")
        for key, field in (("slowest", "lower"), ("fastest", "upper")):
            witness = row[key]
            close(witness[0], sample[0])
            close(witness[-1], sample[-1])
            close(max(map(abs, witness)), row[field])
            close(sum(witness[1:]) * STEP, sum(sample[1:]) * STEP)
            demand(np.abs(np.diff(witness)).max() <= change + 1e-12, "impossible increment")
        row["observed"] = true
    values = {
        key: max(r[key] for r in records)
        for key in ("sampled", "unrestricted_lower", "lower", "upper", "observed")
    }
    values["assumed_change"] = change
    values["observed_change"] = largest_jump
    return values, records


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--data", type=Path, default=DATA)
    cli.add_argument("--max-change", type=float, default=CHANGE, help="allowed velocity change per 2 ms tick")
    args = cli.parse_args()
    for version in ("before", "after"):
        summary, _ = inspect(version, args.data, args.max_change)
        print(version, json.dumps(summary, indent=2))
