"""Replay membership certificates without supplying uncapped outputs.

Only the group-size metadata, starts, limits, scales and recorded, capped
positions are passed to the estimator. The test harness uses the placement
label to score the result and construct a deliberately misleading row.
"""

import argparse
import json
from itertools import permutations
from math import comb
from pathlib import Path

import numpy as np

from audit_groups import recorded
from membership import certify
from verify import DATA, demand, read_json

NOISE = 0.0039
TOLERANCE = 0.004


def limits(folder, robot):
    meta = read_json(folder / f"{robot}.json")
    # Do not use the probes, calibration data or rate trace here.
    n = len(meta["names"])
    q = np.tile(meta["q"], (4, 1))
    bounds = np.array(meta["bounds"])
    steps = np.full(n, meta["dt"] * meta["limit"])
    scales = np.ptp(bounds, axis=1)
    return q, bounds, steps, scales, tuple(meta["solver_slots"]), meta["names"]


def decoy(q, bounds, steps, scales, truth):
    """Forge an in-range reading consistent with a disjoint group."""
    false_group = tuple(i for i in range(len(q)) if i not in truth)[: len(truth)]
    room = np.where(bounds[:, 1] - q >= q - bounds[:, 0], 1, -1)
    delta = steps + 0.05 * scales
    delta[list(false_group)] = 0.5 * steps[list(false_group)]
    fake = q + room * delta
    demand(np.all(bounds[:, 0] <= fake) and np.all(fake <= bounds[:, 1]), "infeasible decoy")
    return false_group, fake


def challenge(record, fake, scale, missing, bad):
    """Perturb good readings, substitute the decoy, then drop the known loss."""
    signs = 1 - 2 * (np.indices(record.shape).sum(axis=0) % 2)
    y = record + NOISE * signs * scale
    y[bad] = fake
    return np.delete(y, missing, axis=0)


def as_record(outcome):
    def item(w):
        return dict(threshold=w.threshold, group=list(w.group), removed=list(w.removed))

    return dict(first=item(outcome.first), second=item(outcome.second))


def evaluate(folder, robot, side):
    q, bounds, step, scale, intended, names = limits(folder, robot)
    n, k = len(names), len(intended)
    cases = list(permutations(range(4), 2))
    clean, stress = [], []
    sample = None
    worst = None
    for i, (placement, record) in enumerate(recorded(folder / f"{robot}.csv.gz", n, k)):
        expected = placement if side == "before" else intended
        answer = certify(q, record, step, scale, size=k, bounds=bounds)
        demand(answer.members(TOLERANCE) == expected, "wrong unperturbed group")
        clean.append((answer.first.threshold, answer.second.threshold))
        rival, fake = decoy(q[0], bounds, step, scale, expected)
        for missing, bad in cases:
            observed = challenge(record, fake, scale, missing, bad)
            outcome = certify(q[1:], observed, step, scale, size=k, corrupt=1, bounds=bounds)
            demand(outcome.members(TOLERANCE) == expected, "wrong stressed group")
            demand(outcome.first.removed == (bad - int(missing < bad),), "missed corrupt row")
            stress.append((outcome.first.threshold, outcome.second.threshold))
            if worst is None or outcome.second.threshold < worst["second"]["threshold"]:
                worst = dict(case=i + 1, missing=missing, bad=bad, decoy=list(rival), **as_record(outcome))
            if robot == "gr1" and i == 523 and missing == 0 and bad == 1:
                sample = dict(
                    names=names,
                    position=q[1:].tolist(),
                    observed=observed.tolist(),
                    bounds=bounds.tolist(),
                    max_step=step.tolist(),
                    scale=scale.tolist(),
                    size=k,
                    corrupt=1,
                    error=TOLERANCE,
                )
    demand(len(clean) == comb(n, k) and len(stress) == 12 * len(clean), "unexpected trial count")

    def summarize(pairs):
        values = np.array(pairs)
        lower = values[:, 0].max()
        upper = values[:, 1].min()
        demand(lower <= TOLERANCE < upper, "empty common interval")
        return dict(
            decisions=len(pairs),
            greatest_lower_endpoint=float(lower),
            least_upper_endpoint=float(upper),
            median_upper_endpoint=float(np.median(values[:, 1])),
        )

    return dict(clean=summarize(clean), stressed=summarize(stress), closest_rival=worst), sample


def run(groups, dest, write):
    if write:
        dest.mkdir(parents=True, exist_ok=True)

    def check_file(name, obj):
        path = dest / f"{name}.json"
        if write:
            path.write_text(json.dumps(obj, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        else:
            demand(read_json(path) == obj, f"{path} differs from replay")

    summary = dict(injected=NOISE, tolerance=TOLERANCE)
    for side in ("before", "after"):
        summary[side] = {}
        for robot in ("tiago", "gr1"):
            results, sample = evaluate(groups / side, robot, side)
            if sample is not None:
                check_file(f"{side}-case-524", sample)
            summary[side][robot] = results
            print(side, robot, results["stressed"], flush=True)
    check_file("summary", summary)
    print("All known-size certificates agree with the planted groups.")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--groups", type=Path, default=DATA / "groups")
    cli.add_argument("--out", type=Path, default=DATA / "membership")
    cli.add_argument("--write-summary", action="store_true")
    args = cli.parse_args()
    run(args.groups, args.out, args.write_summary)
