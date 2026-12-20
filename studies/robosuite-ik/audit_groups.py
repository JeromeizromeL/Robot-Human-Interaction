"""Replay all grouped-limiter decisions with NumPy, without a simulator."""

import argparse
import csv
import gzip
import json
from itertools import combinations, permutations
from pathlib import Path

import numpy as np

from group_probe import design_one_extra, identify, margin
from limit_probe import visibility
from verify import DATA, demand, read_json, read_table


def recorded(path, n, k):
    """Read consecutive records and reject missing, reordered or duplicated trials."""
    with gzip.open(path, "rt", newline="", encoding="utf-8") as stream:
        table = csv.reader(stream)
        demand(next(table) == ["slots", "probe", *[f"y{j}" for j in range(n)]], "unexpected state layout")
        for expected in combinations(range(n), k):
            outputs = []
            for i in range(4):
                line = next(table)
                actual = tuple(map(int, line[0].split()))
                demand(actual == expected and int(line[1]) == i, "incorrect placement or probe number")
                outputs.append([float(v) for v in line[2:]])
            y = np.array(outputs)
            demand(y.shape == (4, n) and np.isfinite(y).all(), "bad observation")
            yield expected, y
        demand(next(table, None) is None, "extra records")


def expected_output(q, rates, step, indices, bounds):
    """An independent group scaling check using the saved uncapped rates."""
    delta = rates.copy()
    group = list(indices)
    factor = np.maximum(1.0, (np.abs(delta[:, group]) / step[group]).max(axis=1))
    delta[:, group] /= factor[:, None]
    return np.clip(q + delta, *bounds.T)


def check_design(info, robot):
    n = {"gr1": 32, "tiago": 15}[robot]
    demand(len(info["names"]) == n and len(info["probes"]) == 4, "wrong design shape")
    torso = [i for i, name in enumerate(info["names"]) if "torso" in name]
    demand(torso == info["solver_slots"], "wrong corrected slots")
    demand(info["joint_ids"] == {"gr1": [0, 1, 2], "tiago": [3]}[robot], "unexpected model joint IDs")
    bounds = np.array(info["bounds"])
    q = np.tile(info["q"], (4, 1))
    length = np.ptp(bounds, axis=1)
    demand(np.all(q >= bounds[:, 0]) and np.all(q <= bounds[:, 1]), "posture outside limits")
    dt, cap = info["dt"], info["limit"]
    np.testing.assert_allclose([dt, cap, info["global_limit"]], [0.1, 0.2, 4.0])
    step = np.full(n, dt * cap)
    independent = [i for i, name in enumerate(info["names"]) if "_head_" in name or "_leg_" in name]
    maximum = float(np.min(dt * (np.abs(q[0, independent]) - cap) / length[independent]))
    ref = np.array([item["reference"] for item in info["probes"]])
    rates = np.array([item["unscaled_rates"] for item in info["probes"]])
    demand(np.max(np.abs(rates)) < 4, "unexpected global scaling")
    np.testing.assert_allclose(rates[:, independent], -q[:, independent], atol=1e-10, rtol=0)
    np.testing.assert_allclose(np.clip(q + dt * rates, *bounds.T), ref, atol=1e-10, rtol=0)
    matrix = visibility(q, ref, step, length)
    np.testing.assert_allclose([item["visibility"] for item in info["probes"]], matrix, rtol=0, atol=1e-11)
    delta = margin(matrix, corrupt=1, erased=1)
    np.testing.assert_allclose([info["ceiling"], delta], maximum, atol=1e-11, rtol=0)
    targets = {tuple(np.array(item["target"]).ravel()) for item in info["probes"]}
    demand(len(targets) == 4 and delta > 0, "four distinct, informative targets required")
    return q, ref, rates, step, length, bounds, delta


def evaluate(folder, robot, side):
    info = read_json(folder / f"{robot}.json")
    q, ref, rate, step, length, bounds, delta = check_design(info, robot)
    n = len(length)
    torso = tuple(info["solver_slots"])
    dt = info["dt"]
    # Deterministic signs at 99% of the guaranteed supremum. Leave room for
    # roundoff in the dose supplied to the decoder, still below the boundary.
    direction = 1 - 2 * (np.arange(4 * n).reshape(4, n) % 2)
    perturb = direction * (0.99 * delta / 2) * length
    schedule = []
    for missing, bad in permutations(range(4), 2):
        keep = np.arange(4) != missing
        index = bad - int(missing < bad)
        schedule.append((keep, index, q[keep], ref[keep]))
    worst, clean, corrupted, differs, changed = 0.0, 0, 0, 0, 0
    for planted, response in recorded(folder / f"{robot}.csv.gz", n, len(torso)):
        expected = planted if side == "before" else torso
        predicted = expected_output(q, dt * rate, step, expected, bounds)
        worst = max(worst, float(np.max(np.abs(response - predicted) / length)))
        clean_decision = identify(q, ref, response, step, length, error=1e-9)
        demand(clean_decision.guaranteed and clean_decision.limited == expected, "failed clean decision")
        clean += 1
        changed += int(expected != torso)
        single = ref.copy()
        idx = list(expected)
        single[:, idx] = np.clip(ref, q - step, q + step)[:, idx]
        differs += int(np.any(np.abs(response - single) / length > 1e-9))
        noisy = response + perturb
        for keep, bad, qs, refs in schedule:
            obs = noisy[keep]
            obs[bad] = refs[bad]
            answer = identify(qs, refs, obs, step, length, error=0.995 * delta / 2, corrupt=1)
            demand(answer.status == "identified" and answer.guaranteed, "diagnosis failed")
            demand(answer.limited == expected and answer.conflicts == (bad,), "wrong diagnosis")
            corrupted += 1
    demand(worst < 1e-9, "unexpected joint scaling")
    return dict(
        axes=n,
        group=len(torso),
        pairs_per_placement=4,
        placements=clean,
        mislabeled_group=changed,
        clean_decisions=clean,
        stressed_decisions=corrupted,
        differs_from_independent_clip=differs,
        worst_normalized_model_error=worst,
        margin=delta,
        radius=delta / 2,
    )


def library_design(data):
    """Evaluate the finite TIAGo library from the original scalar experiment."""
    rows = read_table(data / "after" / "probes.csv")
    score = np.array([[float(item[f"d{j}"]) for j in range(15)] for item in rows])
    plan = design_one_extra(score, corrupt=1, erased=1)
    ceiling = margin(score, corrupt=1, erased=1)
    count = int(np.sum(score.min(axis=1) >= ceiling))
    demand(count == 2 and len(plan.rows) == 5, "expected five distinct rows at the full margin")
    demand(plan.separation == ceiling, "missed the ceiling")
    missed = [np.flatnonzero(score[i] < ceiling).tolist() for i in plan.rows]
    demand(np.all(np.sum(score[list(plan.rows)] >= ceiling, axis=0) >= 4), "not a fourfold cover")
    return dict(rows=plan.rows, missed=missed, margin=ceiling, fully_visible=count)


def audit(data, groups):
    summary = dict(library=library_design(data))
    for side in ("before", "after"):
        summary[side] = {}
        for tag in ("tiago", "gr1"):
            measured = evaluate(groups / side, tag, side)
            summary[side][tag] = measured
            print(
                side,
                tag,
                measured["placements"],
                "placements,",
                measured["stressed_decisions"],
                "stress cases,",
                measured["mislabeled_group"],
                "misrouted groups",
                flush=True,
            )
    return summary


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=DATA)
    parser.add_argument("--groups", type=Path, default=DATA / "groups")
    parser.add_argument("--write-summary", action="store_true")
    args = parser.parse_args()
    result = audit(args.data, args.groups)
    path = args.groups / "summary.json"
    packed = json.dumps(result, indent=2, allow_nan=False) + "\n"
    if args.write_summary:
        path.write_text(packed, encoding="utf-8")
    else:
        demand(json.loads(packed) == read_json(path), "summary differs from saved results")
    print("All clean and stressed decisions verified.")
