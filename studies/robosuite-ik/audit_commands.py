"""Which logged targets reveal TIAGo's limited joint without a reference?"""

import argparse
import json
from pathlib import Path

import numpy as np

from membership import certify, clean_margin
from verify import DATA, demand, read_json, read_table

ERROR = 0.004  # 0.4% of axis travel, a hypothetical measurement allowance


def check_side(data, commands, side):
    model = read_json(data / side / "model.json")
    names = model["joint_names"]
    observed = read_table(commands / f"{side}.csv")
    expected = [
        (start, kind, trial)
        for start in ("reset", "turned")
        for kind, cases in [("vertical", range(-100, 251, 5)), ("pose", range(128))]
        for trial in cases
    ]
    demand(
        [(r["posture"], r["kind"], int(r["case"])) for r in observed] == expected,
        "missing or reordered command",
    )

    n = len(names)
    q = np.array([[float(r[f"q{j}"]) for j in range(n)] for r in observed])
    y = np.array([[float(r[f"y{j}"]) for j in range(n)] for r in observed])
    posture = np.tile(model["start"], (len(expected), 1))
    posture[199:, names.index("robot0_head_1_joint")] = 0.5
    posture[199:, names.index("robot0_head_2_joint")] = -0.45
    np.testing.assert_allclose(q, posture, atol=1e-12, rtol=0)
    bounds = np.array(model["ranges"])
    scale = np.ptp(bounds, axis=1)
    step = np.full(n, model["dt"] * model["max_dq_torso"])
    demand(np.all((bounds[:, 0] <= y) & (y <= bounds[:, 1])), "infeasible logged output")
    np.testing.assert_allclose(y[60], model["lift_200mm"]["q_des"], atol=1e-12, rtol=0)
    distance = np.maximum(0.0, np.abs(q - y) - step) / scale
    intended = names.index("robot0_torso_lift_joint")
    limited = names.index("robot0_arm_right_1_joint") if side == "before" else intended

    def evaluate(indices):
        qs, ys = q[indices], y[indices]
        check = certify(qs, ys, step, scale, size=1, bounds=bounds)
        plausible = np.flatnonzero(distance[indices].max(axis=0) <= ERROR).tolist()
        demand(limited in plausible, "true assignment excluded")
        demand((check.status(ERROR) == "unique") == (len(plausible) == 1), "incorrect threshold")
        margin = clean_margin(qs, ys, step, scale, size=1)
        # With no erasures or corruptions and all outputs in range, the
        # runner-up threshold and clean separation coincide.
        np.testing.assert_allclose(check.second.threshold, margin, atol=1e-12, rtol=0)
        return {
            "rows": len(indices),
            "status": check.status(ERROR),
            "eligible_slots": plausible,
            "margin": margin,
            "separated_counts": np.sum(distance[indices] > 2 * ERROR, axis=0).tolist(),
        }

    batches = {
        "lift": np.array([60]),
        "vertical": np.arange(71),
        "reset": np.arange(199),
        "turned": np.arange(199, 398),
        "combined": np.arange(398),
    }
    result = {key: evaluate(rows) for key, rows in batches.items()}
    tests = np.sort(distance, axis=1)[:, 1]
    demand(result["reset"]["status"] == "ambiguous", "expected stationary head ambiguity")
    demand(result["combined"]["eligible_slots"] == [limited], "missed the true axis")
    counts = sorted(result["combined"]["separated_counts"])
    result["combined"]["min_nonmember_count"] = counts[1]
    result["combined"]["max_arbitrary_rows_without_losses"] = (counts[1] - 1) // 2
    # Exhibit one log that changes from unique to ambiguous at this boundary.
    # Choose the easiest nonmember to confuse. Make its movement comply
    # in half the separated rows. On overlapping rows use the midpoint.
    rival = min((j for j in range(n) if j != limited), key=lambda j: np.sum(distance[:, j] > 2 * ERROR))
    far = np.flatnonzero(distance[:, rival] > 2 * ERROR)
    b = (len(far) - 1) // 2
    other = y.copy()
    other[:, rival] = np.clip(y[:, rival], q[:, rival] - step[rival], q[:, rival] + step[rival])
    mixed = 0.5 * (y + other)
    mixed[far[:b]] = other[far[:b]]
    mixed[far[b:]] = y[far[b:]]
    first = certify(q, mixed, step, scale, size=1, corrupt=b, bounds=bounds)
    next_case = certify(q, mixed, step, scale, size=1, corrupt=b + 1, bounds=bounds)
    below = clean_margin(q, y, step, scale, size=1, corrupt=b)
    above = clean_margin(q, y, step, scale, size=1, corrupt=b + 1)
    demand(below > 2 * ERROR >= above, "wrong separation endpoint")
    demand(first.members(ERROR) == (limited,), "expected a unique answer at the guaranteed budget")
    demand(next_case.status(ERROR) == "ambiguous", "expected ambiguity above the guarantee")
    demand(next_case.second.group == (rival,), "unexpected rival axis")
    errors = [int(np.sum(np.max(np.abs(mixed - truth) / scale, axis=1) > ERROR)) for truth in (y, other)]
    demand(errors == [b, b + 1], "unexpected errors in the constructed tie")
    result["boundary_example"] = dict(
        alternative_slot=rival,
        separated_count=len(far),
        exceeding_budget_rows=errors,
        budget=b,
        nominal_margin=below,
        next_margin=above,
        next_status=next_case.status(ERROR),
        rival_threshold=next_case.second.threshold,
        projected_rows=far[:b].tolist(),
    )
    result["single_query"] = {
        "rows_above_twice_error": int(np.sum(tests > 2 * ERROR)),
        "best_row": int(tests.argmax()),
        "best_margin": float(tests.max()),
    }
    result["lift"]["torso_dist_to_interval_m"] = float(distance[60, intended] * scale[intended])
    return result


def audit(data, folder):
    return {side: check_side(data, folder, side) for side in ("before", "after")}


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--data", type=Path, default=DATA)
    cli.add_argument("--commands", type=Path, default=DATA / "commands")
    cli.add_argument("--write-summary", action="store_true")
    args = cli.parse_args()
    result = audit(args.data, args.commands)
    path = args.commands / "summary.json"
    if args.write_summary:
        path.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    else:
        demand(result == read_json(path), "command summary differs")
    for side, checks in result.items():
        print(
            side,
            "lift",
            checks["lift"]["eligible_slots"],
            "reset",
            checks["reset"]["eligible_slots"],
            "combined",
            checks["combined"]["eligible_slots"],
            "one query",
            checks["single_query"],
        )
