"""Audit the published measurements with the Python standard library alone."""

import argparse
import csv
import itertools
import json
import math
from pathlib import Path
from statistics import median

DATA = Path(__file__).resolve().parent / "data"
HASH = {
    "before": "06c1fc872cebdf63cd27f1053be19e4b25b069a761865cbbf4859c757bf43c68",
    "after": "ce762383d2b86859925c951d502068bdf6a1a2db40474375744f580ccc2d29bf",
}


def demand(condition, detail):
    if not condition:
        raise ValueError(detail)


def close(x, y, tol=1e-9):
    demand(math.isclose(x, y, rel_tol=tol, abs_tol=tol), f"values differ: {x} versus {y}")


def read_table(path):
    with path.open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def column(rows, key):
    result = [float(r[key]) for r in rows]
    demand(all(map(math.isfinite, result)), f"nonfinite in {key}")
    return result


def check_layouts(rows):
    expected = {"p" + "".join(p) for p in itertools.permutations("012345")}
    out = {}
    demand(len(rows) == 3600, "layout row count")
    for layout in ["plain", "slide", "ball", "free", "floating"]:
        part = [r for r in rows if r["layout"] == layout]
        demand({r["permutation"] for r in part} == expected, layout)
        peaks = {}
        for key in ("dq_max_abs", "q_des_max_abs", "jac_max_abs"):
            peaks[key] = max(column(part, key))
        wrong = sum(max(float(r[k]) for k in peaks) > 1e-6 for r in part)
        over = sum(max(abs(float(r["lift"])), abs(float(r["yaw"]))) > 0.2 + 1e-10 for r in part)
        demand(wrong == sum(column(part, "mismatch")) and over == sum(column(part, "torso_over")), layout)
        out[layout] = dict(n=len(part), mismatches=wrong, torso_over=over, **peaks)
    return out


def goal_stats(goals):
    counts = {}
    for col in ("error_m", "error_rad", "cost"):
        a, b = column(goals, col), column(goals, "box_" + col)
        tol = 1e-10 if col == "cost" else 1e-8
        wins = sum(y < x - tol for x, y in zip(a, b))
        losses = sum(y > x + tol for x, y in zip(a, b))
        counts[col] = dict(
            median=median(a), box_median=median(b), improved=wins, worse=losses, tied=len(a) - wins - losses
        )
    return dict(
        n=len(goals),
        torso_over=sum(abs(v) > 0.2 + 1e-10 for v in column(goals, "torso_dq")),
        right_mismatch=sum(abs(float(r["right_dq"]) - float(r["reference_right"])) > 1e-6 for r in goals),
        peak_rate=max(map(abs, column(goals, "torso_dq"))),
        max_rate_error=max(column(goals, "dq_max_abs")),
        max_goal_error=max(column(goals, "q_des_max_abs")),
        box_gap=max(column(goals, "box_gap")),
        box_kkt=max(column(goals, "box_kkt")),
        box_vs_scipy=max(column(goals, "box_ref_max_abs")),
        max_iterations=int(max(column(goals, "box_iterations"))),
        comparisons=counts,
    )


def check_probes(folder, side):
    report = read_json(folder / "diagnosis.json")
    cases = read_table(folder / "probes.csv")
    names, scales, steps = (report[k] for k in ("joint_names", "scales", "max_step"))
    n = len(names)
    demand(len(cases) == 398 and n == 15, "probe dimensions")
    scores = []
    for i, case in enumerate(cases):
        demand(int(case["row"]) == i, "probe index")
        state = report["states"][case["posture"]]
        row = []
        for j in range(n):
            magnitude = abs(float(case[f"ref{j}"]) - state[j])
            val = max(magnitude - steps[j], 0.0) / scales[j]
            close(val, float(case[f"d{j}"]))
            row.append(val)
        scores.append(row)
    optimum = max(map(min, scores))
    ceiling = min(map(max, zip(*scores)))
    # Head yaw lives outside the gripper kinematic chain. Its unit posture
    # gain gives at most 0.5 rad/s from either of the two prepared states.
    head_bound = (0.1 * 0.5 - 0.1 * 0.2) / scales[1]
    close(optimum, ceiling)
    close(optimum, head_bound)
    close(optimum, report["all_separation"])
    close(optimum, report["pair_enumeration"]["optimum"])
    demand(report["pair_enumeration"]["count"] == math.comb(len(scores), 2), "pair count")
    demand(max(row[3] for row in scores[:71]) < 1e-9, "vertical arm response")
    demand(max(max(row[1:3]) for row in scores[:199]) < 1e-9, "reset head response")

    plan = report["plans"][0]
    demand(plan["budget"] == 1 and len(plan["rows"]) == 1, "one-probe design")
    selected = plan["rows"][0]
    close(min(scores[selected]), optimum)
    close(plan["separation"], optimum)
    for v in plan["midpoint_errors"]:
        close(v, optimum / 2)
    ref, q = plan["reference"][0], plan["position"][0]
    for j in range(n):
        close(ref[j], float(cases[selected][f"ref{j}"]))
        close(q[j], report["states"][cases[selected]["posture"]][j])
    labels = ["disabled", *names]
    demand([r["slot"] for r in plan["checks"]] == labels, "missing diagnostic test")
    # Rebuild each candidate from the reference outputs and classify each trial.
    correct = 0
    errors = []
    for trial in plan["checks"]:
        actual = trial["actual"][0]
        distances = []
        for label in labels:
            maximum = 0.0
            for j, name in enumerate(names):
                value = ref[j]
                if name == label:
                    value = min(q[j] + steps[j], max(q[j] - steps[j], value))
                maximum = max(maximum, abs(actual[j] - value) / scales[j])
            distances.append(maximum)
        compatible = [name for name, d in zip(labels, distances) if d <= 1e-9]
        wanted = trial["slot"] if side == "before" or trial["slot"] == "disabled" else names[0]
        demand(compatible == trial["compatible"] == [wanted], "unexpected identification")
        errors.append(min(distances))
        correct += 1
    return dict(
        n=len(cases),
        selected=selected,
        threshold=optimum,
        noise_radius=optimum / 2,
        verified=correct,
        max_template_error=max(errors),
        tied_optima=[k for k, r in enumerate(scores) if abs(min(r) - optimum) < 1e-12],
    )


def check_guard(rows, goals):
    expected = [("reset", x["kind"], x["case"]) for x in goals]
    expected += [(str(i), "additional", str(j)) for i in range(16) for j in range(16)]
    demand([(x["state"], x["kind"], x["case"]) for x in rows] == expected, "guard order")
    keys = ("right_m", "left_m", "right_rad", "left_rad")

    def hand_rms(row, tag, unit):
        return math.hypot(*(float(row[f"{tag}_{hand}_{unit}"]) for hand in ("right", "left"))) / math.sqrt(2)

    for idx, row in enumerate(rows):
        f = float(row["fraction"])
        demand(f in {0, 1, 0.5, 0.25, 0.125, 0.0625, 0.03125}, "unexpected step fraction")
        changes = [float(row[f"guarded_{k}"]) - float(row[f"patched_{k}"]) for k in keys]
        demand(all(d <= 1e-12 for d in changes), "a guarded pose error increased")
        if f == 0:
            demand(all(abs(d) < 1e-12 for d in changes), "fallback differs from baseline")
        else:
            demand(min(changes) < -1e-10, "no strict improvement")
        if idx < len(goals):
            for unit in ("m", "rad"):
                close(hand_rms(row, "patched", unit), float(goals[idx][f"error_{unit}"]))
                close(hand_rms(row, "full", unit), float(goals[idx][f"box_error_{unit}"]))
        start, end, value = (float(row[f"{tag}_cost"]) for tag in ("patched", "full", "guarded"))
        demand(end <= start + 1e-9 and value <= (1 - f) * start + f * end + 1e-9, "segment objective bound")
    result = {}
    for name, part in (("reset", rows[:199]), ("additional", rows[199:]), ("all", rows)):
        values = column(part, "fraction")
        result[name] = dict(
            count=len(values),
            full=values.count(1),
            fallback=values.count(0),
            shortened=sum(0 < v < 1 for v in values),
            full_worsens_any=sum(
                any(float(r[f"full_{k}"]) > float(r[f"patched_{k}"]) + 1e-9 for k in keys) for r in part
            ),
            medians={
                tag: {unit: median(hand_rms(r, tag, unit) for r in part) for unit in ("m", "rad")}
                for tag in ("patched", "full", "guarded")
            },
        )
    return result


def check_physics(series, motion):
    """Compare every 25th physics state with a 20 Hz controller record."""
    demand(len(series) == 1001, "physics trace length")
    demand([int(r["tick"]) for r in series] == list(range(1001)), "missing integration step")
    for i, t in enumerate(column(series, "time")):
        close(t, i * 0.002)
    close(float(series[0]["torso"]), 0.1)
    close(float(series[0]["error_m"]), 0.2)
    q = [k for k in series[0] if k.startswith("q") and k[1:].isdigit()]
    demand(q == [f"q{i}" for i in range(37)], "unexpected TIAGo state layout")
    for key in q:
        column(series, key)
    errors = column(series, "error_m")
    demand(min(errors) >= 0, "negative RMS error")
    for i, entry in enumerate(series):
        close(float(entry["torso"]), float(entry["q3"]))
        if i:
            change = float(entry["torso"]) - float(series[i - 1]["torso"])
            close(change / 0.002, float(entry["velocity"]))
    for sample, entry in zip(motion, series[25::25]):
        for field, alias in (
            ("end_time", "time"),
            ("torso_after", "torso"),
            ("torso_qvel", "velocity"),
            ("error_m", "error_m"),
        ):
            close(float(sample[field]), float(entry[alias]))
    absolute = list(map(abs, column(series, "velocity")))
    i = absolute.index(max(absolute))
    return dict(
        steps=1000,
        dt=0.002,
        peak_speed=absolute[i],
        peak_time=float(series[i]["time"]),
        first_below_25mm_s=next((float(s["time"]) for s in series if float(s["error_m"]) < 0.025), None),
        rms_m=math.sqrt(math.fsum(x * x for x in errors) / len(errors)),
    )


def audit(root):
    both = {}
    for side in ("before", "after"):
        folder = root / side
        versions = read_json(folder / "versions.json")
        demand(versions["solver_sha256"] == HASH[side], "solver source differs from the published version")
        layouts = check_layouts(read_table(folder / "layouts.csv"))
        wrong = sum(x["mismatches"] for x in layouts.values())
        model = read_json(folder / "model.json")
        demand(
            model["joint_ids"][0] == 3 and model["joint_names"][0] == "robot0_torso_lift_joint",
            "unexpected torso mapping",
        )
        demand(model["joint_names"][3] == "robot0_arm_right_1_joint", "unexpected arm mapping")
        demand(max(abs(row[1]) for row in model["jacobian"]) < 1e-9, "head moved a gripper")
        close(model["dt"], 0.1)
        close(model["max_dq_torso"], 0.2)
        goals = read_table(folder / "goals.csv")
        expected = [("vertical", i) for i in range(-100, 251, 5)] + [("pose", i) for i in range(128)]
        demand([(r["kind"], int(r["case"])) for r in goals] == expected, "missing or shuffled test targets")
        summary = goal_stats(goals)
        rates = column(goals, "torso_dq")
        for x, y in zip(rates, column(goals, "torso_des")):
            close(min(0.35, max(0.0, 0.1 + 0.1 * x)), y)
        demand(summary["box_gap"] <= 1e-9 and summary["box_vs_scipy"] <= 1e-8, "box solver validation")
        example = next(r for r in goals if r["kind"] == "vertical" and int(r["case"]) == 200)
        motion = read_table(folder / "rollout.csv")
        demand(len(motion) == 40, "rollout length")
        for i, row in enumerate(motion):
            close(float(row["end_time"]), 0.05 * (i + 1))
        close(float(example["torso_dq"]), float(motion[0]["torso_command"]))
        close(float(example["torso_des"]), float(motion[0]["torso_goal"]))
        over = sum(abs(v) > 0.2 + 1e-10 for v in column(motion, "torso_command"))
        if side == "after":
            demand(wrong == summary["torso_over"] == over == 0, "patched command check")
            demand(summary["max_rate_error"] < 1e-6 and summary["max_goal_error"] < 1e-6, "reference check")
            demand(summary["comparisons"]["cost"]["worse"] == 0, "worse local objective")
        else:
            demand(wrong > 0 and summary["torso_over"] > 0 and over > 0, "upstream failure did not reproduce")
        both[side] = dict(
            versions=versions,
            layouts=layouts,
            mismatches=wrong,
            goals=summary,
            vertical=goal_stats(goals[:71]),
            pose=goal_stats(goals[71:]),
            lift_rate=float(example["torso_dq"]),
            lift_goal=float(example["torso_des"]),
            motion=dict(
                samples=len(motion),
                over=over,
                max_sampled_velocity=max(map(abs, column(motion, "torso_qvel"))),
                final_error_m=float(motion[-1]["error_m"]),
            ),
            physics=check_physics(read_table(folder / "physics.csv"), motion),
            probe=check_probes(folder, side),
        )
    if (root / "guard.csv").exists():
        both["after"]["guard"] = check_guard(read_table(root / "guard.csv"), goals)
    else:
        print("No optional guard.csv found. Skipping the endpoint experiment.")
    return both


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("data", type=Path, default=DATA, nargs="?")
    parser.add_argument("--write-summary", action="store_true")
    args = parser.parse_args()
    result = audit(args.data)
    if args.write_summary:
        (args.data / "summary.json").write_text(
            json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8"
        )
    for label, stats in result.items():
        print(
            f"{label:6}  layout mismatches {stats['mismatches']:4}/3600   "
            f"torso over limit {stats['goals']['torso_over']:3}/199   "
            f"lift {stats['lift_rate']:.6f} m/s   identified {stats['probe']['verified']}/16"
        )
    print("Checked source identifiers, probe predictions, aggregate counts, limits and error tolerances.")
    if "guard" in result["after"]:
        print("Endpoint guard", result["after"]["guard"]["all"])
