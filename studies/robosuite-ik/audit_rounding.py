"""Audit evidence for missed speed peaks in rounded logs. Uses only the Python standard library."""
import argparse
import csv
import gzip
import json
from fractions import Fraction as F
from itertools import islice
from pathlib import Path

from rounded_peak import resolution_test
from verify import DATA

# Distances in micrometres and rates in micrometres per second.
UM = 1_000_000
TICK = F(1, 500)
STEPS = 25
RATE_GRID = 1_000
GRIDS = (100, 200, 500, 1_000, 2_000, 5_000, 10_000)
ILLUSTRATION = 60  # 200 mm upward offset
COLUMNS = (
    "side",
    "trial",
    "grid_um",
    "single_nm",
    "shared_nm",
    "critical_nm",
    "sample",
    "signed_rate_um_s",
    "window_start",
    "window_end",
    "direction",
    "miss_proved",
    "actual_peak_missed",
)


def demand(condition, message):
    if not condition:
        raise ValueError(message)


def rounded(values, grid):
    """Nearest grid point, with ties to even. Inputs are exact fractions."""
    return [round(v / grid) * grid for v in values]


def nanometres(micrometres):
    value = micrometres * 1_000
    demand(value.denominator == 1, "expected an integer number of nanometres")
    return int(value)


def infer(heights, speeds, grid):
    q = rounded(heights, grid)
    v = rounded(speeds, RATE_GRID)
    check = resolution_test(q, v, dt=TICK, steps=STEPS, rate_error=RATE_GRID // 2)
    return q, v, check


def demonstration(grid=1_000):
    """Run only on the corrected 20 Hz lift log and the stated initial rest."""
    with (DATA / "after/rollout.csv").open(encoding="utf-8", newline="") as f:
        rows = list(csv.DictReader(f))
    heights = [F(rows[0]["torso_before"]) * UM] + [F(row["torso_after"]) * UM for row in rows]
    speeds = [F(0)] + [F(row["torso_qvel"]) * UM for row in rows]
    return infer(heights, speeds, grid)


def verify_history(check, q, v):
    """The constructed alternative must fit exactly, even on the boundary."""
    demand(0 <= check.independent <= check.shared <= check.radius, "threshold order")
    demand(max(abs(a - b) for a, b in zip(check.positions, q)) == check.radius, "position deviation")
    demand(max(abs(a - b) for a, b in zip(check.rates, v)) <= RATE_GRID // 2, "rate deviation")
    demand(max(map(abs, check.hidden)) <= max(map(abs, check.rates)), "alternative still misses peak")
    for i, hidden in enumerate(check.hidden):
        change = TICK * ((STEPS - 1) * hidden + check.rates[i + 1])
        demand(change == check.positions[i + 1] - check.positions[i], "displacement mismatch")


def truth(rows, trial):
    """Treat the saved decimal velocities as exact and reconstruct positions.

    The summed increments can differ slightly from floating-point positions.
    Both must fit the rounding boxes. The high-rate data never enter infer().
    """
    position = F(rows[0]["torso"]) * UM
    sampled = [position]
    rates = []
    hidden = F(0)
    for i, row in enumerate(rows):
        demand(int(row["trial"]) == trial and int(row["tick"]) == i, "misordered trace")
        rate = F(row["velocity"]) * UM
        if i:
            position += TICK * rate
        if i % STEPS:
            hidden = max(hidden, abs(rate))
        else:
            rates.append(rate)
            if i:
                sampled.append(position)
    demand(len(rows) == 1001 and len(rates) == 41, "incomplete motion")
    return sampled, rates, hidden > max(map(abs, rates))


def experiment(base=DATA / "motion"):
    for side in ("before", "after"):
        with gzip.open(base / f"{side}-policy.csv.gz", "rt", encoding="utf-8", newline="") as f, gzip.open(
            base / f"{side}-motion.csv.gz", "rt", encoding="utf-8", newline=""
        ) as source:
            policies, frames = csv.DictReader(f), csv.DictReader(source)
            for trial in range(199):
                rows = list(islice(policies, 40))
                demand(len(rows) == 40 and all(int(r["trial"]) == trial for r in rows), "policy order")
                q = [F(rows[0]["torso_before"]) * UM] + [F(r["torso_after"]) * UM for r in rows]
                v = [F(0)] + [F(r["torso_qvel"]) * UM for r in rows]
                positions, rates, missed = truth(list(islice(frames, 1001)), trial)
                for grid in GRIDS:
                    centers, speeds, check = infer(q, v, grid)
                    verify_history(check, centers, speeds)
                    demand(all(2 * abs(a - b) <= grid for a, b in zip(positions, centers)), "position box")
                    demand(all(2 * abs(a - b) <= RATE_GRID for a, b in zip(rates, speeds)), "velocity box")
                    proved = check.missed(grid // 2)
                    demand(not proved or missed, "certificate contradicted by high-rate motion")
                    choice = check.best
                    yield (
                        side,
                        trial,
                        grid,
                        nanometres(check.independent),
                        nanometres(check.shared),
                        nanometres(check.radius),
                        choice.index,
                        int(choice.rate),
                        *choice.interval,
                        choice.direction,
                        int(proved),
                        int(missed),
                    )
            demand(next(policies, None) is None and next(frames, None) is None, "trailing rows")


def aggregate(rows):
    report = []
    for side in ("before", "after"):
        for grid in GRIDS:
            group = [dict(zip(COLUMNS, x)) for x in rows if x[0] == side and x[2] == grid]
            demand(len(group) == 199, "group size")
            result = {
                "side": side,
                "position_grid_um": grid,
                "velocity_grid_um_s": RATE_GRID,
                "trials": len(group),
                "actually_missed": sum(r["actual_peak_missed"] for r in group),
                "single": sum(r["single_nm"] > grid * 500 for r in group),
                "shared": sum(r["shared_nm"] > grid * 500 for r in group),
                "exact": sum(r["miss_proved"] for r in group),
                "lift": group[ILLUSTRATION]["miss_proved"],
            }
            report.append(result)
    return report


def sample_csv():
    """Millimetre example for the standalone checker."""
    q, v, _ = demonstration()
    demand(all(z % 1000 == 0 for z in q + v), "example is not on the millimetre grid")
    lines = ["tick,position,velocity"]
    for i, (a, b) in enumerate(zip(q, v)):
        lines.append(f"{i * STEPS},{a // 1000},{b // 1000}")
    return "\n".join(lines) + "\n"


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--write", type=Path, help="save the results to a new directory")
    cli.add_argument(
        "--all", action="store_true", help="verify all rounded records against the supplied audit"
    )
    args = cli.parse_args()
    q, v, result = demonstration()
    verify_history(result, q, v)
    print("Corrected 20 cm reach, 1 mm and 1 mm/s grids")
    print("Single-gap radius in mm", float(result.independent / 1000))
    print("Full-log critical radius in mm", float(result.radius / 1000))
    print("Strict miss at a 0.5 mm radius", result.missed(500))
    print("Critical window in sample numbers", result.best.interval)
    if not args.write and not args.all:
        return
    rows = list(experiment())
    summary = aggregate(rows)
    for row in summary:
        print(*row.values())
    if args.write:
        args.write.mkdir(parents=True, exist_ok=False)
        (args.write / "lift.csv").write_text(sample_csv(), encoding="utf-8")
        with (args.write / "results.csv").open("w", newline="", encoding="utf-8") as f:
            csv.writer(f, lineterminator="\n").writerows([COLUMNS, *rows])
        (args.write / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    if args.all:
        folder = DATA / "rounding"
        demand((folder / "lift.csv").read_text(encoding="utf-8") == sample_csv(), "sample differs")
        with (folder / "results.csv").open(encoding="utf-8", newline="") as f:
            expected = list(csv.reader(f))
        demand([list(map(str, row)) for row in [COLUMNS, *rows]] == expected, "result rows differ")
        demand(summary == json.loads((folder / "summary.json").read_text(encoding="utf-8")), "totals differ")
        print(len(rows), "rounded logs checked against feasible alternatives and 500 Hz measurements.")


if __name__ == "__main__":
    main()
