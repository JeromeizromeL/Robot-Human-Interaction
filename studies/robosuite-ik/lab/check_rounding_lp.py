"""Independent 1,001-tick linear programs for the quantized 200 mm lift.

No constant hidden velocity, endpoint extremum or rolling sum is imposed.
Requires NumPy and SciPy. Run with python -m lab.check_rounding_lp.
"""
import csv
from fractions import Fraction
from pathlib import Path

import numpy as np
from scipy.optimize import linprog
from scipy.sparse import csr_matrix, eye, kron, vstack

from rounded_peak import read_log

EXAMPLE = Path(__file__).resolve().parents[1] / "data/rounding/lift.csv"


def solve():
    with EXAMPLE.open(newline="", encoding="utf-8") as f:
        table = list(csv.DictReader(f))
    samples = np.array([int(row["tick"]) for row in table])
    q = np.array([int(row["position"]) for row in table])
    v = np.array([int(row["velocity"]) for row in table])
    if not np.array_equal(samples, np.arange(0, 1001, 25)):
        raise ValueError("expected 41 uniformly spaced samples")
    # Variables are 1001 signed tick velocities, 41 sampled heights, and radius.
    ticks, n = 1001, len(samples)
    variables = eye(ticks + n + 1, format="csr")
    rates, places, slack = variables[:ticks], variables[ticks:-1], variables[-1]
    sums = kron(eye(n - 1), np.ones((1, 25)))
    equalities = (places[1:] - places[:-1]) - (sums @ rates[1:]) / 500
    free_ticks = rates[np.arange(ticks) % 25 != 0]
    bounds = [(None, None)] * (ticks + n) + [(0, None)]
    for i, center in zip(samples, v):
        bounds[i] = (center - 0.5, center + 0.5)
    tolerance = vstack([slack] * n)
    pos = vstack([places - tolerance, -places - tolerance])
    rhs = np.r_[q, -q, np.zeros(2 * free_ticks.shape[0])]
    hidden = vstack([free_ticks, -free_ticks])
    objective = slack.toarray().ravel()
    costs = {}
    for tick in samples:
        for sign in (1, -1):
            # This sample's signed speed must be at least each hidden speed.
            rows = np.arange(hidden.shape[0])
            use = csr_matrix((np.full(len(rows), sign), (rows, np.full(len(rows), tick))), shape=hidden.shape)
            inequalities = vstack([pos, hidden - use], format="csr")
            result = linprog(
                objective,
                A_ub=inequalities,
                b_ub=rhs,
                A_eq=equalities,
                b_eq=np.zeros(n - 1),
                bounds=bounds,
                method="highs-ds",
                options={"primal_feasibility_tolerance": 1e-9},
            )
            if result.success:
                worst = max(
                    np.max(inequalities @ result.x - rhs),
                    np.max(np.abs(equalities @ result.x)),
                    np.max(np.abs(result.x[samples] - v)) - 0.5,
                )
                if worst > 1e-7:
                    raise ArithmeticError("linear-program solution violates the original constraints")
                costs[int(tick), sign] = result.fun
            elif result.status != 2:
                raise ArithmeticError(result.message)
    return costs


def main():
    costs = solve()
    with EXAMPLE.open(encoding="utf-8") as stream:
        reference = read_log(stream, dt=Fraction(1, 500), steps=25, rate_error="0.5", all_branches=True)
    expected = {
        (25 * branch.index, 1 if branch.rate >= 0 else -1): float(branch.radius)
        for branch in reference.alternatives
    }
    if costs.keys() != expected.keys():
        raise ValueError("feasible signs differ on the lift")
    delta = max(abs(a - expected[key]) for key, a in costs.items())
    if delta > 1e-7:
        raise ValueError(f"linear programs disagree by {delta} mm")
    print(f"82 sign/sample combinations. {len(costs)} feasible. Largest discrepancy {delta:.3g} mm.")
    print(f"Minimum position radius {min(costs.values()):.4f} mm. Exact value {reference.radius} mm.")


if __name__ == "__main__":
    main()
