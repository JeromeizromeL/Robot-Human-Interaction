"""Check the position tolerance against independent, tick-level linear programs."""
from fractions import Fraction as F
from random import Random

import numpy as np
import pytest
from scipy.optimize import linprog

from rounded_peak import resolution_test


def direct_lp(q, v, dt, steps, error):
    """Optimize every velocity, sampled position and position tolerance.

    Choose a signed rate at one sampled tick to dominate the hidden rates.
    That rate is a decision variable, with no endpoint reduction. Enumerate
    all signed ticks, including those where the chosen sign is impossible.
    """
    n = len(q)
    ticks = 1 + (n - 1) * steps
    # Unknowns are rates at ticks 0..ticks-1, positions, then the tolerance.
    eye = np.eye(ticks + n + 1)
    velocity, position, tolerance = eye[:ticks], eye[ticks:-1], eye[-1]
    bounds = [(None, None)] * (ticks + n) + [(0, None)]
    for i, y in enumerate(v):
        bounds[i * steps] = (float(y - error), float(y + error))
    rows = np.diff(position, axis=0) - float(dt) * velocity[1:].reshape(n - 1, steps, -1).sum(axis=1)
    inside = velocity[np.arange(ticks) % steps != 0]
    costs = []
    for observed in velocity[::steps]:
        for sign in (-1, 1):
            peak = sign * observed
            a = np.vstack((position - tolerance, -position - tolerance, inside - peak, -inside - peak))
            b = np.r_[q, -np.array(q), np.zeros(2 * len(inside))].astype(float)
            lp = linprog(
                tolerance,
                A_ub=a,
                b_ub=b,
                A_eq=rows,
                b_eq=np.zeros(n - 1),
                bounds=bounds,
                method="highs",
                options={"primal_feasibility_tolerance": 1e-9},
            )
            if lp.success:
                costs.append(lp.fun)
            else:
                assert lp.status == 2, lp.message
    return min(costs)


def check_witness(result, q, v, dt, steps, error):
    rho = result.radius
    assert F(0) <= result.independent <= result.shared <= rho
    assert max(abs(x - y) for x, y in zip(result.positions, q)) == rho
    assert all(abs(x - y) <= error for x, y in zip(result.rates, v))
    assert max(map(abs, result.hidden)) <= abs(result.best.rate)
    assert result.rates[result.best.index] == result.best.rate
    assert max(map(abs, result.hidden)) <= max(map(abs, result.rates))
    for i, interior in enumerate(result.hidden):
        delta = dt * ((steps - 1) * interior + result.rates[i + 1])
        assert result.positions[i] + delta == result.positions[i + 1]
    assert not result.missed(rho)
    if rho:
        assert result.missed(rho * F(99999, 100000))
    # For every branch, independently scan *all* pairs of endpoints.
    for branch in result.alternatives:
        lo = [x - error for x in v]
        hi = [x + error for x in v]
        hi[branch.index] = lo[branch.index] = branch.rate
        extra = (steps - 1) * abs(branch.rate)
        losses = {(0, 0, 0): F(0)}
        for i in range(len(q) - 1):
            for j in range(i + 1, len(q)):
                travel = q[j] - q[i]
                losses[i, j, 1] = travel - dt * sum(x + extra for x in hi[i + 1 : j + 1])
                losses[i, j, -1] = dt * sum(x - extra for x in lo[i + 1 : j + 1]) - travel
        assert max(losses.values()) == 2 * branch.radius
        assert losses[(*branch.interval, branch.direction)] == 2 * branch.radius


def test_one_bad_endpoint_cannot_be_spent_twice():
    bound = resolution_test([0, 4, 8], [0] * 3, dt=1, steps=2)
    assert (bound.independent, bound.shared, bound.radius) == (2, 4, 4)
    assert bound.missed(3)
    assert bound.positions == (4, 4, 4)
    assert bound.best.interval == (0, 2)


def test_maximizing_the_sampled_ceiling_alone_can_be_too_optimistic():
    # End rate lies in [-2,0]. Realizing magnitude 2 requires a -2 tick,
    # so it cannot coincide with gaining 2 units at the hidden tick and 0 at the end.
    bound = resolution_test([0, 2], [0, -1], dt=1, steps=2, rate_error=1)
    assert bound.shared == 0
    assert bound.radius == F(1, 2)
    assert bound.positions == (F(1, 2), F(3, 2))
    assert bound.missed("0.49999999999999999999999")
    assert not bound.missed("0.5")


def test_named_examples_and_units():
    attainable = resolution_test([0, ".009", ".013"], [0, "-0.2", 0], dt="0.002", steps=25, rate_error=".01")
    assert attainable.radius == 0
    check = resolution_test([0, ".012", ".016"], [0, "-0.2", 0], dt="0.002", steps=25, rate_error=".01")
    scaled = resolution_test([820, 808, 804], [0, 200, 0], dt="1/500", steps=25, rate_error=10)
    assert check.radius * 1000 == scaled.radius > 0
    quiet = resolution_test([1, 1], [0, 0], dt=1, steps=25, rate_error=0)
    assert quiet.radius == 0 and not quiet.missed(0)
    assert quiet.hidden == (0,)
    drift = resolution_test([10**40, 10**40 + 1], [0, 0], dt=1, steps=2)
    assert drift.radius == F(1, 2)


def test_random_logs_against_full_linear_programs():
    rng = Random(6173)
    for n in (2, 3, 4, 5):
        for steps in (2, 3, 5):
            for error in (F(0), F(1, 5), F(3, 2), F(4)):
                dt = F(1, rng.choice((1, 3, 8)))
                q = [F(rng.randint(-25, 25), 3) for _ in range(n)]
                v = [F(rng.randint(-7, 7), 2) for _ in range(n)]
                bound = resolution_test(q, v, dt=dt, steps=steps, rate_error=error, all_branches=True)
                quick = resolution_test(q, v, dt=dt, steps=steps, rate_error=error)
                assert quick.best == bound.best
                check_witness(bound, q, v, dt, steps, error)
                expected = direct_lp(q, v, dt, steps, error)
                assert abs(float(bound.radius) - expected) < 1e-8


def test_reject_ambiguous_or_malformed_inputs():
    for x in (True, None, "nan", 1j, float("inf"), "1/0"):
        with pytest.raises(ValueError):
            resolution_test([0, x], [0, 0], dt=1, steps=2)
    for steps in (True, 2.0, 0, -1, 1):
        with pytest.raises(ValueError):
            resolution_test([0, 1], [0, 0], dt=1, steps=steps)
    for q, v, dt, error in [
        ([1], [1], 1, 0),
        ([0, 1], [0], 1, 0),
        ([0, 1], [0, 1], 0, 0),
        ([1, 2], [1, 2], 1, -1),
    ]:
        with pytest.raises(ValueError):
            resolution_test(q, v, dt=dt, steps=2, rate_error=error)
    with pytest.raises(ValueError):
        resolution_test([0, 1], [0, 0], dt=1, steps=2).missed(-1)


def test_csv_clock_header_and_units():
    from io import StringIO

    from rounded_peak import read_log

    valid = "tick,position,velocity\n10,100,0\n35,104,72\n60,108,72\n"
    opts = dict(dt="0.002", steps=25, rate_error=".5")
    assert read_log(StringIO(valid), **opts) == resolution_test([100, 104, 108], [0, 72, 72], **opts)
    for bad in (
        valid.replace("tick", "time"),
        valid.replace("35", "36"),
        valid.replace("35", "35.0"),
        valid.replace("35", "10"),
        valid.replace("104", ""),
        valid.replace("104", "105,2"),
        valid.replace("35,104,72", "35,104"),
    ):
        with pytest.raises(ValueError):
            read_log(StringIO(bad), **opts)


def test_rounded_lift_and_exact_boundary():
    from audit_rounding import DATA, TICK, demonstration, verify_history
    from rounded_peak import read_log

    q, v, comparison = demonstration()
    with (DATA / "rounding/lift.csv").open(encoding="utf-8") as f:
        read = read_log(f, dt=TICK, steps=25, rate_error=F(1, 2))
    verify_history(comparison, q, v)
    assert (q[0], q[15]) == (100_000, 159_000)
    assert comparison.best.interval == (0, 15)
    assert comparison.shared == comparison.radius == F(4625, 2)
    assert comparison.independent == F(375, 2)
    assert (read.radius, read.independent) == (F(37, 16), F(3, 16))
    assert read.missed(".5") and not read.missed("2.3125")
    assert max(map(abs, read.rates)) == max(map(abs, read.hidden)) == F(145, 2)
    assert read.positions[0] == F("102.3125")
    assert read.positions[15] == F("156.6875")


def test_rounded_ledgers_are_consistent():
    import csv
    import json

    from audit_rounding import COLUMNS, DATA, GRIDS, aggregate

    with (DATA / "rounding/results.csv").open(encoding="utf-8", newline="") as f:
        source = csv.reader(f)
        assert tuple(next(source)) == COLUMNS
        rows = [(side, *map(int, row)) for side, *row in source]
    assert len(rows) == 398 * len(GRIDS)
    for i, row in enumerate(rows):
        side, trial, grid, one, shared, critical = row[:6]
        assert row[-2] == (critical > grid * 500)
        assert row[-1] >= row[-2]
        assert 0 <= one <= shared <= critical
        assert side == ("before" if i < 199 * len(GRIDS) else "after")
        assert trial == i // len(GRIDS) % 199 and grid == GRIDS[i % len(GRIDS)]
    table = aggregate(rows)
    assert table == json.loads((DATA / "rounding/summary.json").read_text(encoding="utf-8"))


def test_upper_envelope_matches_all_containing_windows():
    from rounded_peak import _containing

    rng = Random(44105)
    for n in range(1, 23):
        values = [rng.randint(-50, 40) for _ in range(n)]
        for price in ({j: rng.randint(0, 12) for j in range(1, n + 1)}, {1: 0, n: 23}):
            got = _containing(values, price)
            want = {
                i: max(sum(values[a:b]) - x * (b - a) for a in range(i) for b in range(i, n + 1))
                for i, x in price.items()
            }
            assert got == want
    assert _containing([7] * 100, {i: 7 for i in range(1, 101)}) == dict.fromkeys(range(1, 101), 0)


def test_fast_search_preserves_the_winning_window_on_ties_and_sign_changes():
    from dataclasses import replace

    rng = Random(37549)
    for n in (2, 3, 5, 8, 16, 27, 41, 90):
        for case in range(12):
            q = [rng.randint(-100, 100) for _ in range(n)]
            v = [rng.randint(-4, 4) for _ in range(n)]
            radius = [0, 1, 2, 10][case % 4]
            if case == 4:
                q = list(range(n))
                v = [0] * n
            config = dict(steps=rng.choice([2, 3, 25]), dt=F(1, rng.choice([1, 10, 500])), rate_error=radius)
            reference = resolution_test(q, v, all_branches=True, **config)
            quick = resolution_test(q, v, **config)
            assert reference.alternatives
            assert quick == replace(reference, alternatives=())


def test_long_constant_log_at_scale():
    size = 8193
    observed = resolution_test(range(0, 2 * size, 2), [0] * size, dt=1, steps=25)
    assert observed.radius == size - 1
    assert observed.independent == 1
    assert observed.best.interval == (0, size - 1)
    assert observed.positions[0] == observed.positions[-1] == size - 1
