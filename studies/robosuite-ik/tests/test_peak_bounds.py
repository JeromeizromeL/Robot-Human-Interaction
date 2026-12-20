"""Compare peak inference to independent linear programs and explicit witnesses."""

import math

import numpy as np
import pytest
from scipy.optimize import linprog

from peak_bounds import peak_interval


def linear_program(start, end, dx, dt, m, h):
    # m+1 signed velocities v[0:m+1], plus a bound on their absolute values.
    eye = np.eye(m + 1)
    jump = np.diff(eye, axis=0)
    lhs = np.vstack([jump, -jump, eye, -eye])
    rhs = np.r_[np.full(2 * m, h), np.zeros(2 * (m + 1))]
    peak = np.r_[np.zeros(2 * m), -np.ones(2 * (m + 1))]
    eq = np.zeros((3, m + 2))
    eq[0, 0] = eq[1, m] = 1
    eq[2, 1 : m + 1] = dt

    def optimize(cost):
        res = linprog(
            cost,
            A_ub=np.column_stack([lhs, peak]),
            b_ub=rhs,
            A_eq=eq,
            b_eq=[start, end, dx],
            bounds=[(None, None)] * (m + 1) + [(0, None)],
            method="highs",
        )
        assert res.success
        return res.fun

    objectives = np.eye(m + 2)
    low = optimize(objectives[-1])
    high = max(-optimize(sign * c) for c in objectives[:-1] for sign in (1, -1))
    return low, high


def check_witness(values, peak, start, end, dx, dt, m, jump):
    assert len(values) == m + 1
    assert values[0] == start and values[-1] == end
    np.testing.assert_allclose(math.fsum(values[1:]) * dt, dx, atol=2e-11, rtol=0)
    np.testing.assert_allclose(max(map(abs, values)), peak, atol=2e-11, rtol=0)
    assert max(abs(np.diff(values))) <= jump + 1e-11


def test_random_intervals_against_lp():
    rng = np.random.default_rng(18817)
    for m in range(2, 10):
        for _ in range(8):
            jump = rng.uniform(0.01, 0.35)
            dt = rng.uniform(0.001, 0.05)
            velocity = np.r_[0.0, np.cumsum(rng.uniform(-jump, jump, size=m))] + rng.uniform(-1, 1)
            x = np.sum(velocity[1:]) * dt
            args = (velocity[0], velocity[-1], x)
            expected = linear_program(*args, dt, m, jump)
            result = peak_interval(*args, dt=dt, steps=m, max_change=jump)
            np.testing.assert_allclose([result.lower, result.upper], expected, atol=1e-9, rtol=0)
            check_witness(result.slowest, result.lower, *args, dt, m, jump)
            check_witness(result.fastest, result.upper, *args, dt, m, jump)
            signed = peak_interval(*(-x for x in args), dt=dt, steps=m, max_change=jump)
            np.testing.assert_allclose([signed.lower, signed.upper], expected, atol=1e-9, rtol=0)


def test_exact_examples_and_zero_budget():
    result = peak_interval(0, 0, 0, dt=1, steps=4, max_change=1)
    assert (result.lower, result.upper) == (0, 1)
    check_witness(result.fastest, 1.0, 0, 0, 0, 1, 4, 1)
    steady = peak_interval(0.1, 0.1, 0.005, dt=0.002, steps=25, max_change=0)
    np.testing.assert_allclose([steady.lower, steady.upper], 0.1, atol=1e-12)
    ramp = peak_interval(0, 4, 10, dt=1, steps=4, max_change=1)
    np.testing.assert_allclose(ramp.slowest, [0, 1, 2, 3, 4])
    assert ramp.upper == 4


def test_no_dynamic_assumptions():
    few = peak_interval(-1, 0.5, 0.002, dt=0.004, steps=1)
    assert few.lower == few.upper == 1.0
    two = peak_interval(-1, 0.5, 4.5, dt=1.0, steps=2)
    assert two.slowest == two.fastest == (-1, 4, 0.5)
    many = peak_interval(-1, 0.5, 4.5, dt=1.0, steps=3)
    assert many.slowest == (-1, 2, 2, 0.5)
    assert many.lower == 2.0 and math.isinf(many.upper) and many.fastest is None
    down = peak_interval(-1, -0.5, -4.5, dt=1.0, steps=3)
    assert down.lower == 2.0


def test_impossible_histories_and_invalid_inputs():
    with pytest.raises(ValueError, match="inconsistent"):
        peak_interval(0, 0, 0.001, dt=1, steps=1)
    with pytest.raises(ValueError, match="too far"):
        peak_interval(0, 1, 0.001, dt=1, steps=3, max_change=0.2)
    with pytest.raises(ValueError, match="displacement"):
        peak_interval(0, 0, 1.01, dt=1, steps=2, max_change=1)
    for bad in (0, -1, True, 1.5):
        with pytest.raises(ValueError):
            peak_interval(0, 0, 1, dt=1.0, steps=bad)
    for bad in (float("inf"), float("nan"), True, 1j, "1"):
        with pytest.raises(ValueError):
            peak_interval(bad, 0, 0, dt=1.0, steps=2)
    for bad in (-1, float("nan")):
        with pytest.raises(ValueError):
            peak_interval(0, 0, 0, dt=1, steps=3, max_change=bad)


def test_compare_with_high_rate_trace():
    from inspect_peak import inspect

    before, _ = inspect("before")
    after, windows = inspect("after")
    assert before["unrestricted_lower"] == before["observed"]
    assert after["sampled"] < 0.073 < 0.079 < after["unrestricted_lower"] <= after["observed"]
    assert after["observed"] < 0.085 < 0.33 < after["upper"]
    assert max(windows, key=lambda w: w["observed"])["interval"] == 14
    assert max(windows, key=lambda w: w["unrestricted_lower"])["interval"] == 6
