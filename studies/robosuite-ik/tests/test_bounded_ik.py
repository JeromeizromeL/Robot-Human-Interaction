"""Independent checks for the experimental box-constrained solver."""

import itertools

import numpy as np
import pytest
from scipy.optimize import lsq_linear

from bounded_ik import guarded_step, solve, step_bounds


def test_prismatic_pair_and_damping():
    x = solve(np.eye(2), [0.75, 1.0], [-0.2, -4], [0.2, 4], damping=0.5)
    np.testing.assert_allclose(x.velocity, [0.2, 0.8])
    assert x.gap < 1e-12


def test_joint_limit_and_zero_speed():
    q = [0.99, -0.99, 0.2]
    lo, hi = step_bounds(q, [-1] * 3, [1] * 3, [1, 1, 0], 0.1)
    np.testing.assert_allclose(lo, [-1, -0.1, 0])
    np.testing.assert_allclose(hi, [0.1, 1, 0])
    result = solve(np.eye(3), [1, -1, 100], lo, hi, damping=0.1)
    np.testing.assert_allclose(q + 0.1 * result.velocity, [1, -1, 0.2])
    assert result.kkt_error == 0


def test_all_fixed():
    x = solve([[1, 2]], [1], [0, 0], [0, 0], damping=0.2)
    np.testing.assert_array_equal(x.velocity, [0, 0])
    assert x.objective == 0.5
    assert x.gap == 0


def test_single_active_constraint_matches_hessian_formula():
    j = np.array([[1.0, 1.0, 0.0], [0.0, 1.0, 1.0]])
    h = j.T @ j + 0.1**2 * np.eye(3)
    v = np.linalg.solve(h, j.T @ [2, 1])
    col = np.linalg.solve(h, [1, 0, 0])
    expected = v - (v[0] - 0.2) / col[0] * col
    got = solve(j, [2, 1], [-4] * 3, [0.2, 4, 4], damping=0.1)
    np.testing.assert_allclose(got.velocity, expected)


def enumerate_faces(j, b, lo, hi, c, damping):
    # Independent, deliberately exponential reference. Solve every face by
    # the normal equations, discard infeasible candidates, take the best.
    h = j.T @ j + damping**2 * np.eye(len(c))
    f = j.T @ b + damping**2 * c
    best = np.inf
    for face in itertools.product([-1, 0, 1], repeat=len(c)):
        free = np.array(face) == 0
        v = np.where(np.array(face) < 0, lo, hi)
        v[free] = np.linalg.solve(h[free][:, free], f[free] - h[free][:, ~free] @ v[~free])
        if np.all((lo <= v) & (v <= hi)):
            value = 0.5 * (np.linalg.norm(j @ v - b) ** 2 + damping**2 * np.linalg.norm(v - c) ** 2)
            best = min(value, best)
    return best


def test_exhaustive_face_oracle():
    rng = np.random.default_rng(16)
    for n in range(1, 6):
        for _ in range(8):
            j, b, c = rng.normal(size=(3, n)), rng.normal(size=3), rng.normal(size=n)
            lo, hi = -rng.random(n), rng.random(n)
            hi[0] = lo[0] if n % 2 == 0 else hi[0]
            got = solve(j, b, lo, hi, center=c, damping=0.15)
            best = enumerate_faces(j, b, lo, hi, c, 0.15)
            assert abs(got.objective - best) <= got.gap + 1e-12
            assert got.gap < 1e-10


def test_against_scipy_and_permutations():
    rng = np.random.default_rng(109)
    for m, n in [(1, 5), (6, 7), (12, 15), (9, 4)]:
        for trial in range(50):
            j, b, c = rng.normal(size=(m, n)), rng.normal(size=m), rng.normal(size=n)
            if trial % 2:
                j[:, 1] = j[:, 0]
            lo, hi = -rng.random(n), rng.random(n)
            damping = rng.uniform(0.02, 0.6)
            got = solve(j, b, lo, hi, center=c, damping=damping)
            ref = lsq_linear(
                np.vstack((j, damping * np.eye(n))),
                np.r_[b, damping * c],
                bounds=(lo, hi),
                method="bvls",
                tol=1e-13,
            )
            assert ref.success
            assert np.all((lo <= got.velocity) & (got.velocity <= hi))
            np.testing.assert_allclose(got.velocity, ref.x, rtol=1e-7, atol=1e-9)
            assert abs(got.objective - ref.cost) < 1e-10
            assert got.gap < 1e-9
            p = rng.permutation(n)
            other = solve(j[:, p], b, lo[p], hi[p], center=c[p], damping=damping)
            np.testing.assert_allclose(other.velocity, got.velocity[p], atol=1e-9)


def test_invalid_data_and_budget():
    with pytest.raises(ValueError, match="initial position"):
        step_bounds([2], [-1], [1], [2], 0.1)
    with pytest.raises(ValueError, match="inconsistent bounds"):
        solve([[1]], [0], [1], [0], damping=1)
    with pytest.raises(ValueError, match="finite"):
        solve([[np.nan]], [1], [0], [1], damping=1)
    with pytest.raises(ValueError, match="positive"):
        solve([[1]], [0], [0], [1], damping=0)
    with pytest.raises(ValueError, match="twist"):
        solve([[1]], [0, 1], [0], [1], damping=1)
    with pytest.raises(RuntimeError, match="budget"):
        solve([[1, 1]], [1], [-1, -1], [0.1, 0.4], damping=1.0, max_iterations=1)


def test_guarded_step_and_fallback():
    # First criterion always prefers moving to 1. The second prefers 0.3.
    q, e, t = guarded_step([0], [1], lambda v: [abs(1 - v[0]), abs(v[0] - 0.3)])
    np.testing.assert_allclose(q, [0.5])
    np.testing.assert_allclose(e, [0.5, 0.2])
    assert t == 0.5
    q, e, t = guarded_step([0], [1], lambda v: [v[0], 1 - v[0]])
    np.testing.assert_array_equal(q, [0])
    np.testing.assert_array_equal(e, [0, 1])
    assert t == 0
    with pytest.raises(ValueError):
        guarded_step([1], [2], lambda v: [np.nan])


def test_guarded_step_handles_reused_error_storage():
    shared = np.zeros(2)

    def evaluate(x):
        shared[:] = 1.0 - x[0]
        return shared

    q, e, t = guarded_step([0.0], [1.0], evaluate)
    np.testing.assert_array_equal(q, [1])
    assert t == 1.0
    assert np.all(e == 0)
