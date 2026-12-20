"""Independent checks for robust group localization and probe packing."""

from itertools import combinations, product

import numpy as np
import pytest

from group_probe import design_one_extra, identify, margin
from limit_probe import visibility


def coupled(raw, q, step, subset, length):
    """Apply the same normalized scaling to the selected axes before position clipping."""
    u = raw.copy()
    if subset:
        largest = np.max(np.abs(u[:, list(subset)]) / step[list(subset)], axis=1)
        u[:, list(subset)] /= np.maximum(1, largest)[:, None]
    return np.clip(q + u, 0, length)


def test_minimax_distance_equals_axis_order_statistic():
    rng = np.random.default_rng(23045)
    for n in range(1, 6):
        length = rng.uniform(0.5, 5, n)
        q = rng.uniform(size=(6, n)) * length
        cap = rng.uniform(0.01, 0.1, n) * length
        raw = rng.uniform(-2, 2, size=q.shape) * length
        ref = coupled(raw, q, cap, (), length)
        d = visibility(q, ref, cap, length)
        outputs = [
            coupled(raw, q, cap, [j for j, b in enumerate(mask) if b], length)
            for mask in product([0, 1], repeat=n)
        ]
        pairwise = np.array([np.max(np.abs(a - b) / length, axis=1) for a, b in combinations(outputs, 2)])
        # A direct minimum over every pair of group outputs and every possible
        # set of 2*corrupt+erased rows excluded by two competing explanations.
        for b, e in [(0, 0), (0, 1), (1, 0), (1, 1), (2, 1)]:
            brute = min(
                np.max(pairwise[:, idx], axis=1).min() for idx in combinations(range(6), 6 - 2 * b - e)
            )
            assert margin(d, corrupt=b, erased=e) == pytest.approx(brute, abs=1e-12)


def test_packing_matches_direct_enumeration():
    rng = np.random.default_rng(13773)
    for _ in range(32):
        scores = rng.integers(0, 8, size=(9, 7)).astype(float)
        scores[scores < 3] = 0
        for corrupt, erased in [(0, 0), (0, 1), (1, 0), (1, 1), (2, 1), (3, 0)]:
            b = 2 * corrupt + erased + 2
            best = max(
                np.sort(scores[list(ix)], axis=0)[1].min() for ix in combinations(range(len(scores)), b)
            )
            plan = design_one_extra(scores, corrupt=corrupt, erased=erased)
            assert len(set(plan.rows)) == len(plan.rows) <= b
            assert plan.separation == best
            assert margin(scores[list(plan.rows)], corrupt=corrupt, erased=erased) == best


def test_coupled_scale_with_saturated_reference_and_arbitrary_lost_and_corrupt_rows():
    q = np.tile([0.5, 0.4, 0.3, 0.6, 0.25], (5, 1))
    step = np.array([0.06, 0.08, 0.10, 0.12, 0.10])
    scale = np.ones(5)
    rng = np.random.default_rng(573)
    raw = rng.uniform(0.24, 1.5, size=q.shape) * rng.choice([-1, 1], size=q.shape)
    ref = coupled(raw, q, step, (), scale)
    assert (q + raw > scale).any()
    d = visibility(q, ref, step, scale)
    boundary = margin(d, corrupt=1, erased=1) / 2
    assert boundary > 0.05
    for mask in product([0, 1], repeat=5):
        axes = tuple(j for j, bit in enumerate(mask) if bit)
        y = coupled(raw, q, step, axes, scale)
        for missing in range(5):
            keep = np.arange(5) != missing
            for bad in range(4):
                obs = y[keep] + 0.96 * boundary * rng.choice([-1, 1], size=(4, 5))
                obs[bad] = rng.normal(size=5)
                got = identify(q[keep], ref[keep], obs, step, scale, error=0.97 * boundary, corrupt=1)
                assert got.status == "identified" and got.guaranteed
                assert got.limited == axes


def test_at_half_margin_one_corrupt_and_one_erasure_are_ambiguous():
    q = np.zeros((5, 1))
    ref = np.array([[5], [4], [3], [2], [2]], dtype=float)
    d = visibility(q, ref, [1], [1])
    radius = margin(d, corrupt=1, erased=1) / 2
    assert radius == 0.5
    # Erase row 0. The next two readings agree with opposite explanations,
    # the remaining two are exactly halfway between the possible outputs.
    y = np.array([[4], [1], [1.5], [1.5]])
    for template in (ref[1:], np.ones_like(y)):
        assert np.sum(np.abs(template - y) > radius) == 1
    decision = identify(q[1:], ref[1:], y, [1], [1], error=radius, corrupt=1)
    assert decision.status == "unresolved" and not decision.guaranteed
    assert decision.unknown == (0,)


def test_disjoint_misses_and_cardinality_lower_bound():
    scores = np.ones((5, 4))
    for j in range(3):
        scores[2 + j, j] = 0
    optimum = design_one_extra(scores, corrupt=1, erased=1)
    assert optimum.rows == tuple(range(5))
    assert optimum.separation == 1
    assert margin(scores[:4], corrupt=1, erased=1) == 0
    assert margin(scores[:3], corrupt=1, erased=1) == 0


def test_uncertain_calibration_and_shared_conflict_budget():
    q = np.zeros((4, 2))
    y0 = np.full_like(q, 2.0)
    obs = np.tile([1.0, 2.0], (4, 1))
    result = identify(q, y0 + 0.04, obs, [1, 1], [1, 1], error=0.4, calibration=0.05)
    assert result.limited == (0,) and result.guaranteed
    obs[0, 0] = 5
    obs[1, 1] = 5
    # One bad reading per axis, but two different whole rows would be needed.
    result = identify(q, y0, obs, [1, 1], [1, 1], error=0.1, corrupt=1)
    assert result.status == "inconsistent" and result.conflicts == (0, 1)
    assert identify([[0]], [[0]], [[0]], [1], [1], error=0).status == "unresolved"


def test_invalid_inputs():
    with pytest.raises(ValueError):
        margin([[2]], corrupt=-1)
    with pytest.raises(ValueError):
        design_one_extra([[-1]])
    with pytest.raises(ValueError):
        identify([[0]], [[1]], [[1, 2]], [1], [1], error=0)
    with pytest.raises(ValueError):
        identify([[0]], [[1]], [[1]], [1], [1], error=np.nan)
