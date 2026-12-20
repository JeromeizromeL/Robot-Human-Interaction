"""Proof checks and independent combinatorial oracles for limit localization."""

from itertools import combinations

import numpy as np
import pytest

from limit_probe import decode, design, distances, separation, templates, visibility


def pairwise(catalog, scale):
    return min(np.max(np.abs(a - b) / scale) for a, b in combinations(catalog, 2))


def test_projection_identity_and_exact_distance():
    rng = np.random.default_rng(513)
    for n in range(2, 13):
        width = rng.uniform(0.1, 3.0, n)
        q = rng.uniform(size=(20, n)) * width
        q[0] = 0
        q[1] = width
        u = rng.normal(size=(20, n)) * width
        step = rng.uniform(0.0, 0.15, n)
        ref = np.clip(q + u, 0, width)
        pred = templates(q, ref, step)
        for j in range(n):
            limited = u.copy()
            limited[:, j] = np.clip(u[:, j], -step[j], step[j])
            np.testing.assert_allclose(pred[j + 1], np.clip(q + limited, 0, width), atol=1e-14)
        scores = visibility(q, ref, step, width)
        assert separation(scores) == pytest.approx(pairwise(pred, width), abs=1e-13)
        assert separation(scores, include_disabled=False) == pytest.approx(
            pairwise(pred[1:], width), abs=1e-13
        )


@pytest.mark.parametrize("disabled", [True, False])
def test_exact_design_matches_exhaustive_subsets(disabled):
    rng = np.random.default_rng(908)
    for _ in range(36):
        x = rng.integers(0, 9, size=(8, 6)).astype(float)
        x[x <= 4] = 0.0
        for b in (1, 2, 3):
            plan = design(x, b, include_disabled=disabled)
            brute = max(
                separation(x[list(s)], include_disabled=disabled) for s in combinations(range(len(x)), b)
            )
            assert plan.separation == brute
            assert 1 <= len(plan.rows) <= b
            assert len(set(plan.rows)) == len(plan.rows)
            assert separation(x[list(plan.rows)], include_disabled=disabled) == brute


def test_unobservable_axis_and_budget():
    x = [[1, 0, 0], [0, 2, 0]]
    assert design(x, 2).separation == 0
    assert design(x, 1, include_disabled=False).separation == 0
    assert design(x, 2, include_disabled=False).separation == 1
    assert design(np.eye(4), 3).separation == 0
    assert design(np.eye(4), 4).separation == 1


def test_midpoint_requires_strict_inequality():
    catalog = templates([[0, 0]], [[3, 2]], [1, 1])
    y = (catalog[0] + catalog[2]) / 2
    err = distances(y, catalog, [1, 1])
    np.testing.assert_allclose(err, [0.5, 2, 0.5])
    assert sum(err <= 0.5) == 2
    assert sum(err < 0.5) == 0


def test_reject_invalid():
    with pytest.raises(ValueError):
        design([[1, -1]], 1)
    with pytest.raises(ValueError):
        design([[0]], 0)
    with pytest.raises(ValueError):
        visibility([[0]], [[1]], [1], [0])
    with pytest.raises(ValueError):
        distances([[0]], [[[np.nan]]], [1])
    with pytest.raises(ValueError):
        templates([[0, 0]], [[1]], [1])


def test_independent_masks_and_fixed_count_separation():
    rng = np.random.default_rng(99342)
    for n in range(2, 8):
        q = rng.normal(size=(3, n))
        scale = rng.uniform(0.1, 2, n)
        reference = q + rng.normal(size=q.shape)
        cap = rng.uniform(0.2, 0.8, n)
        capped = np.clip(reference, q - cap, q + cap)
        scores = visibility(q, reference, cap, scale)
        masks = [mask for k in range(n + 1) for mask in combinations(range(n), k)]
        ys = {}
        for mask in masks:
            y = reference.copy()
            y[:, list(mask)] = capped[:, list(mask)]
            ys[mask] = y
        assert pairwise(list(ys.values()), scale) == pytest.approx(separation(scores))
        for k in range(1, n):
            subset = [y for mask, y in ys.items() if len(mask) == k]
            assert pairwise(subset, scale) == pytest.approx(separation(scores, include_disabled=False))

        for _ in range(10):
            observed = ys[masks[rng.integers(len(masks))]] + rng.normal(size=q.shape) * 0.05
            epsilon = rng.uniform(0, 1.0)
            for k in [None, *range(n + 1)]:
                actual = decode(q, reference, observed, cap, scale, error=epsilon, count=k)
                wanted = [
                    mask
                    for mask, y in ys.items()
                    if (k is None or len(mask) == k) and np.max(np.abs(y - observed) / scale) <= epsilon
                ]
                assert actual.count == len(wanted)
                if wanted:
                    fixed_on = set.intersection(*(set(item) for item in wanted))
                    fixed_off = set(range(n)) - set.union(*(set(item) for item in wanted))
                    assert set(actual.limited) == fixed_on
                    assert set(actual.unlimited) == fixed_off
                    assert set(actual.uncertain) == set(range(n)) - fixed_on - fixed_off


def test_ambiguous_inconsistent_and_many_axes():
    zeros = np.zeros((1, 128))
    step = np.ones(128)
    all_invisible = decode(zeros, zeros, zeros, step, step, error=0)
    assert all_invisible.count == 2**128
    assert decode(zeros, zeros, zeros, step, step, error=0, count=1).count == 128
    assert decode(zeros, zeros, zeros + 1, step, step, error=0).count == 0
    # A coupled group rescales [4, 1] to [2, 0.5]. No independent cap with
    # maximum step 2 can produce 0.5 on the second coordinate.
    assert decode([[0, 0]], [[4, 1]], [[2, 0.5]], [2, 2], [1, 1], error=1e-9).count == 0
    with pytest.raises(ValueError):
        decode(zeros, zeros, zeros, step, step, error=-1)
