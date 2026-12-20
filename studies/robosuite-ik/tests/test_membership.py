"""Independent finite enumeration and endpoint tests for log-only diagnosis."""

from itertools import combinations
from math import inf

import numpy as np
import pytest

from membership import certify


def oracle(q, y, cap, scale, bounds, k, bad):
    """Project onto each joint interval and enumerate *both* groups and omissions."""
    m, n = q.shape
    scores = {}
    for group in combinations(range(n), k):
        by_row = []
        for i in range(m):
            ordinary = []
            for j in range(n):
                lo, hi = bounds[j] if bounds is not None else (-inf, inf)
                if j in group:
                    lo, hi = max(lo, q[i, j] - cap[j]), min(hi, q[i, j] + cap[j])
                closest = min(max(y[i, j], lo), hi)
                ordinary.append(abs(y[i, j] - closest) / scale[j])
            by_row.append(max(ordinary))
        scores[group] = min(
            max((by_row[i] for i in keep), default=0) for keep in combinations(range(m), max(0, m - bad))
        )
    return scores


def assert_witness(witness, q, y, cap, scale, box, k, b):
    assert len(witness.group) == k and len(witness.removed) <= b
    assert len(set(witness.group)) == k
    for i, start in enumerate(q):
        if i in witness.removed:
            continue
        for j, x in enumerate(start):
            tol = witness.threshold * scale[j] + 2e-13
            if j in witness.group:
                assert abs(y[i, j] - x) <= cap[j] + tol
            if box is not None:
                assert box[j, 0] - tol <= y[i, j] <= box[j, 1] + tol


def test_scores_match_complete_group_and_row_enumeration():
    rng = np.random.default_rng(28817)
    for case in range(144):
        m = 1 + case % 6
        n = 1 + (case // 6) % 6
        k, b = int(rng.integers(n + 1)), int(rng.integers(m + 1))
        length = rng.uniform(0.1, 7, n)
        box = np.column_stack((np.zeros(n), length)) if case % 4 < 2 else None
        q = rng.uniform(0, 1, (m, n)) * length
        y = rng.uniform(-0.1, 1.1, (m, n)) * length
        cap = rng.uniform(0.01, 0.3, n) * length
        if case % 5 == 0:
            # Repeated rows and ties are allowed.
            y[:] = y[0]
            q[:] = q[0]
        brute = oracle(q, y, cap, length, box, k, b)
        ordered = sorted(brute.values())
        for method in ("rows", "groups", "auto"):
            cert = certify(q, y, cap, length, size=k, corrupt=b, bounds=box, method=method)
            for rank, witness in enumerate([cert.first, cert.second]):
                if rank == len(ordered):
                    assert witness is None
                    break
                assert witness.threshold == pytest.approx(ordered[rank], abs=1e-12)
                assert brute[witness.group] == pytest.approx(witness.threshold, abs=1e-12)
                assert_witness(witness, q, y, cap, length, box, k, b)
            if cert.second:
                assert cert.first.group != cert.second.group
            for error in [0.015, 0.13, 0.75]:
                feasible = [g for g, value in brute.items() if value <= error]
                expected = {0: "inconsistent", 1: "unique"}.get(len(feasible), "ambiguous")
                assert cert.status(error) == expected
                assert cert.members(error) == (feasible[0] if len(feasible) == 1 else None)


def test_two_different_bad_rows_cannot_be_excused_separately():
    # The first two axes have one violation each, but they are different rows.
    # At most one row may be bad, and the third axis is always over the cap.
    q = np.zeros((3, 3))
    y = [[2, 0, 4], [0, 2, 4], [0, 0, 4]]
    cert = certify(q, y, [1] * 3, [1] * 3, size=2, corrupt=1)
    assert cert.status(0) == "inconsistent"
    assert cert.first.threshold == 1
    assert cert.members(1) == (0, 1)
    assert cert.second.threshold == 3
    assert cert.members(np.nextafter(3.0, 0)) == (0, 1)
    assert cert.status(3) == "ambiguous" and cert.members(3) is None


def test_distinct_competitor_not_just_a_different_row_mask():
    q = np.zeros((4, 3))
    y = [[0, 4, 9], [0, 4, 7], [0, 4, 9], [0, 8, 7]]
    cert = certify(q, y, [1] * 3, [1] * 3, size=1, corrupt=1)
    assert cert.first.threshold == 0 and cert.first.group == (0,)
    assert cert.second.threshold == 3 and cert.second.group == (1,)
    assert cert.second.removed == (3,)


def test_same_readings_different_known_group_sizes():
    q = np.zeros((2, 3))
    y = [[0.5, 1.0, 3.0], [0.5, 1.0, 2.0]]

    def cert(k):
        return certify(q, y, [1.0] * 3, [1.0] * 3, size=k)

    assert cert(1).status(0.0) == "ambiguous"
    assert cert(2).members(0.0) == (0, 1)
    assert cert(3).status(0.0) == "inconsistent"


def test_range_applies_even_to_a_nonmember():
    q = [[0, 0]]
    cap, scale = [1, 1], [2, 4]
    obs = [[0.0, 6.0]]
    open_world = certify(q, obs, cap, scale, size=1)
    constrained = certify(q, obs, cap, scale, size=1, bounds=[[-1, 1], [-2, 2]])
    assert open_world.first.threshold == 0
    assert constrained.first.threshold == 1
    assert constrained.second.threshold == 1.25


def test_dropping_all_rows_cannot_create_information():
    x = np.zeros((2, 2))
    result = certify(x, x, [1, 1], [1, 1], size=1, corrupt=8)
    assert result.status(0) == "ambiguous"
    assert result.members(1) is None


def test_invalid_parameters():
    q = np.zeros((3, 2))
    args = (q, q, [1, 1], [1, 1])
    for kwargs in [
        dict(size=3),
        dict(size=True),
        dict(size=-1),
        dict(size=1, corrupt=0.1),
        dict(size=1, method="ignore"),
        dict(size=1, bounds=[[-1, 1]]),
        dict(size=1, bounds=[[-1, 1], [1, 2]]),
    ]:
        with pytest.raises(ValueError):
            certify(*args, **kwargs)
    with pytest.raises(ValueError):
        certify(q, q[:2], [1, 1], [1, 1], size=1)
    cert = certify(*args, size=1)
    for x in [np.nan, np.inf, -0.1, False, "0"]:
        with pytest.raises(ValueError):
            cert.members(x)


def test_clean_radius_matches_all_competing_groups_and_adversarial_rows():
    from membership import clean_margin

    rng = np.random.default_rng(528)
    for n in range(2, 8):
        for k in range(1, n):
            length = rng.uniform(1, 3, n)
            cap = length * rng.uniform(0.05, 0.1, n)
            q = rng.uniform(0, 1, size=(6, n)) * length
            truth = tuple(sorted(rng.choice(n, k, replace=False)))
            y = rng.uniform(0, 1, size=q.shape) * length
            y[:, truth] = np.clip(y, q - cap, q + cap)[:, truth]
            box = np.column_stack([np.zeros(n), length])
            for b, e in [(0, 0), (0, 1), (1, 0), (1, 1), (2, 1), (3, 0)]:
                # A rival can discard both explanations' corruption budgets
                # and all known erasures. Check every rival and discarded set.
                scores = oracle(q, y, cap, length, box, k, 2 * b + e)
                rival = min(value for group, value in scores.items() if group != truth)
                delta = clean_margin(q, y, cap, length, size=k, corrupt=b, erased=e)
                assert delta == pytest.approx(rival, abs=1e-12)


def test_marginal_cases_and_midpoint_for_a_known_group_size():
    from membership import clean_margin

    # One known limited joint. The clean commands are exactly representable.
    q = np.zeros((4, 2))
    y = np.array([[1, 5], [1, 4], [1, 3], [1, 2]])
    args = ([1, 1], [1, 1])
    delta = clean_margin(q, y, *args, size=1, corrupt=1, erased=1)
    assert delta == 1.0
    # Erase the first row. The second and third rows support opposing
    # groups. The last is halfway between the two explanations.
    observations = np.array([[1, 4], [1, 1], [1, 1.5]])
    cert = certify(q[1:], observations, *args, size=1, corrupt=1)
    assert cert.members(np.nextafter(0.5, 0)) == (0,)
    assert cert.status(0.5) == "ambiguous"
    assert clean_margin(q, np.zeros_like(q), *args, size=1) == 0
    with pytest.raises(ValueError, match="nominal data"):
        clean_margin(q, y + 8, *args, size=1)
    for size in (0, 2, 3):
        with pytest.raises(ValueError):
            clean_margin(q, y, *args, size=size)
