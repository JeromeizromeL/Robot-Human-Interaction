"""Locate misrouted scalar rate limiters from paired simulator queries.

Run only against a resettable simulator or an offline function. This module
never writes to a device, changes a limit or calls a robot controller.

Rows are independent probes. Columns are consistently named scalar joints.
See the report for the projection identity, the separation calculation, and
the assumptions needed for bounded-error identification.
"""

from dataclasses import dataclass
from functools import lru_cache
from math import comb

import numpy as np


def _matrix(values, name):
    x = np.asarray(values, dtype=float)
    if x.ndim != 2 or min(x.shape) == 0 or not np.isfinite(x).all():
        raise ValueError(f"{name} must be a nonempty finite matrix")
    return x


def _positive(values, n, name):
    x = np.asarray(values, dtype=float)
    if x.shape != (n,) or not np.isfinite(x).all() or np.any(x <= 0):
        raise ValueError(f"{name} must be a finite positive vector of length {n}")
    return x


def templates(position, reference, max_step):
    """Predict outputs for no extra cap (row 0) or a cap on axis j (row j+1).

    position and reference are (probes, axes) arrays. reference contains
    position outputs with only the extra cap disabled. max_step is a vector
    of cap * integration_dt in position units. Returns (axes+1, probes, axes).
    This assumes feasible starting positions, scalar integration, final box
    clipping and a single possible cap after any coupled scaling.
    """
    q = _matrix(position, "position")
    y = _matrix(reference, "reference")
    if q.shape != y.shape:
        raise ValueError("position and reference must have the same shape")
    n = q.shape[1]
    h = _positive(max_step, n, "max_step")
    clipped = np.clip(y, q - h, q + h)
    predictions = np.repeat(y[None], n + 1, axis=0)
    j = np.arange(n)
    predictions[j + 1, :, j] = clipped.T
    return predictions


def visibility(position, reference, max_step, scale):
    """Normalized change each candidate would produce on each probe."""
    q = _matrix(position, "position")
    y = _matrix(reference, "reference")
    if q.shape != y.shape:
        raise ValueError("position and reference must have the same shape")
    h = _positive(max_step, q.shape[1], "max_step")
    return np.maximum(np.abs(y - q) - h, 0) / _positive(scale, q.shape[1], "scale")


def separation(scores, *, include_disabled=True):
    """Minimum pairwise distance for single or independent limiters.

    Include the disabled hypothesis for none-or-one and unrestricted
    independent subsets. Exclude it for any known count 0 < k < n.
    Coupled group rescaling with more than one axis is outside this model.
    """
    scores = _matrix(scores, "scores")
    if np.any(scores < 0):
        raise ValueError("scores cannot be negative")
    peaks = scores.max(axis=0)
    if include_disabled:
        return float(peaks.min())
    if peaks.size < 2:
        raise ValueError("at least two hypotheses are required")
    return float(np.partition(peaks, 1)[1])


def distances(observed, predictions, scale):
    """Return each template's maximum normalized error over all probes."""
    y = _matrix(observed, "observed")
    t = np.asarray(predictions, dtype=float)
    if t.ndim != 3 or t.shape[1:] != y.shape or not t.shape[0] or not np.isfinite(t).all():
        raise ValueError("predictions must have shape (hypotheses, probes, axes)")
    return (np.abs(t - y) / _positive(scale, y.shape[1], "scale")).max(axis=(1, 2))


@dataclass(frozen=True)
class Plan:
    """Probe indices and the exact finite-library separation up to roundoff."""

    rows: tuple
    separation: float


def _cover(scores, threshold, budget, allowed_missing):
    """Find a cover by branching on a remaining axis with few candidate rows."""
    n = scores.shape[1]
    masks = {}
    for i, row in enumerate(scores >= threshold):
        mask = sum(1 << int(k) for k in np.flatnonzero(row))
        if mask:
            masks.setdefault(mask, i)
    options = [[mask for mask in masks if mask & (1 << j)] for j in range(n)]
    order = sorted(range(n), key=lambda j: len(options[j]))

    @lru_cache(maxsize=None)
    def search(todo, slots, skips):
        if todo.bit_count() <= skips:
            return ()
        if slots == 0:
            return None
        j = next(j for j in order if todo & (1 << j))
        choices = sorted(options[j], key=lambda mask: -(mask & todo).bit_count())
        for mask in choices:
            tail = search(todo & ~mask, slots - 1, skips)
            if tail is not None:
                return (masks[mask],) + tail
        if skips:
            return search(todo & ~(1 << j), slots, skips - 1)
        return None

    return search((1 << n) - 1, budget, allowed_missing)


def design(scores, budget, *, include_disabled=True):
    """Maximize the worst pairwise separation using at most budget probes.

    Binary search over observed scores, with exact threshold coverage. A
    zero separation means no design in the library can identify all cases
    under this budget. The search is exponential in the worst case. It is
    intended for small joint counts, e.g. 15 controlled joints on TIAGo.
    """
    scores = _matrix(scores, "scores")
    if not isinstance(budget, (int, np.integer)) or budget < 1:
        raise ValueError("budget must be a positive integer")
    upper = separation(scores, include_disabled=include_disabled)
    if upper == 0:
        return Plan((0,), 0.0)
    levels = np.unique(scores[(scores > 0) & (scores <= upper)])
    left, right, chosen = 0, len(levels), (0,)
    while left < right:
        mid = (left + right) // 2
        result = _cover(scores, levels[mid], budget, 0 if include_disabled else 1)
        if result is None:
            right = mid
        else:
            chosen = result
            left = mid + 1
    margin = separation(scores[list(chosen)], include_disabled=include_disabled)
    return Plan(tuple(sorted(chosen)), margin)


@dataclass(frozen=True)
class Diagnosis:
    """Indices shared by all possible explanations, plus their exact count.

    A count of zero indicates data inconsistent with the specified model.
    Otherwise choose any subset of the uncertain coordinates, respecting
    the remaining count if an exact cardinality was given.
    """

    count: int
    limited: tuple = ()
    unlimited: tuple = ()
    uncertain: tuple = ()
    remaining: int | None = None


def decode(position, reference, observed, max_step, scale, *, error, count=None):
    """Find all compatible independent limiter subsets in O(probes × axes).

    error is a nonnegative normalized bound per reading, accounting for
    any reference error as well. The returned set is exact for a fixed
    reference and box-bounded observations. With uncertain calibration it
    is conservative. No coupled group scaling is assumed after clipping.
    """
    q = _matrix(position, "position")
    ref = _matrix(reference, "reference")
    obs = _matrix(observed, "observed")
    if not (q.shape == ref.shape == obs.shape):
        raise ValueError("position, reference and observed shapes must match")
    n = q.shape[1]
    if count is not None and (not isinstance(count, (int, np.integer)) or not 0 <= count <= n):
        raise ValueError("count must be an integer between 0 and the number of axes")
    if not np.isfinite(error) or error < 0:
        raise ValueError("error must be nonnegative and finite")
    h = _positive(max_step, n, "max_step")
    units = _positive(scale, n, "scale")
    inactive = (np.abs(obs - ref) / units).max(axis=0) <= error
    active = (np.abs(obs - np.clip(ref, q - h, q + h)) / units).max(axis=0) <= error
    if not np.all(active | inactive):
        return Diagnosis(0)

    yes = tuple(np.flatnonzero(~inactive).tolist())
    no = tuple(np.flatnonzero(~active).tolist())
    both = tuple(np.flatnonzero(active & inactive).tolist())
    if count is None:
        return Diagnosis(2 ** len(both), yes, no, both)
    left = int(count) - len(yes)
    if left < 0 or left > len(both):
        return Diagnosis(0)
    if left == 0:
        return Diagnosis(1, yes, tuple(sorted(no + both)), (), 0)
    if left == len(both):
        return Diagnosis(1, tuple(sorted(yes + both)), no, (), 0)
    return Diagnosis(comb(len(both), left), yes, no, both, left)
