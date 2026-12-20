"""Diagnose a limiter acting on an unknown group, with corrupt observations.

The experiment must be repeatable offline. No control or hardware API is
used. Measurements are next-position outputs, not executed positions.
The extra limiter may scale a whole group together. It must preserve
nonmembers and keep every member within max_step of the start.

The design guarantees concern all possible groups, including the empty
group and singletons. See GROUPS.md for the assumptions and sharp bound.
"""

from dataclasses import dataclass
from functools import lru_cache

import numpy as np

from limit_probe import Plan, _matrix, _positive, visibility


def _count(value, name):
    if isinstance(value, (bool, np.bool_)) or not isinstance(value, (int, np.integer)) or value < 0:
        raise ValueError(f"{name} must be a nonnegative integer")
    return int(value)


def _scores(values):
    data = _matrix(values, "scores")
    if np.any(data < 0):
        raise ValueError("scores cannot be negative")
    return data


def margin(scores, *, corrupt=0, erased=0):
    """Return twice the sharp worst-case noise radius for exact calibration.

    Up to corrupt whole response rows can be wrong in arbitrary ways, and
    up to erased rows can be lost at known indices. A zero result gives no
    guarantee, even at zero noise. A positive result uses a strict inequality.
    """
    data = _scores(scores)
    rank = 2 * _count(corrupt, "corrupt") + _count(erased, "erased") + 1
    if rank > len(data):
        return 0.0
    return float(np.partition(data, -rank, axis=0)[-rank].min())


def _packing(scores, threshold, rank):
    """Find rank rows covering all axes or rank+1 with disjoint misses."""
    misses = {}
    full = []
    for i, row in enumerate(scores):
        missing = sum(1 << int(j) for j in np.flatnonzero(row < threshold))
        if not missing:
            full.append(i)
            if len(full) == rank:
                return tuple(full)
        else:
            # A nonempty missed set can appear at most once in a packing.
            misses.setdefault(missing, i)
    if len(scores) == rank:
        return None
    masks = sorted(misses, key=int.bit_count)
    # A smaller miss set can always replace a superset. Keep the first
    # representative of each inclusion-minimal nonempty set only.
    minimal = []
    for mask in masks:
        if all(mask & old != old for old in minimal):
            minimal.append(mask)

    @lru_cache(maxsize=None)
    def pack(start, occupied, need):
        if need == 0:
            return ()
        if need > min(len(minimal) - start, scores.shape[1] - occupied.bit_count()):
            return None
        for i in range(start, len(minimal) - need + 1):
            if minimal[i] & occupied:
                continue
            other = pack(i + 1, occupied | minimal[i], need - 1)
            if other is not None:
                return (misses[minimal[i]],) + other
        return None

    choice = pack(0, 0, rank + 1 - len(full))
    return None if choice is None else tuple(full) + choice


def design_one_extra(scores, *, corrupt=0, erased=0):
    """Optimize the margin with at most one probe beyond the minimum count.

    Rows are distinct. For r=2*corrupt+erased+1, a positive threshold
    requires r or r+1 rows. The returned design is optimal for this budget
    in the supplied library. The packing search is exponential in the
    worst case. Use it on modest probe libraries and numbers of joints.
    """
    values = _scores(scores)
    upper = margin(values, corrupt=corrupt, erased=erased)
    if upper == 0:
        return Plan((0,), 0.0)
    rank = 2 * int(corrupt) + int(erased) + 1
    selected = _packing(values, upper, rank)
    if selected is not None:
        return Plan(tuple(sorted(selected)), upper)
    levels = np.unique(values[(values > 0) & (values < upper)])
    low, high = 0, len(levels)
    best = Plan((0,), 0.0)
    while low < high:
        mid = (low + high) // 2
        choice = _packing(values, levels[mid], rank)
        if choice is None:
            high = mid
        else:
            best = Plan(tuple(sorted(choice)), float(levels[mid]))
            low = mid + 1
    return best


@dataclass(frozen=True)
class Decision:
    """A partial or complete decision in a conservative interval model.

    'identified' means every member is forced by the readings. 'unresolved'
    avoids guessing about a joint. 'inconsistent' rules out the assumptions.
    A vote does not attribute cause beyond this output model.
    """

    status: str
    limited: tuple = ()
    unlimited: tuple = ()
    unknown: tuple = ()
    conflicts: tuple = ()
    guaranteed: bool = False


def identify(position, reference, observed, max_step, scale, *, error, corrupt=0, calibration=0.0):
    """Decode from the retained rows in linear time in the number of readings.

    Pass the same retained rows of all three matrices after removing known
    erasures. error and calibration are maximum absolute errors divided by
    each joint's scale. Up to corrupt retained observations can be arbitrary.
    Starts, labels, scales and steps are known. Calibration must obey its
    bound on all retained rows. A conflict is a row that cannot agree with
    the forced decisions, even allowing ordinary bounded error.
    """
    q = _matrix(position, "position")
    y = _matrix(reference, "reference")
    obs = _matrix(observed, "observed")
    if q.shape != y.shape or q.shape != obs.shape:
        raise ValueError("position, reference and observed must have matching shapes")
    for v in (error, calibration):
        if not np.isscalar(v) or not np.isfinite(v) or v < 0:
            raise ValueError("uncertainty bounds must be finite and nonnegative")
    bad = _count(corrupt, "corrupt")
    scale = _positive(scale, q.shape[1], "scale")
    cap = _positive(max_step, q.shape[1], "max_step")
    d = visibility(q, y, cap, scale)
    # The two possible observation intervals are separated whenever the
    # observed reference is this far outside the permitted movement.
    guaranteed = bool(np.all(np.sum(d > 2 * error + calibration, axis=0) > 2 * bad))
    off_tol = (error + calibration) * scale
    on_tol = error * scale
    off_impossible = (obs < y - off_tol) | (obs > y + off_tol)
    on_impossible = (obs < q - cap - on_tol) | (obs > q + cap + on_tol)
    yes = off_impossible.sum(axis=0) > bad
    no = on_impossible.sum(axis=0) > bad
    if np.any(yes & no):
        return Decision("inconsistent")
    contradictions = (off_impossible & on_impossible) | (yes & on_impossible) | (no & off_impossible)
    rows = tuple(np.flatnonzero(contradictions.any(axis=1)).tolist())
    if len(rows) > bad:
        return Decision("inconsistent", conflicts=rows)
    ambiguous = tuple(np.flatnonzero(~(yes | no)).tolist())
    return Decision(
        "unresolved" if ambiguous else "identified",
        tuple(np.flatnonzero(yes).tolist()),
        tuple(np.flatnonzero(no).tolist()),
        ambiguous,
        rows,
        guaranteed,
    )
