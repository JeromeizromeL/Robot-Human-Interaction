"""Certify a known-size shared position limit from recorded commands alone.

No uncapped reference, target, rate trace or simulator is an input. The
observations are next-position commands in a named, common axis order.
These functions do not communicate with physical devices. See NO_REFERENCE.md
for the observation model, proof and the limits of identifiability.
"""

from dataclasses import dataclass
from itertools import combinations
from math import comb

import numpy as np

from group_probe import _count
from limit_probe import _matrix, _positive


@dataclass(frozen=True, order=True)
class Witness:
    """A feasible group at the stated normalized tolerance.

    Removing the listed rows suffices. The data need not prove those rows
    are actually corrupted. Indices refer to retained observations, after
    dropping known erasures.
    """

    threshold: float
    group: tuple[int, ...]
    removed: tuple[int, ...]


@dataclass(frozen=True)
class Certificate:
    """Cheapest explanation and cheapest distinct alternative."""

    first: Witness
    second: Witness | None

    def status(self, error):
        """Distinguish impossibility, unique membership and ambiguity.

        Tolerances are per-axis fractions of the supplied scales. Compare
        in full precision. Equality at the upper endpoint admits a rival.
        """
        if isinstance(error, (bool, np.bool_)) or not isinstance(
            error, (float, int, np.floating, np.integer)
        ):
            raise ValueError("error must be a finite nonnegative number")
        if not np.isfinite(error) or error < 0:
            raise ValueError("error must be a finite nonnegative number")
        if error < self.first.threshold:
            return "inconsistent"
        if self.second is not None and error >= self.second.threshold:
            return "ambiguous"
        return "unique"

    def members(self, error):
        """Return the group only when the evidence uniquely determines it."""
        return self.first.group if self.status(error) == "unique" else None


def _retain(best, witness):
    # A second set of omitted rows for the same group is not a rival.
    previous = best.get(witness.group)
    if previous is None or witness < previous:
        best[witness.group] = witness
        if len(best) > 2:
            del best[max(best.values()).group]


def _by_rows(cost, common, k, bad):
    m, n = cost.shape
    best = {}
    for dropped in combinations(range(m), bad):
        keep = np.ones(m, dtype=bool)
        if dropped:
            keep[list(dropped)] = False
        weights = np.max(cost[keep], axis=0, initial=0.0)
        floor = float(np.max(common[keep], initial=0.0))
        order = np.argsort(weights, kind="stable").tolist()
        winner = tuple(sorted(order[:k]))
        threshold = max(floor, float(weights[order[k - 1]])) if k else floor
        _retain(best, Witness(threshold, winner, dropped))
        if 0 < k < n:
            rival = tuple(sorted(order[: k - 1] + [order[k]]))
            threshold = max(floor, float(weights[order[k]]))
            _retain(best, Witness(threshold, rival, dropped))
    return best


def _by_groups(cost, common, k, bad):
    """Enumerate candidate groups directly when the row count is large."""
    best = {}
    for group in combinations(range(cost.shape[1]), k):
        residual = np.maximum(common, np.max(cost[:, group], axis=1, initial=0.0))
        order = np.argsort(-residual, kind="stable").tolist()
        dropped = tuple(sorted(order[:bad]))
        threshold = float(residual[order[bad]]) if bad < len(order) else 0.0
        _retain(best, Witness(threshold, group, dropped))
    return best


def certify(position, observed, max_step, scale, *, size, corrupt=0, bounds=None, method="auto"):
    """Return an exact ambiguity interval for the stated observation model.

    position and observed have shape (responses, axes). Remove known
    erasures before calling. Each group member's clean displacement is
    bounded by max_step. A nonmember has no such restriction. If given,
    bounds is an (axes, 2) array of feasible position intervals applicable
    to every clean reading, with every start in range. A single shared
    group has exactly size axes, and up to corrupt whole rows can be bad.

    A caller must supply an independently justified measurement tolerance
    to Certificate.members. The estimator cannot infer the true noise
    level from the observed data. Never guess when members returns None.

    For m responses, n axes, k members and b arbitrary outliers, the two
    strategies enumerate C(m,b) row exclusions or C(n,k) groups. The
    default chooses the smaller count. Both can be large for large inputs.
    Floating-point boundary comparisons use the computed thresholds.
    """
    q = _matrix(position, "position")
    y = _matrix(observed, "observed")
    if q.shape != y.shape:
        raise ValueError("position and observed must have matching shapes")
    m, n = q.shape
    k = _count(size, "size")
    if k > n:
        raise ValueError("size exceeds the number of axes")
    bad = min(m, _count(corrupt, "corrupt"))
    step = _positive(max_step, n, "max_step")
    length = _positive(scale, n, "scale")
    if method not in ("auto", "rows", "groups"):
        raise ValueError("method must be auto, rows or groups")

    with np.errstate(over="raise", divide="raise", invalid="raise"):
        # Distance to [q-step, q+step], reported in fractions of travel.
        cost = np.maximum(0.0, np.abs(y - q) - step) / length
        common = np.zeros(m)
        if bounds is not None:
            box = _matrix(bounds, "bounds")
            if box.shape != (n, 2) or np.any(q < box[:, 0]) or np.any(q > box[:, 1]):
                raise ValueError("bounds must contain every starting position")
            distances = np.maximum(0.0, np.maximum(box[:, 0] - y, y - box[:, 1])) / length
            common = np.max(distances, axis=1)

    if method == "auto":
        method = "rows" if comb(m, bad) <= comb(n, k) else "groups"
    search = _by_rows if method == "rows" else _by_groups
    winners = sorted(search(cost, common, k, bad).values())
    return Certificate(winners[0], winners[1] if len(winners) > 1 else None)


def clean_margin(position, clean, max_step, scale, *, size, corrupt=0, erased=0, slack=1e-12):
    """Sharp separation on a *clean* log for the known-size interval model.

    Do not apply this nominal design formula to already damaged readings.
    Use certify for actual imperfect observations. All clean commands
    must be feasible. A size-k limited set must be compatible with the
    clean movements. Only 0 < k < n has competing memberships. The small
    slack is a validation tolerance for roundoff, not measurement error.

    Return twice the worst-case admissible radius, with a strict endpoint.
    A zero result means the group need not be identifiable even at zero
    noise in the presence of the allowed erasures and bad rows.
    """
    q = _matrix(position, "position")
    y = _matrix(clean, "clean")
    if q.shape != y.shape:
        raise ValueError("position and clean must have matching shapes")
    m, n = q.shape
    k = _count(size, "size")
    if not 0 < k < n:
        raise ValueError("the comparison needs at least two possible groups")
    if not np.isscalar(slack) or not np.isfinite(slack) or slack < 0:
        raise ValueError("invalid validation slack")
    step = _positive(max_step, n, "max_step")
    length = _positive(scale, n, "scale")
    with np.errstate(over="raise", divide="raise", invalid="raise"):
        scores = np.maximum(0.0, np.abs(y - q) - step) / length
    if np.sum(np.max(scores, axis=0) <= slack) < k:
        raise ValueError("nominal data incompatible with the assumed group size")
    rank = 2 * _count(corrupt, "corrupt") + _count(erased, "erased") + 1
    if rank > m:
        return 0.0
    axis_peaks = np.partition(scores, -rank, axis=0)[-rank]
    return float(np.partition(axis_peaks, k)[k])
