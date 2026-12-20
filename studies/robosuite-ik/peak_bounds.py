"""Tight speed bounds for an exact discrete log of one scalar joint.

The integration convention is q[i] = q[i-1] + dt * v[i]. The only
additional constraint, if supplied, is the largest allowed absolute
change in signed velocity between successive integration ticks. This is
a kinematic interpolation result, not a model of actuator dynamics.
"""

import math
from dataclasses import dataclass
from numbers import Integral

import numpy as np


@dataclass(frozen=True)
class PeakInterval:
    """Bounds on the absolute velocity peak, and signed velocity witnesses.

    Each finite witness includes both known endpoints. If the maximum is
    unbounded, upper is infinity and fastest is None. A witness need not
    represent a dynamically feasible actuator trajectory.
    """

    lower: float
    upper: float
    slowest: tuple
    fastest: tuple | None


def _number(x, field):
    if isinstance(x, (str, bytes, bool, np.bool_)) or not np.isscalar(x) or not np.isrealobj(x):
        raise ValueError(f"{field} must be a finite number")
    value = float(x)
    if not math.isfinite(value):
        raise ValueError(f"{field} must be finite")
    return value


def _blend(low, high, total):
    """Convexly interpolate two admissible envelopes to get the requested sum."""
    a = float(np.sum(low))
    span = float(np.sum(high - low))
    weight = np.clip((total - a) / span, 0.0, 1.0) if span > 0 else 0.0
    return low + weight * (high - low)


def _fill(offsets, budget):
    """Largest p for which sum(max(p - offset_j, 0)) <= budget."""
    sorted_values = np.sort(offsets, axis=-1)
    ranks = np.arange(1, sorted_values.shape[-1] + 1)
    return np.min((budget + np.cumsum(sorted_values, axis=-1)) / ranks, axis=-1)


def _upper_witness(low, high, total, ramp):
    """Return an attainable largest signed interior value and a full witness."""
    # Holding a single tick at height p forces every other tick to lie
    # above a cone p-ramp. Its extra area must fit the remaining budget.
    extra = max(0.0, total - np.sum(low))
    possible = np.minimum(high, _fill(low[None, :] + ramp, extra))
    i = int(np.argmax(possible))
    peak = float(possible[i])
    lower = np.maximum(low, peak - ramp[i])
    upper = np.minimum(high, peak + ramp[i])
    return peak, _blend(lower, upper, total)


def peak_interval(start_rate, end_rate, displacement, *, dt, steps, max_change=None):
    """Return the exact attainable peak interval under the discrete assumptions.

    start_rate and end_rate are signed velocities. displacement is the
    signed change in joint position over steps * dt. max_change is an
    optional bound on |v[i] - v[i-1]|, in velocity units per tick.
    A bound on acceleration A corresponds to max_change = A * dt for
    the discrete differences. No finite upper bound follows from the
    observations alone when there are at least two interior velocities.

    The constrained branch is designed for short controller intervals.
    It uses O(steps**2) memory and O(steps**2 * log(steps)) time.
    Infeasible exact logs raise ValueError up to roundoff. This routine
    has no sensor-error allowance and does not certify physical safety.
    """
    start = _number(start_rate, "start_rate")
    end = _number(end_rate, "end_rate")
    delta = _number(displacement, "displacement")
    dt = _number(dt, "dt")
    if not isinstance(steps, Integral) or isinstance(steps, bool) or steps < 1 or dt <= 0:
        raise ValueError("dt must be positive and steps a positive integer")
    steps = int(steps)
    jump = _number(max_change, "max_change") if max_change is not None else None
    if jump is not None and jump < 0:
        raise ValueError("max_change must be nonnegative")
    total = delta / dt - end
    if not math.isfinite(total):
        raise ValueError("position increment out of numerical range")
    boundary = max(abs(start), abs(end))
    tolerance = 128 * np.finfo(float).eps * max(1.0, abs(total), boundary * steps)
    if steps == 1 and abs(total) > tolerance:
        raise ValueError("displacement inconsistent with the final rate")
    interior = steps - 1
    mean = total / interior if interior else 0.0
    constant = (start,) + (mean,) * interior + (end,)
    least = max(boundary, abs(mean))
    if jump is None:
        if interior < 2:
            return PeakInterval(least, least, constant, constant)
        return PeakInterval(least, math.inf, constant, None)
    if abs(start - end) > steps * jump + tolerance:
        raise ValueError("endpoint rates too far apart")
    if interior == 0:
        return PeakInterval(boundary, boundary, constant, constant)

    with np.errstate(over="raise", invalid="raise", divide="raise"):
        t = np.arange(1, steps, dtype=float)
        lo = np.maximum(start - jump * t, end - jump * (steps - t))
        hi = np.minimum(start + jump * t, end + jump * (steps - t))
        minimum, maximum = float(np.sum(lo)), float(np.sum(hi))
        if total < minimum - tolerance or total > maximum + tolerance:
            raise ValueError("no admissible history realizes this displacement")
        total = float(np.clip(total, minimum, maximum))
        # Cutting the upper and lower envelopes at +/-p removes at most
        # their respective available area. Solve both conditions exactly.
        least = max(
            least,
            -float(_fill(-hi, max(0.0, maximum - total))),
            -float(_fill(lo, max(0.0, total - minimum))),
        )
        slow = _blend(np.maximum(lo, -least), np.minimum(hi, least), total)
        ramp = jump * np.abs(t[:, None] - t[None, :])
        positive, plus = _upper_witness(lo, hi, total, ramp)
        negative, minus = _upper_witness(-hi, -lo, -total, ramp)
        fast = plus if positive >= negative else -minus
        greatest = max(least, positive, negative)
    return PeakInterval(
        least,
        greatest,
        (start, *map(float, slow), end),
        (start, *map(float, fast), end),
    )
