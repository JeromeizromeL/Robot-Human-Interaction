"""Box-constrained, damped least squares for one local IK step.

This small NumPy implementation is independent of MuJoCo and robosuite. Its
inputs must already be in a common joint order. It is an educational reference
for simulation, with no real-time or physical-safety guarantees.
"""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Solution:
    """A feasible command and numerical checks in the input units.

    In exact arithmetic, gap bounds the remaining objective error from above.
    kkt_error is the largest absolute violation of first-order stationarity
    (including the gradient sign at each active bound).
    """

    velocity: np.ndarray
    objective: float
    gap: float
    kkt_error: float
    iterations: int


def _vector(value, name, size):
    vector = np.asarray(value, dtype=float)
    if vector.shape != (size,) or not np.isfinite(vector).all():
        raise ValueError(f"{name} must be a finite vector of length {size}")
    return vector


def step_bounds(position, minimum, maximum, speed, dt):
    """Intersect scalar joint limits with symmetric per-joint rate limits.

    Requires a feasible initial position. All limits must be finite. Use a
    consistent time base, e.g. metres, metres per second, and seconds.
    """
    q = np.asarray(position, dtype=float)
    if q.ndim != 1 or not q.size or not np.isfinite(q).all():
        raise ValueError("position must be a nonempty finite vector")
    lo = _vector(minimum, "minimum", q.size)
    hi = _vector(maximum, "maximum", q.size)
    cap = _vector(speed, "speed", q.size)
    if np.any((q < lo) | (q > hi)):
        raise ValueError("initial position violates a joint limit")
    if np.any(cap < 0) or not np.isfinite(dt) or dt <= 0:
        raise ValueError("expected nonnegative speeds and a positive finite dt")
    return np.maximum(-cap, (lo - q) / dt), np.minimum(cap, (hi - q) / dt)


def solve(jacobian, twist, lower, upper, *, damping, center=None, tolerance=1e-10, max_iterations=None):
    """Minimize (||J x - twist||² + damping² ||x - center||²) / 2 over a box.

    The caller may preweight task rows, e.g. to scale angular errors. Pass a
    projected null-space velocity as center to match the unconstrained
    null-space term of robosuite. The default is zero. Strictly positive
    damping gives a unique solution even when J is rank deficient.

    Uses a primal active set and rectangular least squares. All bounds are
    finite, fixed variables are supported, and no input array is modified.
    Raises RuntimeError on a failed numerical check or iteration budget.
    """
    j = np.asarray(jacobian, dtype=float)
    if j.ndim != 2 or min(j.shape) == 0 or not np.isfinite(j).all():
        raise ValueError("jacobian must be a nonempty finite matrix")
    m, n = j.shape
    b = _vector(twist, "twist", m)
    lo = _vector(lower, "lower", n)
    hi = _vector(upper, "upper", n)
    c = np.zeros(n) if center is None else _vector(center, "center", n)
    if np.any(lo > hi):
        raise ValueError("inconsistent bounds")
    if not np.isfinite(damping) or damping <= 0 or not np.isfinite(tolerance) or tolerance <= 0:
        raise ValueError("damping and tolerance must be finite and positive")
    if max_iterations is None:
        max_iterations = 20 * n + 20
    if not isinstance(max_iterations, (int, np.integer)) or max_iterations <= 0:
        raise ValueError("max_iterations must be a positive integer")

    a = np.vstack((j, damping * np.eye(n)))
    rhs = np.concatenate((b, damping * c))
    x = np.clip(np.linalg.lstsq(a, rhs, rcond=None)[0], lo, hi)
    # -1 lower, +1 upper, 0 free, 2 fixed for the entire solve.
    state = np.zeros(n, dtype=np.int8)
    state[x == lo] = -1
    state[x == hi] = 1
    state[lo == hi] = 2

    for iteration in range(1, max_iterations + 1):
        free = state == 0
        if np.any(free):
            target = x.copy()
            reduced_rhs = rhs - a[:, ~free] @ x[~free]
            target[free] = np.linalg.lstsq(a[:, free], reduced_rhs, rcond=None)[0]
            # Stop at the first bound along the line to the face minimizer.
            below, above = target < lo, target > hi
            if np.any(below | above):
                direction = target - x
                fraction = np.full(n, np.inf)
                fraction[below] = (lo[below] - x[below]) / direction[below]
                fraction[above] = (hi[above] - x[above]) / direction[above]
                k = np.argmin(fraction)
                x = np.clip(x + fraction[k] * direction, lo, hi)
                state[k] = -1 if below[k] else 1
                x[k] = lo[k] if below[k] else hi[k]
                continue
            x = target

        residual = a @ x - rhs
        gradient = a.T @ residual
        # The gradient must be nonnegative at a lower bound and
        # nonpositive at an upper bound. A fixed coordinate has no test.
        violation = np.where(state == -1, -gradient, np.where(state == 1, gradient, 0.0))
        k = np.argmax(violation)
        if violation[k] > tolerance:
            state[k] = 0
            continue

        error = np.max(np.where(free, np.abs(gradient), np.maximum(0.0, violation)))
        if not np.isfinite(error) or error > tolerance:
            raise RuntimeError(f"stationarity check failed ({error:g})")
        # Maximize g.T @ (x - z) over feasible z, independently by column.
        gap = np.maximum(gradient * (x - lo), gradient * (x - hi)).sum()
        value = 0.5 * (residual @ residual)
        if not np.isfinite(gap) or not np.isfinite(value):
            raise RuntimeError("nonfinite objective or gap")
        return Solution(x, float(value), float(gap), float(error), iteration)
    raise RuntimeError("active-set iteration budget exhausted")


def guarded_step(baseline, proposal, evaluate, *, trials=6):
    """Accept the longest tested segment step improving all tracked errors.

    Both endpoints must already satisfy the same convex joint constraints.
    evaluate(q) must return a deterministic finite vector of nonnegative
    errors, one per criterion. Every accepted trial weakly improves every
    criterion and strictly improves at least one by more than 1e-10 in its
    input units. Fall back to the baseline when no such step was found.

    The check concerns only the predicted endpoint and its supplied metrics.
    It does not test a trajectory for collisions, forces or tracking stability.
    """
    start = np.asarray(baseline, dtype=float)
    if start.ndim != 1 or not start.size or not np.isfinite(start).all():
        raise ValueError("baseline must be a nonempty finite vector")
    end = _vector(proposal, "proposal", start.size)
    if not isinstance(trials, int) or trials < 1:
        raise ValueError("trials must be a positive integer")

    def errors(x):
        value = np.array(evaluate(x.copy()), dtype=float, copy=True)
        if value.ndim != 1 or not value.size or not np.isfinite(value).all() or np.any(value < 0):
            raise ValueError("evaluate must produce a nonempty finite nonnegative error vector")
        return value

    limits = errors(start)
    for k in range(trials):
        fraction = 0.5**k
        point = (1 - fraction) * start + fraction * end
        current = errors(point)
        if current.shape != limits.shape:
            raise ValueError("inconsistent error vector shape")
        if np.all(current <= limits) and np.any(current < limits - 1e-10):
            return point, current, fraction
    return start.copy(), limits, 0.0
