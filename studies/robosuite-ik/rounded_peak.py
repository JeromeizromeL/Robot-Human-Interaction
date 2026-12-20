"""Detect a missed velocity peak from a rounded scalar position/rate log.

All arithmetic, including the threshold comparison, is rational. A sensor
value denotes the center of a closed interval. Each reported velocity is
the one used in the last step leading up to its position. See ROUNDING.md.
"""
from dataclasses import dataclass
from fractions import Fraction
from math import lcm
from numbers import Integral


def _number(x):
    if isinstance(x, bool):
        raise ValueError("expected a rational measurement")
    try:
        return x if isinstance(x, Fraction) else Fraction(str(x))
    except (ZeroDivisionError, ValueError, OverflowError) as err:
        raise ValueError("expected a finite rational measurement") from err


@dataclass(frozen=True)
class Alternative:
    """One possible sampled rate and the tightest window when using its magnitude."""

    index: int
    rate: Fraction
    radius: Fraction
    interval: tuple[int, int]
    direction: int  # +1 for excess displacement, -1 for a deficit, 0 at zero radius


@dataclass(frozen=True)
class ResolutionTest:
    """Exact position-error thresholds and a history at the decision boundary.

    positions, rates and hidden are in the original units. Between sampled
    positions i and i+1 repeat hidden[i] for steps-1 ticks, then use rates[i+1].
    """

    independent: Fraction
    shared: Fraction
    best: Alternative
    alternatives: tuple[Alternative, ...]
    positions: tuple[Fraction, ...]
    rates: tuple[Fraction, ...]
    hidden: tuple[Fraction, ...]

    @property
    def radius(self):
        return self.best.radius

    def missed(self, position_error):
        """True exactly when every compatible history has a strictly higher hidden speed."""
        error = _number(position_error)
        if error < 0:
            raise ValueError("position_error must be nonnegative")
        return error < self.radius


def _limits(rates, error, count, index, chosen):
    """Endpoints of the interval for each increment, in integer distance units."""
    budget = count * abs(chosen)
    return [
        (chosen - budget, chosen + budget) if i == index else (r - error - budget, r + error + budget)
        for i, r in enumerate(rates[1:], 1)
    ]


def _scan(changes, limits):
    """Largest violation of a window constraint, and of any one gap."""
    best = one = up = down = 0
    iup = idown = 0
    window = (0, 0)
    direction = 0
    for end, (dq, (low, high)) in enumerate(zip(changes, limits), 1):
        x, y = dq - high, low - dq
        one = max(one, x, y)
        up, down = up + x, down + y
        if up > best:
            best, window, direction = up, (iup, end), 1
        if down > best:
            best, window, direction = down, (idown, end), -1
        if up < 0:
            up, iup = 0, end
        if down < 0:
            down, idown = 0, end
    return best, one, window, direction


def _witness(q, rates, error, count, index, chosen, twice):
    """Propagate reachable position intervals and trace one history backwards.

    Use doubled integer coordinates because the radius can be half a unit.
    Only the final hidden means may also need division by count.
    """
    limits = _limits(rates, error, count, index, chosen)
    feasible = [(2 * q[0] - twice, 2 * q[0] + twice)]
    for center, (low, high) in zip(q[1:], limits):
        a, b = feasible[-1]
        a, b = max(2 * center - twice, a + 2 * low), min(2 * center + twice, b + 2 * high)
        if a > b:
            raise ArithmeticError("window bound failed to produce a reachable position")
        feasible.append((a, b))

    pos = [feasible[-1][0]]
    for (a, b), (low, high) in zip(reversed(feasible[:-1]), reversed(limits)):
        x = max(a, pos[-1] - 2 * high)
        if x > min(b, pos[-1] - 2 * low):
            raise ArithmeticError("no predecessor")
        pos.append(x)
    pos.reverse()
    sampled = [2 * chosen if index == 0 else 2 * rates[0]]
    interior = []
    for i, (x, y) in enumerate(zip(pos, pos[1:]), 1):
        # Split this displacement into the last tick and all unobserved ticks.
        last = 2 * chosen if i == index else min(max(y - x, 2 * (rates[i] - error)), 2 * (rates[i] + error))
        sampled.append(last)
        interior.append(y - x - last)
        if abs(interior[-1]) > 2 * count * abs(chosen):
            raise ArithmeticError("invalid velocity witness")
    return pos, sampled, interior


class _Envelope:
    """Pointwise maximum of lines added in strictly increasing slope order."""

    def __init__(self):
        self.lines = []

    def add(self, slope, intercept):
        # Remove a line if the next intersection falls before the last one.
        while len(self.lines) >= 2:
            a, u = self.lines[-2]
            b, v = self.lines[-1]
            if (u - v) * (slope - b) < (v - intercept) * (b - a):
                break
            self.lines.pop()
        self.lines.append((slope, intercept))

    def value(self, x):
        low, high = 0, len(self.lines) - 1
        while low < high:
            mid = (low + high) // 2
            a, u = self.lines[mid]
            b, v = self.lines[mid + 1]
            if a * x + u <= b * x + v:
                low = mid + 1
            else:
                high = mid
        slope, intercept = self.lines[low]
        return slope * x + intercept


def _containing(items, penalties):
    """Maximum sum of items[j] - penalty[i] over a window containing gap i.

    Gap indices start at 1. Its left endpoint may be any sample before i.
    Its right endpoint must be sample i or later. The penalty is charged
    once per gap in the window. Only requested indices are evaluated.
    """
    sums = [0]
    for item in items:
        sums.append(sums[-1] + item)
    left = _Envelope()
    answer = {}
    for i in range(1, len(sums)):
        left.add(i - 1, -sums[i - 1])
        if i in penalties:
            answer[i] = left.value(penalties[i])
    right = _Envelope()
    for i in range(len(items), 0, -1):
        right.add(-i, sums[i])
        if i in penalties:
            answer[i] += right.value(penalties[i])
    return answer


def _branch(changes, rates, margin, count, index, chosen):
    limit = _limits(rates, margin, count, index, chosen)
    twice, _, window, direction = _scan(changes, limit)
    return twice, index, chosen, window, direction


def _choices(rates, margin):
    # Push one measured rate outwards. If its magnitude dominates the hidden
    # ticks, one such tick can absorb the change while preserving dominance.
    for i, value in enumerate(rates):
        ends = {value + sign * margin for sign in (-1, 1) if sign * value + margin >= 0}
        for chosen in sorted(ends):
            yield i, chosen


def _best_branch(changes, rates, margin, count):
    """O(N log N) exact minimization. ROUNDING.md derives the two searches."""
    choices = list(_choices(rates, margin))
    plus = [delta - rate - margin for delta, rate in zip(changes, rates[1:])]
    minus = [rate - margin - delta for delta, rate in zip(changes, rates[1:])]
    # Fixing an upper endpoint only tightens the negative-travel inequality,
    # and conversely. Only windows containing this particular gap change.
    local = {key: 0 for key in choices}
    if margin:
        for sign, sequence in ((1, minus), (-1, plus)):
            queries = {i: count * abs(c) for i, c in choices if i and c == rates[i] + sign * margin}
            for i, value in _containing(sequence, queries).items():
                local[i, rates[i] + sign * margin] = max(0, value + 2 * margin)

    # Largest candidate speed first, so the unrestricted cost increases
    # while the least local cost so far decreases.
    ordered = sorted(choices, key=lambda k: -abs(k[1]))
    prefix = []
    for key in ordered:
        prefix.append(min(prefix[-1], local[key]) if prefix else local[key])

    cache = {}

    def unrestricted(j):
        p = abs(ordered[j][1])
        if p not in cache:
            penalty = count * p
            best = up = down = 0
            for a, b in zip(plus, minus):
                up = max(0, up + a - penalty)
                down = max(0, down + b - penalty)
                best = max(best, up, down)
            cache[p] = best
        return cache[p]

    def first(predicate):
        left, right = 0, len(ordered)
        while left < right:
            mid = (left + right) // 2
            if predicate(mid):
                right = mid
            else:
                left = mid + 1
        return left

    split = first(lambda j: unrestricted(j) >= prefix[j])
    optimum = min(max(unrestricted(j), prefix[j]) for j in (split - 1, split) if 0 <= j < len(ordered))
    # Recover the same earliest candidate as explicit branch enumeration.
    end = first(lambda j: unrestricted(j) > optimum)
    index, chosen = min(key for key in ordered[:end] if local[key] <= optimum)
    winner = _branch(changes, rates, margin, count, index, chosen)
    if winner[0] != optimum:
        raise ArithmeticError("window and optimized radius differ")
    return winner


def resolution_test(positions, velocities, *, dt, steps, rate_error=0, all_branches=False):
    """Find the least position radius admitting a history with no missed peak.

    A peak is missed if the maximum absolute velocity between samples strictly
    exceeds the maximum absolute velocity at sampled ticks. A tie counts as observed.
    All signed samples, including the first, have independent closed boxes
    with the same position and velocity radii. dt is the physics tick, steps
    the integer number of ticks between samples. At least one hidden tick
    is needed per gap. No increment or actuator model is assumed.

    Supply integers, fractions or decimal representations. Floats are read
    from their displayed decimal strings. The position and rate units must
    agree with dt. Time is O(n log n) and storage O(n) for n samples, excluding
    the bit cost of arithmetic. Set all_branches=True to list the threshold
    for every possible choice of sampled peak, taking O(n**2) time.
    """
    q = list(map(_number, positions))
    v = list(map(_number, velocities))
    dt, error = _number(dt), _number(rate_error)
    if len(q) != len(v) or len(q) < 2:
        raise ValueError("supply equal length logs with at least two samples")
    if isinstance(steps, bool) or not isinstance(steps, Integral) or steps < 2:
        raise ValueError("steps must be an integer of at least two")
    if dt <= 0 or error < 0:
        raise ValueError("dt must be positive and rate_error nonnegative")
    count = int(steps) - 1
    # Convert all rates to displacements per tick on the same exact lattice.
    d = [dt * x for x in v]
    h = dt * error
    scale = lcm(h.denominator, *(x.denominator for x in q + d))
    coords = [int(x * scale) for x in q]
    rates = [int(x * scale) for x in d]
    margin = int(h * scale)
    changes = [b - a for a, b in zip(coords, coords[1:])]
    ceiling = max(map(abs, rates)) + margin
    shared, one, _, _ = _scan(changes, _limits(rates, margin, count, -1, ceiling))
    if all_branches:
        branches = [_branch(changes, rates, margin, count, i, c) for i, c in _choices(rates, margin)]
        best = min(branches)
    else:
        branches = []
        best = _best_branch(changes, rates, margin, count)

    def alternative(branch):
        twice, i, chosen, window, direction = branch
        return Alternative(i, Fraction(chosen, scale) / dt, Fraction(twice, 2 * scale), window, direction)

    twice, i, chosen = best[:3]
    witness = _witness(coords, rates, margin, count, i, chosen, twice)
    return ResolutionTest(
        Fraction(one, 2 * scale),
        Fraction(shared, 2 * scale),
        alternative(best),
        tuple(map(alternative, branches)),
        tuple(Fraction(x, 2 * scale) for x in witness[0]),
        tuple(Fraction(x, 2 * scale) / dt for x in witness[1]),
        tuple(Fraction(x, 2 * scale * count) / dt for x in witness[2]),
    )


def read_log(source, *, dt, steps, rate_error, all_branches=False):
    """Check the sample clock and analyze exactly three named CSV columns."""
    import csv

    rows = csv.DictReader(source)
    if rows.fieldnames != ["tick", "position", "velocity"]:
        raise ValueError("expected the header tick,position,velocity")
    first = None
    q, v = [], []
    for i, row in enumerate(rows):
        if None in row or any(x is None or not x.strip() for x in row.values()):
            raise ValueError(f"expected three fields on CSV line {rows.line_num}")
        tick = int(row["tick"])
        if first is None:
            first = tick
        if tick != first + steps * i:
            raise ValueError(f"irregular tick on CSV line {rows.line_num}")
        q.append(row["position"])
        v.append(row["velocity"])
    return resolution_test(q, v, dt=dt, steps=steps, rate_error=rate_error, all_branches=all_branches)


def main():
    import argparse
    import csv
    import json
    from dataclasses import asdict

    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("log", help="CSV with the header tick,position,velocity")
    cli.add_argument("--dt", required=True, help="duration of one physics tick in seconds")
    cli.add_argument("--steps", required=True, type=int, help="ticks between samples, at least 2")
    cli.add_argument("--position-error", required=True, help="position uncertainty radius")
    cli.add_argument("--rate-error", required=True, help="signed velocity uncertainty radius")
    cli.add_argument("--json", action="store_true", help="include exact fractions and a threshold witness")
    args = cli.parse_args()
    try:
        with open(args.log, encoding="utf-8-sig", newline="") as source:
            test = read_log(source, dt=args.dt, steps=args.steps, rate_error=args.rate_error)
        missed = test.missed(args.position_error)
    except (OSError, ValueError, csv.Error) as exc:
        cli.error(str(exc))

    if args.json:
        print(
            json.dumps(
                {
                    "miss_required": missed,
                    "critical_position_radius": str(test.radius),
                    "threshold_witness": asdict(test),
                },
                default=str,
                indent=2,
            )
        )
    else:
        print("A missed peak is required." if missed else "A history with no missed peak is possible.")
        print("Critical position radius", test.radius, "in input position units")
        print("Exact boundary included in the possible histories with no missed peak.")
        print("Most favorable sampled rate", test.best.rate, "at sample", test.best.index)
        if test.radius:
            print("Limiting window, zero-based sample indices", *test.best.interval)


if __name__ == "__main__":
    main()
