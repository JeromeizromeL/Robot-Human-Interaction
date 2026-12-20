"""One hour of synthetic 20 Hz telemetry with a known exact decision boundary.

The heights rise by 4 mm per sample for 40 gaps and then fall symmetrically.
The rate reading at each endpoint is signed 72 mm/s in the direction of that
leg. A 0.5 mm/s rate allowance permits at most 72.5 mm/s without a missed
peak. Forty such gaps permit 145 mm. The excess 160-145=15 mm has to be
split between both endpoints. A triangular wave at 72.5 mm/s, shifted up by
7.5 mm at each valley and down by 7.5 mm at each crest, fits every box.
"""
from fractions import Fraction as F
from time import process_time

from rounded_peak import resolution_test


def logs(cycles):
    q, v = [100], [0]
    for _ in range(cycles):
        for sign in (1, -1):
            for _ in range(40):
                q.append(q[-1] + 4 * sign)
                v.append(72 * sign)
    return q, v


def main():
    q, v = logs(900)
    start = process_time()
    result = resolution_test(q, v, dt="0.002", steps=25, rate_error="0.5")
    elapsed = process_time() - start
    if result.radius != F(15, 2) or result.independent != F(3, 16):
        raise ArithmeticError("critical radius disagrees with the analytic value")
    if max(map(abs, result.hidden)) != F("72.5"):
        raise ArithmeticError("witness velocity disagrees with the analytic value")
    for i, center in enumerate(q):
        expected = 100 + F(15, 2) + F(29, 32) * (center - 100)
        if result.positions[i] != expected:
            raise ArithmeticError(f"unexpected position at sample {i}")
    print("Synthetic clock duration in seconds", (len(q) - 1) // 20)
    print(len(q), "positions and rates verified. Critical radius 7.5 mm.")
    print(f"Local process CPU for the checker alone {elapsed:.3f} s.")


if __name__ == "__main__":
    main()
