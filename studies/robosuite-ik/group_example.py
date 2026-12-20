"""Find a shared limit in a saved GR1 response with two damaged rows.

Run with NumPy. The simulator and the solver's internal velocities are
unnecessary. Names are restored to the same physical order before export.
"""

from itertools import islice

import numpy as np

from audit_groups import recorded
from group_probe import identify, margin
from limit_probe import visibility
from verify import DATA, read_json


def diagnose(side, index=523):
    folder = DATA / "groups" / side
    info = read_json(folder / "gr1.json")
    names = info["names"]
    group_size = len(info["solver_slots"])
    cases = recorded(folder / "gr1.csv.gz", len(names), group_size)
    placement, output = next(islice(cases, index, None))

    q = np.tile(info["q"], (4, 1))
    reference = np.array([row["reference"] for row in info["probes"]])
    travel = np.ptp(info["bounds"], axis=1)
    step = np.full(len(names), info["dt"] * info["limit"])
    score = visibility(q, reference, step, travel)
    radius = margin(score, corrupt=1, erased=1) / 2

    # Drop the first row. Overwrite the next one with reference positions.
    # Perturb the last two by 90% of the strict radius in opposite directions.
    received = output[1:].copy()
    received[0] = reference[1]
    received[1] += 0.90 * radius * travel
    received[2] -= 0.90 * radius * travel
    decision = identify(q[1:], reference[1:], received, step, travel, error=0.95 * radius, corrupt=1)

    # The placement, group size and expected names were not inputs to identify.
    expected = placement if side == "before" else tuple(info["solver_slots"])
    if not decision.guaranteed or decision.limited != expected or decision.conflicts != (0,):
        raise AssertionError(decision)
    print(f"{side:>6}  {decision.status}  (strict error radius {100 * radius:.4f}% of travel)")
    print("        " + ", ".join(names[j].removeprefix("robot0_") for j in decision.limited))
    print("        Rejected original row 2 after row 1 was lost.")
    return decision


if __name__ == "__main__":
    print("GR1 with a deliberately reordered controller")
    diagnose("before")
    diagnose("after")
