"""A hand-solvable diagnostic. Run with Python 3.10+ and NumPy."""

import numpy as np

from bounded_ik import solve
from limit_probe import design, distances, templates, visibility


def main():
    # Two simulated prismatic joints, torso and reach. Travel is 1 m each.
    labels = ["no extra cap", "torso", "reach"]
    start = [[0.10, 0.20]]
    reference = [[0.16, 0.28]]
    step = [0.02, 0.02]
    scale = [1.0, 1.0]
    pred = templates(start, reference, step)
    observed = [[0.16, 0.22]]
    scores = visibility(start, reference, step, scale)
    plan = design(scores, budget=1)
    error = distances(observed, pred, scale)
    possible = [labels[i] for i in np.flatnonzero(error <= 1e-9)]
    print("Positions with the extra limiter off", reference[0])
    print("Measured output", observed[0])
    print("Compatible limiter location", possible)
    print("Worst pairwise separation as fraction of travel", round(plan.separation, 5))
    # Same position error on orthogonal axes. Include damping, then impose
    # the intended torso bound and leave reach unconstrained up to 4 m/s.
    result = solve(np.eye(2), [0.75, 1.0], [-0.2, -4.0], [0.2, 4.0], damping=0.5)
    print("Correctly bounded velocity in metres/second", result.velocity)
    print("Integrated position over 0.1 seconds", np.asarray(start[0]) + 0.1 * result.velocity)
    assert possible == ["reach"]
    np.testing.assert_allclose(result.velocity, [0.2, 0.8])


if __name__ == "__main__":
    main()
