"""Record requested positions with all configured limits left on.

Both command libraries run on the robot's actual whole-body IK policy.
The state is reset before each library and never integrated. This experiment
requires no cap-off solver or access to the internal command velocity.
"""

import argparse
import csv
import hashlib
from pathlib import Path

import mujoco
import numpy as np
import robosuite

from verify import HASH

from .reference import values, write_joints
from .tiago import make_env, targets


def collect(env, out):
    policy = env.robots[0].composite_controller.joint_action_policy
    model, state = policy.full_model, policy.full_model_data
    names = policy.joint_names
    if policy.max_dq_torso <= 0 or policy.max_dq <= 0:
        raise ValueError("both caps must be enabled")
    n = len(names)
    initial = values(state, names)
    with out.open("x", encoding="utf-8", newline="") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(
            ["posture", "kind", "case"] + [f"q{j}" for j in range(n)] + [f"y{j}" for j in range(n)]
        )
        for posture in ("reset", "turned"):
            q = initial.copy()
            if posture == "turned":
                q[names.index("robot0_head_1_joint")] = 0.50
                q[names.index("robot0_head_2_joint")] = -0.45
            write_joints(state, names, q)
            mujoco.mj_forward(model, state)
            for kind, case, target in targets(model, state, names, policy.site_names):
                y = policy.solve(target.ravel().copy())
                np.testing.assert_array_equal(q, values(state, names))
                writer.writerow([posture, kind, case, *q, *y])


def main(side, out):
    src = Path(robosuite.__file__).resolve().parent / "utils" / "ik_utils.py"
    if hashlib.sha256(src.read_bytes()).hexdigest() != HASH[side]:
        raise ValueError("expected the specified solver source")
    out.parent.mkdir(parents=True, exist_ok=True)
    env = make_env()
    try:
        collect(env, out)
    finally:
        env.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--side", choices=("before", "after"), required=True)
    parser.add_argument("--out", type=Path, required=True)
    options = parser.parse_args()
    main(options.side, options.out)
