"""Sample every integration step of the two-second TIAGo rollout.

Positions are copied after each MuJoCo step. Forward kinematics for the two
grip errors runs on scratch data, so capturing does not drive the robot.
"""

import argparse
import csv
import json
from pathlib import Path
from unittest.mock import patch

import mujoco
import numpy as np

from .reference import action, positions
from .tiago import TORSO, make_env, rollout


def record(env, *, target=None):
    """Return the 20 Hz policy samples and 500 Hz integration samples."""
    ik = env.robots[0].composite_controller.joint_action_policy
    model, state = ik.full_model, ik.full_model_data
    if target is None:
        target = action(state, ik.site_names)
        target[:, 2] += 0.2
    goal = target[:, :3]
    scratch = mujoco.MjData(model)
    scratch.mocap_pos[:] = state.mocap_pos
    scratch.mocap_quat[:] = state.mocap_quat
    samples = []
    dt = float(model.opt.timestep)
    np.testing.assert_allclose([dt, env.control_timestep], [0.002, 0.05], atol=1e-12)

    def snapshot():
        scratch.qpos[:] = state.qpos
        mujoco.mj_kinematics(model, scratch)
        error = positions(scratch, ik.site_names) - goal
        samples.append(
            dict(
                tick=len(samples),
                time=state.time,
                torso=state.joint(TORSO).qpos.item(),
                velocity=state.joint(TORSO).qvel.item(),
                error_m=np.sqrt(np.mean(np.sum(error**2, axis=1))),
                **{f"q{i}": v for i, v in enumerate(state.qpos)},
            )
        )

    name = "step2" if env.lite_physics else "step"
    integrate = getattr(env.sim, name)

    def observe(*args, **kwargs):
        result = integrate(*args, **kwargs)
        snapshot()
        return result

    snapshot()
    with patch.object(env.sim, name, observe):
        commands = list(rollout(env, target=target))
    if len(samples) != 1001:
        raise RuntimeError("expected 1000 integration steps and one initial state")
    for row, s in zip(commands, samples[25::25]):
        for key, field in [
            ("end_time", "time"),
            ("torso_after", "torso"),
            ("torso_qvel", "velocity"),
            ("error_m", "error_m"),
        ]:
            np.testing.assert_allclose(row[key], s[field], atol=1e-11, rtol=1e-10)
    return commands, samples


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    inputs = parser.parse_args()
    env = make_env()
    try:
        motion, rows = record(env)
        inputs.out.mkdir(exist_ok=False, parents=True)
        for name, table in [("physics", rows), ("rollout", motion)]:
            with (inputs.out / f"{name}.csv").open("w", newline="", encoding="utf-8") as out:
                writer = csv.DictWriter(out, fieldnames=list(table[0]), lineterminator="\n")
                writer.writeheader()
                writer.writerows(table)
        peak = max(rows, key=lambda r: abs(r["velocity"]))
        print(json.dumps({k: peak[k] for k in ("tick", "time", "torso", "velocity", "error_m")}))
    finally:
        env.close()
