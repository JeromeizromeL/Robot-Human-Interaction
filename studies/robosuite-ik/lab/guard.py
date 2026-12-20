"""Evaluate the endpoint guard on reset targets and additional start states.

Only the patched simulation is used. The 16 additional states and their 16
goals each are generated independently of the main reset sweep. This is a
kinematic experiment, without collision screening or execution on hardware.
"""
import argparse
from pathlib import Path

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from bounded_ik import guarded_step, solve, step_bounds

from .capture import save_csv
from .reference import action, finite_jacobian, null_center, values, write_joints
from .tiago import TORSO, make_env, targets

SEED = 813711
METRICS = ("right_m", "left_m", "right_rad", "left_rad")


def other_states(m, d, names, sites):
    """Sample 16 changes of starting state, each with 16 distinct targets."""
    rng = np.random.default_rng(SEED)
    start = values(d, names)
    low, high = np.stack([m.joint(n).range for n in names]).T
    ti = names.index(TORSO)
    arms = np.array(["_arm_" in n for n in names])
    scratch = mujoco.MjData(m)
    scratch.qpos[:] = d.qpos
    for i in range(16):
        q = start.copy()
        q[ti] = rng.uniform(0.025, 0.325)
        q[arms] += rng.uniform(-0.20, 0.20, size=arms.sum())
        q = np.clip(q, low, high)
        group = []
        for j in range(16):
            target = q.copy()
            target[ti] = rng.uniform(low[ti], high[ti])
            target[arms] = rng.uniform(
                np.maximum(low[arms], q[arms] - 0.35), np.minimum(high[arms], q[arms] + 0.35)
            )
            write_joints(scratch, names, target)
            mujoco.mj_kinematics(m, scratch)
            group.append(("additional", j, action(scratch, sites)))
        yield str(i), q, group


def evaluate_group(policy, label, q, goals):
    model, data = policy.full_model, policy.full_model_data
    names, sites = policy.joint_names, policy.site_names
    assert len(sites) == 2 and "right" in sites[0] and "left" in sites[1]
    if not hasattr(policy, "torso_indices"):
        raise ValueError("requires the patched IKSolver")
    write_joints(data, names, q)
    mujoco.mj_forward(model, data)
    limits = np.stack([model.joint(n).range for n in names])
    dt = policy.integration_dt
    caps = [policy.max_dq_torso if "torso" in name else policy.max_dq for name in names]
    lo, hi = step_bounds(q, *limits.T, caps, dt)
    jac = finite_jacobian(model, data, names, sites)
    center = null_center(jac, policy.Kn * (policy.q0 - q))
    scratch = mujoco.MjData(model)
    scratch.qpos[:] = data.qpos
    for kind, case, goal in goals:
        patched = policy.solve(goal.ravel().copy())
        b = policy.twist
        result = solve(jac, b, lo, hi, damping=policy.damping, center=center)
        full = q + dt * result.velocity

        def errors(proposed):
            write_joints(scratch, names, proposed)
            mujoco.mj_kinematics(model, scratch)
            actual = action(scratch, sites)
            rot_error = Rotation.from_rotvec(goal[:, 3:]) * Rotation.from_rotvec(actual[:, 3:]).inv()
            return np.r_[np.linalg.norm(goal[:, :3] - actual[:, :3], axis=1), rot_error.magnitude()]

        guarded, checked, fraction = guarded_step(patched, full, errors)
        row = dict(state=label, kind=kind, case=case, fraction=fraction)
        for tag, command in [("patched", patched), ("full", full), ("guarded", guarded)]:
            v = (command - q) / dt
            if np.any(v > hi + 1e-9) or np.any(v < lo - 1e-9):
                raise ArithmeticError("joint bound violation")
            e = errors(command)
            row.update({f"{tag}_{field}": val for field, val in zip(METRICS, e)})
            row[f"{tag}_cost"] = 0.5 * (
                np.sum((jac @ v - b) ** 2) + policy.damping**2 * np.sum((v - center) ** 2)
            )
        np.testing.assert_allclose(checked, errors(guarded), atol=1e-10)
        if row["guarded_cost"] > row["patched_cost"] + 1e-9:
            raise ArithmeticError("objective increased along feasible segment")
        yield row


def experiment():
    env = make_env()
    try:
        ik = env.robots[0].composite_controller.joint_action_policy
        m, d, names, sites = ik.full_model, ik.full_model_data, ik.joint_names, ik.site_names
        nominal = values(d, names)
        goals = list(targets(m, d, names, sites))
        yield from evaluate_group(ik, "reset", nominal, goals)
        for state, q, group in other_states(m, d, names, sites):
            yield from evaluate_group(ik, state, q, group)
    finally:
        env.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    save_csv(args.out, experiment())
