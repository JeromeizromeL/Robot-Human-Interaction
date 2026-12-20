"""Measurements on robosuite's TIAGo whole-body IK configuration."""

from pathlib import Path

import mujoco
import numpy as np
import robosuite as suite
from robosuite.controllers import load_composite_controller_config
from scipy.optimize import lsq_linear
from scipy.spatial.transform import Rotation

from bounded_ik import solve, step_bounds

from .reference import action, finite_jacobian, null_center, oracle, values, write_joints

TORSO = "robot0_torso_lift_joint"
RIGHT = "robot0_arm_right_1_joint"
CONFIG = "controllers/config/robots/default_tiago_whole_body_ik.json"
SEED = 47521


def make_env():
    path = Path(suite.__file__).resolve().parent / CONFIG
    config = load_composite_controller_config(controller=str(path))
    env = suite.make(
        "Lift",
        robots="Tiago",
        controller_configs=config,
        control_freq=20,
        has_renderer=False,
        has_offscreen_renderer=False,
        use_camera_obs=False,
        initialization_noise=None,
        hard_reset=False,
        seed=42,
    )
    env.reset()
    env.sim.forward()
    return env


def targets(model, data, names, sites):
    """Kinematic witnesses, without a collision or dynamic feasibility test."""
    initial = values(data, names)
    limits = np.stack([model.joint(name).range for name in names])
    probe = mujoco.MjData(model)
    probe.qpos[:] = data.qpos
    idx = names.index(TORSO)
    start = action(data, sites)
    rng = np.random.default_rng(SEED)
    for mm in range(-100, 251, 5):
        # Verify a pure slide can actually generate both target poses.
        q = initial.copy()
        q[idx] += mm / 1000
        write_joints(probe, names, q)
        mujoco.mj_kinematics(model, probe)
        goal = start.copy()
        goal[:, 2] += mm / 1000
        np.testing.assert_allclose(action(probe, sites), goal, atol=1e-11)
        yield "vertical", mm, goal
    for trial in range(128):
        # Perturb each controlled arm angle within +/- 0.35 rad and its
        # model limits. The head stays fixed. Sample the torso independently.
        q = initial.copy()
        for i, name in enumerate(names):
            if "_arm_" in name:
                low, high = limits[i]
                q[i] = rng.uniform(max(low, q[i] - 0.35), min(high, q[i] + 0.35))
        q[idx] = rng.uniform(*limits[idx])
        write_joints(probe, names, q)
        mujoco.mj_kinematics(model, probe)
        yield "pose", trial, action(probe, sites)


def pose_errors(model, probe, names, sites, q, goal):
    """RMS per-hand Euclidean position and rotation-distance errors after FK."""
    write_joints(probe, names, q)
    mujoco.mj_kinematics(model, probe)
    actual = action(probe, sites)
    relative = Rotation.from_rotvec(goal[:, 3:]) * Rotation.from_rotvec(actual[:, 3:]).inv()
    return np.sqrt(np.mean(np.sum((goal[:, :3] - actual[:, :3]) ** 2, axis=1))), np.sqrt(
        np.mean(relative.magnitude() ** 2)
    )


def measure(env):
    """Evaluate each target independently from the exact same reset state."""
    ctrl = env.robots[0].composite_controller
    ik = ctrl.joint_action_policy
    model, data = ik.full_model, ik.full_model_data
    names = ik.joint_names
    sites = ik.site_names
    ti, ri = names.index(TORSO), names.index(RIGHT)
    state = data.qpos.copy()
    q = values(data, names)
    assert all(model.joint(name).limited.item() for name in names)
    limits = np.stack([model.joint(name).range for name in names])
    dt, lam = ik.integration_dt, ik.damping
    caps = np.array([ik.max_dq_torso if "torso" in name else ik.max_dq for name in names])
    lo, hi = step_bounds(q, *limits.T, caps, dt)
    jac = finite_jacobian(model, data, names, sites)
    center = null_center(jac, ik.Kn * (ik.q0 - q))
    jac_error = np.max(np.abs(ik._compute_jacobian(model, data) - jac))
    probe = mujoco.MjData(model)
    probe.qpos[:] = data.qpos
    details = dict(
        config=CONFIG,
        joint_names=list(names),
        site_names=list(sites),
        joint_ids=[model.joint(n).id for n in names],
        start=q,
        ranges=limits,
        damping=lam,
        dt=dt,
        max_dq=ik.max_dq,
        max_dq_torso=ik.max_dq_torso,
        input_action=ik.input_action_repr,
        input_frame=ik.input_ref_frame,
        nominal_pose=action(data, sites),
        jacobian=jac,
        max_jac_error=jac_error,
        null_velocity=center,
        null_residual=np.linalg.norm(jac @ center),
        singular_values=np.linalg.svd(jac, compute_uv=False),
        lower=lo,
        upper=hi,
    )
    rows = []
    for kind, case, target in targets(model, data, names, sites):
        desired = ik.solve(target.ravel().copy())
        b = ik.twist.copy()
        raw, expected, expected_pos = oracle(
            jac, b, center, q, limits, names, lam, dt, ik.max_dq, ik.max_dq_torso
        )
        box = solve(jac, b, lo, hi, damping=lam, center=center)
        # An independent library also solves this same bounded problem.
        ref = lsq_linear(
            np.vstack((jac, lam * np.eye(len(q)))),
            np.r_[b, lam * center],
            bounds=(lo, hi),
            method="bvls",
            tol=1e-13,
        )
        if not ref.success:
            raise RuntimeError(ref.message)
        np.testing.assert_allclose(box.velocity, ref.x, atol=1e-8, rtol=1e-8)
        bounded = q + dt * box.velocity
        # Evaluate the actual integrated command *after* joint-range clipping.
        actual = (desired - q) / dt
        residual = jac @ actual - b
        objective = 0.5 * (residual @ residual + lam**2 * np.sum((actual - center) ** 2))
        error_m, error_rad = pose_errors(model, probe, names, sites, desired, target)
        box_error_m, box_error_rad = pose_errors(model, probe, names, sites, bounded, target)
        row = dict(
            kind=kind,
            case=case,
            torso_dq=ik.dq[ti],
            right_dq=ik.dq[ri],
            torso_des=desired[ti],
            reference_torso=expected[ti],
            reference_right=expected[ri],
            box_torso=box.velocity[ti],
            torso_over=int(abs(ik.dq[ti]) > ik.max_dq_torso + 1e-10),
            dq_max_abs=np.max(np.abs(ik.dq - expected)),
            q_des_max_abs=np.max(np.abs(desired - expected_pos)),
            error_m=error_m,
            error_rad=error_rad,
            cost=objective,
            box_error_m=box_error_m,
            box_error_rad=box_error_rad,
            box_cost=box.objective,
            box_gap=box.gap,
            box_kkt=box.kkt_error,
            box_iterations=box.iterations,
            box_ref_max_abs=np.max(np.abs(box.velocity - ref.x)),
            bound_violation=max(0, np.max(lo - actual), np.max(actual - hi)),
        )
        rows.append(row)
        if kind == "vertical" and case == 200:
            details["lift_200mm"] = dict(
                target=target,
                twist=b,
                raw=raw,
                dq=ik.dq.copy(),
                q_des=desired.copy(),
                box_dq=box.velocity,
                box_des=bounded,
                metrics=row,
            )
    np.testing.assert_array_equal(state, data.qpos)
    return rows, details


def rollout(env, steps=40, *, target=None):
    """Track a fixed pair of hand poses at 20 Hz, by default a 20 cm lift."""
    ctrl = env.robots[0].composite_controller
    ik = ctrl.joint_action_policy
    model, data = ik.full_model, ik.full_model_data
    idx = ik.joint_names.index(TORSO)
    if target is None:
        target = action(data, ik.site_names)
        target[:, 2] += 0.2
    u = np.zeros(env.action_dim)
    u[: ik.control_dim] = target.ravel()
    probe = mujoco.MjData(model)
    for step in range(steps):
        before = data.joint(TORSO).qpos.item()
        env.step(u.copy())
        commanded = ctrl.part_controllers["torso"].goal_qpos.item()
        np.testing.assert_allclose(commanded, ik.q_des[idx], atol=1e-10)
        probe.qpos[:] = data.qpos
        p_err, r_err = pose_errors(
            model, probe, ik.joint_names, ik.site_names, values(data, ik.joint_names), target
        )
        yield dict(
            step=step + 1,
            end_time=data.time,
            torso_before=before,
            torso_command=ik.dq[idx],
            torso_goal=commanded,
            torso_after=data.joint(TORSO).qpos.item(),
            torso_qvel=data.joint(TORSO).qvel.item(),
            error_m=p_err,
            error_rad=r_err,
        )
