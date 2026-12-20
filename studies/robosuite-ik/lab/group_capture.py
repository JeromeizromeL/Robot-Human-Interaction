"""Construct diagnostic poses and exercise real IKSolver order permutations.

For simulation only. There is no motion or physical robot in this test. The
reference and tested solvers share a state snapshot. Both return position
targets. Internal joint rates are saved solely as an independent audit.
"""

import argparse
import csv
import gzip
import hashlib
from io import TextIOWrapper
from itertools import combinations
from pathlib import Path

import mujoco
import numpy as np
import robosuite
from scipy.optimize import linprog
from scipy.spatial.transform import Rotation

from limit_probe import visibility
from verify import HASH

from .capture import save_json
from .diagnose import setup
from .reference import action, finite_jacobian, null_center, values, write_joints
from .tiago import make_env

SEED = 8757
PROBES = 4
GAIN = 0.95


def gr1():
    """Load robosuite's default GR1 controller. Do not advance the environment."""
    env = robosuite.make(
        "Lift",
        robots="GR1",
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


def posture(names, q):
    """Move joints outside the two hand chains away from their rest positions."""
    angles = {
        "head_yaw": 0.65,
        "head_roll": 0.25,
        "head_pitch": -0.25,
        "head_1_joint": 0.50,
        "head_2_joint": -0.45,
    }
    for i, name in enumerate(names):
        part = name.removeprefix("robot0_")
        if part in angles:
            q[i] = angles[part]
        elif "_leg_" in part:
            sign = 1 if part.startswith("l_") else -1
            q[i] = {
                "hip_roll": sign * 0.35,
                "hip_yaw": sign * 0.40,
                "hip_pitch": -0.55,
                "knee_pitch": 0.72,
                "ankle_pitch": -0.40,
                "ankle_roll": sign * 0.32,
            }[part.split("_leg_")[1]]
    return q


def candidate_twists(mat, off, travel, q, bounds, ceiling, policy):
    """Search signs, then minimize the normalized target size inside each orthant.

    The global optimality certificate for the limiter margin comes from an
    independent upper bound. We make no optimality claim for target size
    across different orthants or for the search when no witness is found.
    """
    rng = np.random.default_rng(SEED)
    dt, cap = policy.integration_dt, policy.max_dq_torso
    radius = np.tile([1.9] * 3 + [4.75] * 3, 2)
    # A small slack keeps finite-difference and rotation conversions away
    # from the threshold. Stay below the global rescaling threshold as well.
    minimum = cap + travel * ceiling / dt + 0.001
    n = len(q)
    seen = []
    for trial in range(400):
        signs = np.where(mat @ (rng.uniform(-1, 1, 12) * radius) + off >= 0, 1, -1)
        room = np.where(signs > 0, bounds[:, 1] - q, q - bounds[:, 0])
        if np.any(room < minimum * dt):
            continue
        signed = mat * signs[:, None]
        a = np.block(
            [
                [-signed, np.zeros((n, 1))],
                [signed, np.zeros((n, 1))],
                [np.eye(12), -radius[:, None]],
                [-np.eye(12), -radius[:, None]],
            ]
        )
        rhs = np.r_[-minimum + signs * off, policy.max_dq - 0.1 - signs * off, np.zeros(24)]
        result = linprog(
            np.r_[np.zeros(12), 1], A_ub=a, b_ub=rhs, bounds=[(None, None)] * 12 + [(0, 1)], method="highs"
        )
        if not result.success:
            continue
        b = result.x[:12]
        if any(np.allclose(b, x) for x in seen):
            continue
        seen.append(b)
        yield trial, b, result.fun


def to_hand_targets(policy, state, b):
    """Convert desired world twists into the configured absolute action."""
    if policy.input_action_repr != "absolute" or policy.input_rotation_repr != "axis_angle":
        raise ValueError("study expects absolute position plus a rotation vector")
    target = action(state, policy.site_names)
    move = b.reshape(2, 6) * policy.integration_dt / GAIN
    target[:, :3] += move[:, :3]
    target[:, 3:] = (Rotation.from_rotvec(move[:, 3:]) * Rotation.from_rotvec(target[:, 3:])).as_rotvec()
    if policy.input_ref_frame == "base":
        # The GR1 base at reset is translated, with no world rotation.
        np.testing.assert_allclose(state.body("robot0_base").xmat, np.eye(3).ravel(), atol=1e-12)
        target[:, :3] -= state.body("robot0_base").xpos
    elif policy.input_ref_frame != "world":
        raise ValueError("unrecognized input frame")
    return target


def design(policy, state):
    model, names = policy.full_model, policy.joint_names
    q = posture(names, values(state, names))
    bounds = np.stack([model.joint(n).range for n in names])
    if not all(model.joint(n).limited.item() for n in names):
        raise ValueError("all study joints require a finite travel")
    if np.any((q < bounds[:, 0]) | (q > bounds[:, 1])):
        raise ValueError("infeasible probe posture")
    write_joints(state, names, q)
    mujoco.mj_forward(model, state)
    jac = finite_jacobian(model, state, names, policy.site_names)
    matrix = jac.T @ np.linalg.solve(jac @ jac.T + policy.damping**2 * np.eye(12), np.eye(12))
    off = null_center(jac, policy.Kn * (policy.q0 - q))
    fixed = np.array(["_head_" in n or "_leg_" in n for n in names])
    # These axes are outside both gripper ancestry paths in the two models.
    np.testing.assert_allclose(jac[:, fixed], 0, atol=1e-10)
    np.testing.assert_allclose(off[fixed], -q[fixed], atol=1e-10)
    dt, cap = policy.integration_dt, policy.max_dq_torso
    travel = np.ptp(bounds, axis=1)
    ceiling = min(dt * (np.abs(q[fixed]) - cap) / travel[fixed])
    if ceiling <= 0:
        raise ValueError("an unobservable posture joint bounds the margin at zero")
    step = np.full(len(names), cap * dt)
    ref = setup(model, state, policy, list(range(len(q))), False)
    probes = []
    move = ~fixed
    for trial, b, size in candidate_twists(
        matrix[move], off[move], travel[move], q[move], bounds[move], ceiling, policy
    ):
        goal = to_hand_targets(policy, state, b)
        y0 = ref.solve(goal.ravel().copy(), Kpos=GAIN, Kori=GAIN).copy()
        score = visibility(q[None], y0[None], step, travel)[0]
        if score.min() < ceiling - 1e-11:
            continue
        np.testing.assert_allclose(ref.twist, b, atol=1e-5, rtol=0)
        np.testing.assert_allclose(ref.dq, matrix @ b + off, atol=1e-5, rtol=0)
        probes.append(
            dict(
                trial=trial,
                twist=b,
                target=goal,
                relative_size=size,
                reference=y0,
                unscaled_rates=ref.dq.copy(),
                visibility=score,
            )
        )
        if len(probes) == PROBES:
            break
    if len(probes) != PROBES:
        raise RuntimeError("failed to find enough distinct, fully informative poses")
    return dict(
        names=names,
        solver_slots=[i for i, n in enumerate(names) if "torso" in n],
        joint_ids=[model.joint(n).id for n in names if "torso" in n],
        bounds=bounds,
        q=q,
        gain=GAIN,
        damping=policy.damping,
        dt=dt,
        limit=cap,
        global_limit=policy.max_dq,
        frame=policy.input_ref_frame,
        ceiling=ceiling,
        probes=probes,
    )


def exercise(policy, state, design, output):
    """Map every possible k-subset onto the original solver's torso slots."""
    names = design["names"]
    axes = set(range(len(names)))
    ids = design["joint_ids"]
    if ids != sorted(ids) or not set(ids) <= axes:
        raise ValueError("the original solver would address a nonexistent slot")
    with output.open("xb") as dest, gzip.GzipFile(filename="", fileobj=dest, mode="wb", mtime=0) as stream:
        with TextIOWrapper(stream, encoding="utf-8", newline="") as out:
            writer = csv.writer(out, lineterminator="\n")
            writer.writerow(["slots", "probe", *[f"y{j}" for j in range(len(names))]])
            for i, group in enumerate(combinations(range(len(names)), len(ids))):
                if i % 500 == 0:
                    print("Placement", i, flush=True)
                assignments = dict(zip(ids, group))
                other = iter(sorted(axes - set(group)))
                order = [assignments[k] if k in assignments else next(other) for k in range(len(names))]
                solver = setup(policy.full_model, state, policy, order, True)
                undo = np.argsort(order)
                for idx, probe in enumerate(design["probes"]):
                    result = solver.solve(probe["target"].ravel().copy(), Kpos=GAIN, Kori=GAIN)
                    writer.writerow([" ".join(map(str, group)), idx, *result[undo]])


def main(side, output):
    src = Path(robosuite.__file__).resolve().parent / "utils" / "ik_utils.py"
    if hashlib.sha256(src.read_bytes()).hexdigest() != HASH[side]:
        raise ValueError("expected the specified solver source")
    output.mkdir(parents=True, exist_ok=False)
    for tag, builder in (("gr1", gr1), ("tiago", make_env)):
        env = builder()
        print("Testing", tag, side, flush=True)
        try:
            policy = env.robots[0].composite_controller.joint_action_policy
            state = mujoco.MjData(policy.full_model)
            state.qpos[:] = policy.full_model_data.qpos
            state.mocap_pos[:] = policy.full_model_data.mocap_pos
            state.mocap_quat[:] = policy.full_model_data.mocap_quat
            certificate = design(policy, state)
            save_json(output / f"{tag}.json", certificate)
            exercise(policy, state, certificate, output / f"{tag}.csv.gz")
            print("Complete", tag, side, flush=True)
        finally:
            env.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--side", choices=("before", "after"), required=True)
    args = parser.parse_args()
    main(args.side, args.out)
