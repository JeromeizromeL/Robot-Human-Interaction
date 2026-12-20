"""An independent, name-addressed oracle for scalar joints in MuJoCo."""

import mujoco
import numpy as np
from scipy.linalg import null_space
from scipy.spatial.transform import Rotation


def values(data, names):
    return np.array([data.joint(name).qpos.item() for name in names])


def write_joints(data, names, q):
    if len(names) != len(q):
        raise ValueError("one position is required per scalar joint")
    for name, value in zip(names, q):
        data.joint(name).qpos[0] = value


def positions(data, sites):
    return np.array([data.site(name).xpos for name in sites])


def rotations(data, sites):
    return Rotation.from_matrix([data.site(name).xmat.reshape(3, 3) for name in sites])


def action(data, sites):
    """Absolute world-frame positions and rotation vectors, one row per site."""
    return np.column_stack((positions(data, sites), rotations(data, sites).as_rotvec()))


def finite_jacobian(model, state, names, sites, step=1e-6):
    """Central differences of site poses, perturbing one named joint at a time.

    R(+h) R(-h)^T produces a spatial (world-frame) angular difference. The
    original state and its derived arrays are never used as scratch buffers.
    """
    data = mujoco.MjData(model)
    data.qpos[:] = state.qpos
    data.mocap_pos[:] = state.mocap_pos
    data.mocap_quat[:] = state.mocap_quat
    jac = np.zeros((6 * len(sites), len(names)))
    for k, name in enumerate(names):
        q = data.joint(name).qpos
        if q.size != 1:
            raise ValueError(f"expected a scalar joint, got {name}")
        start = q.item()
        q[:] = start + step
        mujoco.mj_kinematics(model, data)
        p_plus, r_plus = positions(data, sites), rotations(data, sites)
        q[:] = start - step
        mujoco.mj_kinematics(model, data)
        dp = p_plus - positions(data, sites)
        dr = (r_plus * rotations(data, sites).inv()).as_rotvec()
        jac[:, k] = np.column_stack((dp, dr)).ravel() / (2 * step)
        q[:] = start
    return jac


def null_center(jac, posture):
    """Exclude singular values at the numerical differentiation noise scale."""
    z = null_space(jac, rcond=1e-8)
    return z @ (z.T @ posture)


def oracle(jac, twist, center, q, limits, names, damping, dt, global_limit, torso_limit):
    """Independent rectangular least squares followed by robosuite's scaling policy."""
    n = len(names)
    a = np.vstack((jac, damping * np.eye(n)))
    rhs = np.r_[twist, damping * center]
    raw = np.linalg.lstsq(a, rhs, rcond=None)[0]
    command = dict(zip(names, raw))
    for group, cap in [(names, global_limit), ([s for s in names if "torso" in s], torso_limit)]:
        peak = max((abs(command[s]) for s in group), default=0.0)
        if 0 < cap < peak:
            for s in group:
                command[s] *= cap / peak
    rate = np.array([command[s] for s in names])
    return raw, rate, np.clip(q + dt * rate, limits[:, 0], limits[:, 1])
