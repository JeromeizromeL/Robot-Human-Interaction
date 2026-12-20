"""Hold geometry constant while changing the scene layout and joint order."""

import itertools

import mujoco
import numpy as np
from robosuite.utils.ik_utils import IKSolver

from .reference import action, finite_jacobian, null_center, oracle, values, write_joints

NAMES = ("torso_lift", "torso_yaw", "shoulder", "elbow", "wrist", "head")
# The first four layouts have identical kinematics for the whole controlled chain.
# The fifth moves and turns the chain's uncontrolled free base.
LAYOUTS = ("plain", "slide", "ball", "free", "floating")


def build(layout):
    if layout not in LAYOUTS:
        raise ValueError(layout)
    base = '<freejoint name="base"/>' if layout == "floating" else ""
    other = ""
    if layout in ("slide", "ball", "free"):
        other = f'<body pos="2 0 0"><joint name="other" type="{layout}"/><geom size=".03"/></body>'
    model = mujoco.MjModel.from_xml_string(
        f"""
    <mujoco>
      <compiler angle="radian"/>
      <default><geom size=".02" contype="0" conaffinity="0"/></default>
      <worldbody>
        {other}
        <body>{base}<geom/>
          <body><joint name="torso_lift" type="slide" axis="0 0 1" range="0 .4"/><geom/>
            <body pos="0 0 .4"><joint name="torso_yaw" axis="0 0 1" range="-1 1"/><geom/>
              <body pos=".04 .12 .2"><joint name="shoulder" axis="0 1 0" range="-1.8 1.8"/><geom/>
                <body pos=".32 0 0"><joint name="elbow" axis="0 1 0" range=".3 2.6"/><geom/>
                  <body pos=".28 0 0"><joint name="wrist" axis="1 0 0" range="-2 2"/><geom/>
                    <site name="tip" pos=".08 0 .03"/>
                  </body>
                </body>
              </body>
              <body pos="0 0 .35"><joint name="head" axis="1 0 0" range="-1 1"/><geom/></body>
            </body>
          </body>
        </body>
      </worldbody>
    </mujoco>"""
    )
    data = mujoco.MjData(model)
    if base:
        data.joint("base").qpos[:] = [0.4, -0.2, 0.1, np.cos(0.35), 0, 0, np.sin(0.35)]
    return model, data


def run():
    """Exercise all 6! controller orderings on five scene layouts.

    The same fixed state and goal are repeated for each permutation so that
    only representation changes within a layout. All joint limits are active
    in the model. The tip is observed at the starting and goal poses.
    """
    q_start = np.array([0.16, -0.1, -0.45, 1.2, 0.25, -0.25])
    q_target = np.array([0.29, 0.1, -0.65, 1.55, -0.35, -0.25])
    gains = np.array([1.5, 1, 1, 1, 1, 1.2])
    sites = ["tip"]
    for layout in LAYOUTS:
        model, data = build(layout)
        write_joints(data, NAMES, q_target)
        mujoco.mj_forward(model, data)
        goal = action(data, sites)
        write_joints(data, NAMES, q_start)
        mujoco.mj_forward(model, data)
        q = values(data, NAMES)
        limits = np.stack([model.joint(s).range for s in NAMES])
        jac = finite_jacobian(model, data, NAMES, sites)
        center = null_center(jac, -gains * q)
        reference = None
        for order in itertools.permutations(range(len(NAMES))):
            p = list(order)
            names = [NAMES[i] for i in p]
            config = dict(joint_names=names, end_effector_sites=sites, nullspace_gains=gains[p])
            ik = IKSolver(model, data, config, damping=0.05, integration_dt=0.1, max_dq=4.0, max_dq_torso=0.2)
            desired = ik.solve(goal.ravel().copy())
            if reference is None:
                reference = oracle(jac, ik.twist, center, q, limits, NAMES, 0.05, 0.1, 4.0, 0.2)
            _, expect_rate, expect_position = reference
            error = np.max(np.abs(ik.dq - expect_rate[p]))
            position_error = np.max(np.abs(desired - expect_position[p]))
            jac_error = np.max(np.abs(ik._compute_jacobian(model, data) - jac[:, p]))
            dq = ik.dq[np.argsort(p)]
            yield dict(
                layout=layout,
                permutation="p" + "".join(map(str, order)),
                jac_max_abs=jac_error,
                dq_max_abs=error,
                q_des_max_abs=position_error,
                lift=dq[0],
                yaw=dq[1],
                torso_over=int(np.max(np.abs(dq[:2])) > 0.2 + 1e-10),
                mismatch=int(max(error, position_error, jac_error) > 1e-6),
            )
