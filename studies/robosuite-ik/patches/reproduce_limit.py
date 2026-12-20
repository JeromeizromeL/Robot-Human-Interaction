"""A two-slider reproducer for robosuite IKSolver. No robot assets required."""
import mujoco
import numpy as np
from robosuite.utils.ik_utils import IKSolver

model = mujoco.MjModel.from_xml_string(
    """
<mujoco>
  <worldbody>
    <body>
      <joint name="base" type="slide" axis="0 1 0"/>
      <joint name="torso" type="slide" axis="0 0 1" range="-1 1"/>
      <joint name="arm" type="slide" axis="1 0 0" range="-1 1"/>
      <geom size=".01"/>
      <site name="tip"/>
    </body>
  </worldbody>
</mujoco>
"""
)
data = mujoco.MjData(model)
mujoco.mj_forward(model, data)
config = dict(joint_names=["torso", "arm"], end_effector_sites=["tip"], nullspace_gains=[0, 0])
ik = IKSolver(model, data, config, damping=0.5, integration_dt=0.1, max_dq=4.0, max_dq_torso=0.2)
goal = ik.solve(np.array([0.1, 0, 0.075, 0, 0, 0]), Kpos=1.0)
print(ik.dq, goal)
np.testing.assert_allclose(ik.dq, [0.2, 0.8])
