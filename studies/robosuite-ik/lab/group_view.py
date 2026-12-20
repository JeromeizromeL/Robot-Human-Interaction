"""Render two GR1 model views for the group diagnosis experiment."""
import argparse
import json
from pathlib import Path

import mujoco as mj
import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation

from .group_capture import gr1
from .reference import positions, write_joints
from .render import ROOT, sphere


def generate(info, out):
    env = gr1()
    try:
        policy = env.robots[0].composite_controller.joint_action_policy
        model = policy.full_model
        state = mj.MjData(model)
        state.qpos[:] = policy.full_model_data.qpos
        model.vis.global_.offwidth = 1500
        model.vis.global_.offheight = 900
        camera = mj.MjvCamera()
        camera.type = mj.mjtCamera.mjCAMERA_FREE
        camera.distance = 1.58
        camera.lookat[:] = [-0.45, 0, 1.26]
        camera.elevation = -6
        camera.azimuth = 148
        options = mj.MjvOption()
        options.geomgroup[0] = 0
        options.geomgroup[1] = 1
        options.sitegroup[:] = 0
        out.mkdir(parents=True, exist_ok=True)
        with mj.Renderer(model, height=900, width=1500) as renderer:
            for pose in ("reset", "probe"):
                if pose == "probe":
                    write_joints(state, info["names"], info["q"])
                mj.mj_forward(model, state)
                renderer.update_scene(state, camera=camera, scene_option=options)
                if pose == "probe":
                    first = np.array(info["probes"][0]["target"])[:, :3]
                    body = state.body("robot0_base")
                    goals = Rotation.from_matrix(body.xmat.reshape(3, 3)).apply(first) + body.xpos
                    for start, end in zip(positions(state, policy.site_names), goals):
                        sphere(renderer.scene, end, 0.018, (1.0, 0.38, 0.03))
                        sphere(renderer.scene, start, 0.014, (0.02, 0.85, 0.82))
                Image.fromarray(renderer.render()).save(out / f"gr1-{pose}.jpg", quality=94)
    finally:
        env.close()


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--design", type=Path, default=ROOT / "data/groups/before/gr1.json")
    cli.add_argument("--out", type=Path, default=ROOT / "figures")
    args = cli.parse_args()
    generate(json.loads(args.design.read_text(encoding="utf-8")), args.out)
