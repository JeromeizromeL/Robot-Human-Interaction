"""Generate the simulated TIAGo views directly from the saved position commands."""

import argparse
import json
from pathlib import Path

import mujoco as mj
import numpy as np
from PIL import Image

from .reference import positions, write_joints
from .tiago import make_env

ROOT = Path(__file__).resolve().parents[1]


def sphere(scene, center, radius, color):
    if scene.ngeom >= scene.maxgeom:
        raise RuntimeError("insufficient space for visualization markers")
    geom = scene.geoms[scene.ngeom]
    mj.mjv_initGeom(
        geom,
        mj.mjtGeom.mjGEOM_SPHERE,
        np.full(3, radius),
        center,
        np.eye(3).ravel(),
        np.array([*color, 1.0], dtype=np.float32),
    )
    geom.emission = 0.6
    scene.ngeom += 1


def render(data_dir, output):
    meta = [json.loads((data_dir / side / "model.json").read_text()) for side in ("before", "after")]
    names = meta[0]["joint_names"]
    goals = np.array(meta[0]["lift_200mm"]["target"])[:, :3]
    examples = [
        ("reset", meta[0]["start"]),
        ("original", meta[0]["lift_200mm"]["q_des"]),
        ("patched", meta[1]["lift_200mm"]["q_des"]),
        ("bounded", meta[0]["lift_200mm"]["box_des"]),
        ("target", (np.array(meta[0]["start"]) + np.r_[0.20, np.zeros(len(names) - 1)])),
    ]
    output.mkdir(parents=True, exist_ok=True)
    env = make_env()
    try:
        solver = env.robots[0].composite_controller.joint_action_policy
        model = solver.full_model
        data = mj.MjData(model)
        data.qpos[:] = solver.full_model_data.qpos
        model.vis.global_.offwidth = 1500
        model.vis.global_.offheight = 900
        camera = mj.MjvCamera()
        camera.type = mj.mjtCamera.mjCAMERA_FREE
        camera.distance = 1.63
        camera.lookat[:] = [-0.44, 0, 0.998]
        camera.elevation = -9
        camera.azimuth = 146
        options = mj.MjvOption()
        options.geomgroup[0] = 0  # hide collision shapes
        options.geomgroup[1] = 1
        options.sitegroup[:] = 0
        with mj.Renderer(model, height=900, width=1500) as renderer:
            for key, q in examples:
                write_joints(data, names, q)
                mj.mj_forward(model, data)
                renderer.update_scene(data, camera=camera, scene_option=options)
                current = positions(data, solver.site_names)
                if key == "target":
                    np.testing.assert_allclose(current, goals, atol=1e-8)
                if key == "reset":
                    Image.fromarray(renderer.render()).save(output / "tiago.jpg", quality=95)
                for start, end in zip(current, goals):
                    sphere(renderer.scene, end, 0.018, (1.0, 0.38, 0.03))
                    sphere(renderer.scene, start, 0.014, (0.02, 0.85, 0.82))
                    if np.linalg.norm(end - start) >= 0.05:
                        for alpha in np.arange(0.2, 0.9, 0.2):
                            sphere(renderer.scene, start + alpha * (end - start), 0.003, (1.0, 0.86, 0.6))
                Image.fromarray(renderer.render()).save(output / f"tiago-{key}.jpg", quality=94)
    finally:
        env.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=ROOT / "data")
    parser.add_argument("--out", type=Path, default=ROOT / "figures")
    opts = parser.parse_args()
    render(opts.data, opts.out)
