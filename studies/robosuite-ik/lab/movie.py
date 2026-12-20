"""Render a synchronized, slowed replay from measured MuJoCo joint states.

Each camera view is a fresh MuJoCo render. The plotted traces use all
recorded integration steps up to the displayed instant. This script never
steps a robot. It reads the study data and uses a scratch simulation.
"""

import argparse
import csv
import json
import subprocess
from functools import lru_cache
from pathlib import Path

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from .reference import positions
from .render import ROOT, sphere
from .tiago import make_env

SIDES = ("before", "after")
WIDTH, HEIGHT = 1600, 900
SIZE = (750, 400)
INK = "#102f43"
SEA = "#006f68"
RUST = "#b84120"
MUTE = "#435e6f"
TINT = "#e9f0f2"
GOLD = "#ffbe57"
FONTS = Path("/usr/share/fonts/truetype/open-sans")
TICKS = list(range(0, 1001, 4))
DISPLAY_TICKS = sorted(set(TICKS + [25, 355]))


def rows(path):
    with path.open(encoding="utf-8", newline="") as f:
        return [{k: float(v) for k, v in row.items()} for row in csv.DictReader(f)]


def views(root, folder, ticks):
    """Write frames to a new directory so runs cannot mix stale joint states."""
    goal = np.array(json.loads((root / "before/model.json").read_text())["lift_200mm"]["target"])[:, :3]
    folder.mkdir(parents=True, exist_ok=False)
    env = make_env()
    try:
        solver = env.robots[0].composite_controller.joint_action_policy
        model = solver.full_model
        data = mj.MjData(model)
        model.vis.global_.offwidth, model.vis.global_.offheight = SIZE
        camera = mj.MjvCamera()
        camera.type = mj.mjtCamera.mjCAMERA_FREE
        camera.distance = 1.23
        camera.lookat[:] = [-0.44, 0, 1.00]
        camera.elevation = -9
        camera.azimuth = 146
        options = mj.MjvOption()
        options.geomgroup[0] = 0
        options.geomgroup[1] = 1
        options.sitegroup[:] = 0
        with mj.Renderer(model, height=SIZE[1], width=SIZE[0]) as renderer:
            for side in SIDES:
                states = rows(root / side / "physics.csv")
                for i in ticks:
                    row = states[i]
                    data.qpos[:] = [row[f"q{j}"] for j in range(model.nq)]
                    mj.mj_forward(model, data)
                    actual = positions(data, solver.site_names)
                    error = np.sqrt(np.mean(np.sum((actual - goal) ** 2, axis=1)))
                    np.testing.assert_allclose(error, row["error_m"], atol=1e-10, rtol=1e-10)
                    renderer.update_scene(data, camera=camera, scene_option=options)
                    for start, end in zip(actual, goal):
                        sphere(renderer.scene, end, 0.019, (1.0, 0.38, 0.03))
                        sphere(renderer.scene, start, 0.015, (0.02, 0.85, 0.82))
                        if np.linalg.norm(end - start) >= 0.05:
                            for alpha in (0.2, 0.4, 0.6, 0.8):
                                sphere(renderer.scene, start + alpha * (end - start), 0.003, (1.0, 0.86, 0.6))
                    im = Image.fromarray(renderer.render())
                    im.save(folder / f"{side}-{i:04d}.png", compress_level=2)
                    if i % 100 == 0:
                        print("Render", side, i, flush=True)
    finally:
        env.close()


@lru_cache(maxsize=32)
def font(size, weight="Regular"):
    return ImageFont.truetype(str(FONTS / f"OpenSans-{weight}.ttf"), size)


def text(draw, x, y, label, size, colour=INK, bold=False, anchor="lm"):
    draw.text((x, y), label, fill=colour, font=font(size, "Bold" if bold else "Regular"), anchor=anchor)


def plot(draw, left, table, tick, field, unit, factor, vmin, vmax, grid, title):
    """Draw elapsed data using every step, including the values between video frames."""
    x0, x1 = left + 56, left + SIZE[0] - 22
    top, bottom = 683, 819
    text(draw, left, 654, title, 21, INK, True)
    text(draw, x1, 654, unit, 18, MUTE, anchor="rm")

    def xy(i, value):
        return x0 + (x1 - x0) * i / 1000, bottom - (bottom - top) * (value - vmin) / (vmax - vmin)

    for value in grid:
        _, y = xy(0, value)
        draw.line((x0, y, x1, y), fill="#b1c8d0" if value == 0 else "#dae7ec", width=2)
        text(draw, x0 - 14, y, f"{value:g}", 16, MUTE, anchor="rm")
    for i in range(0, 1001, 250):
        x, _ = xy(i, 0)
        text(draw, x, bottom + 19, f"{i/500:g} s", 16, MUTE, anchor="mm")
    x, _ = xy(tick, 0)
    draw.line((x, top, x, bottom), fill="#a0aeb6", width=2)
    for side, colour in zip(SIDES, (RUST, SEA)):
        points = [xy(i, r[field] * factor) for i, r in enumerate(table[side][: tick + 1])]
        if tick:
            draw.line(points, fill=colour, width=4, joint="curve")
        x, y = points[-1]
        draw.ellipse((x - 6, y - 6, x + 6, y + 6), fill=colour, outline="white", width=2)


def layout(folder, data, commands, tick, title, subtitle):
    canvas = Image.new("RGB", (WIDTH, HEIGHT), "#fbfdfd")
    draw = ImageDraw.Draw(canvas)
    draw.rectangle((0, 0, WIDTH, 100), fill=INK)
    draw.rectangle((40, 22, 66, 27), fill=GOLD)
    text(draw, 82, 23, "JEROME JOHNY    /    ROBOT CONTROL    /    TIAGo SIMULATION", 16, "#d1e5ed", True)
    text(draw, 40, 65, title, 35, "white", True)
    text(draw, 1560, 24, "SIMULATED TIME", 16, "#b8d2dc", True, anchor="rm")
    text(draw, 1560, 64, f"{tick / 500:.3f} s", 34, GOLD, True, "rm")
    for k, (side, hue, label) in enumerate(zip(SIDES, (RUST, SEA), ("Original", "Corrected"))):
        x = 40 + k * 770
        draw.rectangle((x, 120, x + 9, 144), fill=hue)
        text(draw, x + 23, 130, label, 25, hue, True)
        text(draw, x + SIZE[0], 131, "Torso command limit    0.200 m/s", 19, MUTE, anchor="rm")
        with Image.open(folder / f"{side}-{tick:04d}.png") as view:
            canvas.paste(view, (x, 157))
        row = data[side][tick]
        # The first control action is set at t=0. At a boundary the command is
        # the one which produced the displayed integration step.
        current = commands[side][max(0, (tick - 1) // 25)]["torso_command"]
        draw.rectangle((x, 557, x + SIZE[0] - 1, 626), fill=TINT)
        for i, (metric, value) in enumerate(
            [
                ("IK COMMAND", f"{current:.3f} m/s"),
                ("TORSO VELOCITY", f"{row['velocity']:.3f} m/s"),
                ("HAND ERROR", f"{row['error_m'] * 1000:.1f} mm"),
            ]
        ):
            text(draw, x + 16 + i * 250, 574, metric, 15, MUTE, True)
            text(draw, x + 16 + i * 250, 604, value, 25, hue, True)
    plot(draw, 40, data, tick, "velocity", "m/s", 1, -0.06, 0.59, (0, 0.2, 0.4), "Simulated torso velocity")
    plot(draw, 810, data, tick, "error_m", "mm", 1000, 0, 210, (0, 100, 200), "RMS distance to both targets")
    draw.rectangle((0, 862, WIDTH, HEIGHT), fill=INK)
    text(draw, 40, 880, subtitle, 18, "white")
    text(draw, 1560, 880, "robosuite   /   MuJoCo   /   Codex assisted", 16, "#d1e5ed", anchor="rm")
    return canvas


def scenes(summary):
    """Specify a title, view and duration in frames at 25 fps."""

    def item(t, title, message, hold=1):
        return (t, title, message, hold)

    yield item(
        0,
        "Lift both hands by 20 cm",
        "Orange dots mark the targets. Cyan dots mark the grip sites. Both simulations start at the same pose.",
        95,
    )
    yield item(
        0,
        "The first command exceeds the torso setting",
        "The torso has simulator ID 3 and controller slot 0. The original controller limits the arm in slot 3.",
        105,
    )
    for tick in TICKS[1:]:
        if tick <= 248:
            title = "The original torso rises faster"
        elif tick <= 500:
            title = "The corrected arms take longer to reach"
        else:
            title = "Both RMS errors settle below 25 mm"
        yield item(
            tick,
            title,
            "One-fifth speed. Each frame shows a measured state. The curves include all 500 physics steps per second.",
        )
    a, b = (summary[side]["physics"]["peak_speed"] for side in SIDES)
    yield item(
        1000,
        f"Peak torso speed fell from {a:.3f} to {b:.3f} m/s",
        "The rate inside the solver and the speed measured in the simulator are different quantities.",
        130,
    )
    yield item(
        1000,
        "The corrected limit holds at all 40 updates",
        "One simulated reach with corrected joint indexing. Hardware safety and collision avoidance require separate tests.",
        100,
    )


def encode(data_dir, folder, output, preview=False):
    data = {side: rows(data_dir / side / "physics.csv") for side in SIDES}
    commands = {side: rows(data_dir / side / "rollout.csv") for side in SIDES}
    summary = json.loads((data_dir / "summary.json").read_text())
    shots = list(scenes(summary))
    if preview:
        for j in (0, 1, 7, 26, 90, -2, -1):
            tick, title, msg, _ = shots[j]
            layout(folder, data, commands, tick, title, msg).save(folder / f"layout-{j}.png")
        return
    output.parent.mkdir(parents=True, exist_ok=True)
    cmd = [
        "ffmpeg",
        "-hide_banner",
        "-loglevel",
        "error",
        "-n",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-s",
        f"{WIDTH}x{HEIGHT}",
        "-r",
        "25",
        "-i",
        "-",
        "-an",
        "-vcodec",
        "libx264",
        "-pix_fmt",
        "yuv420p",
        "-preset",
        "medium",
        "-crf",
        "17",
        "-threads",
        "2",
        "-movflags",
        "+faststart",
        "-metadata",
        "title=Which joint did the robot limit?",
        "-metadata",
        "artist=Jerome Johny with OpenAI Codex assistance",
        str(output),
    ]
    with subprocess.Popen(cmd, stdin=subprocess.PIPE) as encoder:
        for tick, heading, subtitle, frames in shots:
            rgb = layout(folder, data, commands, tick, heading, subtitle).tobytes()
            for _ in range(frames):
                encoder.stdin.write(rgb)
        encoder.stdin.close()
        if encoder.wait() != 0:
            raise RuntimeError("ffmpeg could not encode the movie")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=ROOT / "data")
    parser.add_argument("--frames", type=Path, required=True)
    parser.add_argument("--out", type=Path, default=ROOT / "figures/tiago-replay.mp4")
    parser.add_argument("--encode-only", action="store_true", help="reuse a complete frame directory")
    parser.add_argument(
        "--preview-only", action="store_true", help="only generate a few representative layouts"
    )
    opts = parser.parse_args()
    if not opts.encode_only:
        views(opts.data, opts.frames, DISPLAY_TICKS if not opts.preview_only else (0, 24, 100, 356, 1000))
    encode(opts.data, opts.frames, opts.out, opts.preview_only)
