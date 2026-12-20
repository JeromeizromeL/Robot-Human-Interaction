"""Build the portable, offline teaching page from the checked-in measurements.

The only dependency for publishing the page is Pillow with WebP support.
Run the movie renderer first to obtain the 253 pairs of simulator views.
"""

import argparse
import base64
import csv
import io
import json
from pathlib import Path

from PIL import Image

from .group_web import gr1_data

BASE = Path(__file__).resolve().parents[1]
SOURCES = Path(__file__).with_name("web")
TICKS = sorted(set(range(0, 1001, 4)) | {25, 355})


def picture(path, width=525):
    with Image.open(path) as frame:
        size = (width, round(frame.height * width / frame.width))
        image = frame.resize(size, Image.Resampling.LANCZOS)
        result = io.BytesIO()
        image.save(result, format="WEBP", quality=80, method=4)
    return "data:image/webp;base64," + base64.b64encode(result.getvalue()).decode("ascii")


def rows(path):
    with path.open(newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def numbers(row, keys):
    return [round(float(row[k]), 10) for k in keys.split()]


def render_frames(folder):
    return {
        side: [picture(folder / f"{side}-{tick:04d}.png") for tick in TICKS] for side in ("before", "after")
    }


def payload(root, frames):
    data = root / "data"
    summary = read(data / "summary.json")
    obj = {"ticks": TICKS, "frames": frames}
    for tag in ("before", "after"):
        goals = rows(data / tag / "goals.csv")
        obj[tag] = {
            "sweep": [
                numbers(r, "case torso_dq torso_des right_dq error_m error_rad")
                for r in goals
                if r["kind"] == "vertical"
            ],
            "curve": [numbers(r, "velocity error_m torso") for r in rows(data / tag / "physics.csv")],
            "control": [numbers(r, "torso_command torso_goal") for r in rows(data / tag / "rollout.csv")],
        }
        if len(obj[tag]["curve"]) != 1001 or len(obj[tag]["sweep"]) != 71:
            raise ValueError("incomplete measurements")
        if obj[tag]["curve"][round(summary[tag]["physics"]["peak_time"] * 500)][0] <= 0:
            raise ValueError("unexpected physics trace")
    info = read(data / "before/diagnosis.json")
    plan = info["plans"][0]
    obj["probe"] = dict(
        scores=[info["vertical_max"], info["reset_max"], plan["peaks"]],
        scale=info["scales"],
        q=plan["position"][0],
        ref=plan["reference"][0],
        readings=[q["actual"][0] for q in plan["checks"]],
        cap=info["max_step"],
        radius=summary["before"]["probe"]["noise_radius"],
    )
    obj["pose"] = {
        k: picture(root / f"figures/tiago-{k}.jpg", 840) for k in ("reset", "original", "patched", "bounded")
    }
    obj["gr1"] = gr1_data(root)
    obj["gr1"]["photo"] = picture(root / "figures" / "gr1-probe.jpg", 800)
    obj["log"] = {}
    for tag in ("before", "after"):
        model = read(data / tag / "model.json")
        limit = model["dt"] * model["max_dq_torso"]
        commands = rows(data / "commands" / f"{tag}.csv")
        if len(commands) != 398:
            raise ValueError("missing logged commands")
        obj["log"][tag] = [
            [
                max(0, abs(float(row[f"y{j}"]) - float(row[f"q{j}"])) - limit) / (high - low)
                for row in commands
            ]
            for j, (low, high) in enumerate(model["ranges"])
        ]
    obj["guard"] = []
    for r in rows(data / "guard.csv")[:199]:
        item = [r["kind"], int(r["case"]), float(r["fraction"])]
        for tag in ("patched", "full", "guarded"):
            item.append(
                numbers(r, " ".join(f"{tag}_{x}" for x in ("right_m", "left_m", "right_rad", "left_rad")))
            )
        obj["guard"].append(item)
    return obj


def build(frames, target, cache=None):
    if cache is not None and cache.is_file():
        images = read(cache)
    else:
        images = render_frames(frames)
        if cache is not None:
            cache.write_text(json.dumps(images), encoding="utf-8")
    if not all(len(images[s]) == len(TICKS) for s in ("before", "after")):
        raise ValueError("stale image set")
    doc = (SOURCES / "page.html").read_text(encoding="utf-8")
    values = {
        "CSS": (SOURCES / "style.css").read_text(encoding="utf-8"),
        "PROGRAM": "\n".join(
            (SOURCES / name).read_text(encoding="utf-8") for name in ("group.js", "logs.js", "lesson.js")
        ),
        "READINGS": json.dumps(payload(BASE, images), allow_nan=False, separators=(",", ":")).replace(
            "<", r"\u003c"
        ),
    }
    for key, val in values.items():
        marker = f"<!--{key}-->"
        if doc.count(marker) != 1:
            raise ValueError(f"expected a single {key} marker in the template")
        doc = doc.replace(marker, val)
    target.write_text(doc, encoding="utf-8")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--frames", type=Path, required=True)
    cli.add_argument("--out", type=Path, default=BASE / "explorer.html")
    cli.add_argument("--cache", type=Path, help="optional, for repeat builds of the same rendered frames")
    args = cli.parse_args()
    build(args.frames, args.out, args.cache)
