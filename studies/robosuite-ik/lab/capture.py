"""Run one side of the comparison with a fresh Python import."""
import argparse
import csv
import hashlib
import json
import platform
from pathlib import Path

import mujoco
import numpy as np
import robosuite
import scipy

from .diagnose import collect
from .physics import record
from .stress import run
from .tiago import make_env, measure


def save_json(path, payload):
    text = json.dumps(payload, default=lambda a: a.tolist(), allow_nan=False, indent=2)
    path.write_text(text + "\n", encoding="utf-8")


def save_csv(path, rows):
    rows = iter(rows)
    first = next(rows)
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=first.keys(), lineterminator="\n")
        writer.writeheader()
        writer.writerow(first)
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("checkout", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    source = Path(robosuite.__file__).resolve().parent
    if source.parent != args.checkout.resolve():
        raise RuntimeError(f"unexpected robosuite import from {source}")
    args.output.mkdir(parents=True, exist_ok=False)
    save_json(
        args.output / "versions.json",
        dict(
            python=platform.python_version(),
            system=platform.system(),
            architecture=platform.machine(),
            numpy=np.__version__,
            scipy=scipy.__version__,
            mujoco=mujoco.__version__,
            robosuite=robosuite.__version__,
            solver_sha256=hashlib.sha256((source / "utils/ik_utils.py").read_bytes()).hexdigest(),
        ),
    )
    print("Testing all joint permutations", flush=True)
    save_csv(args.output / "layouts.csv", run())
    print("Initializing TIAGo", flush=True)
    env = make_env()
    try:
        rows, metadata = measure(env)
        save_csv(args.output / "goals.csv", rows)
        save_json(args.output / "model.json", metadata)
        cases, report = collect(env)
        save_csv(args.output / "probes.csv", cases)
        save_json(args.output / "diagnosis.json", report)
        commands, physics = record(env)
        save_csv(args.output / "rollout.csv", commands)
        save_csv(args.output / "physics.csv", physics)
    finally:
        env.close()


if __name__ == "__main__":
    main()
