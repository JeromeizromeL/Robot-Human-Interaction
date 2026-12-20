"""Replay every TIAGo target as an independent fixed-pose tracking experiment.

A worker writes one file per target. Jobs use separate Python processes and
MuJoCo states. A later pass combines them in the same order as goals.csv.
"""

import argparse
import csv
import gzip
import hashlib
import io
from pathlib import Path

import numpy as np
import robosuite

from verify import DATA, HASH, read_table

from .physics import record
from .tiago import make_env, targets


def collect(side, out, worker, workers):
    if not 0 <= worker < workers <= 199:
        raise ValueError("provide a valid zero-based worker and at most 199 workers")
    source = Path(robosuite.__file__).resolve().parent / "utils" / "ik_utils.py"
    if hashlib.sha256(source.read_bytes()).hexdigest() != HASH[side]:
        raise ValueError("unexpected robosuite import")
    expected = read_table(DATA / side / "goals.csv")
    folder = out / side
    folder.mkdir(parents=True, exist_ok=True)
    env = make_env()
    try:
        state = env.sim.get_state()
        ik = env.robots[0].composite_controller.joint_action_policy
        library = list(targets(ik.full_model, ik.full_model_data, ik.joint_names, ik.site_names))
        if len(library) != 199 or len(expected) != len(library):
            raise ValueError("unexpected library length")
        for index in range(worker, len(library), workers):
            kind, case, goal = library[index]
            label = expected[index]
            if (kind, case) != (label["kind"], int(label["case"])):
                raise ValueError("goal order differs")
            env.reset()
            env.sim.set_state(state)
            env.sim.forward()
            np.testing.assert_array_equal(env.sim.data.qpos, state.qpos)
            np.testing.assert_array_equal(env.sim.data.qvel, state.qvel)
            commands, trace = record(env, target=goal)
            np.testing.assert_allclose(
                [commands[0]["torso_command"], commands[0]["torso_goal"]],
                [float(label["torso_dq"]), float(label["torso_des"])],
                rtol=0,
                atol=1e-10,
            )
            if kind == "vertical" and case == 200:
                reference = read_table(DATA / side / "physics.csv")
                for name in ("velocity", "torso", "error_m"):
                    np.testing.assert_allclose(
                        [r[name] for r in trace], [float(r[name]) for r in reference], atol=1e-10, rtol=0
                    )
            columns = ["tick", "torso", "velocity", "error_m"]
            for tag, batch, fields in [
                ("motion", trace, columns),
                ("policy", commands, list(commands[0])),
            ]:
                path = folder / f"{index:03}-{tag}.csv"
                with path.open("x", newline="", encoding="utf-8") as stream:
                    w = csv.writer(stream, lineterminator="\n")
                    w.writerow(["trial", "kind", "case", *fields])
                    w.writerows([index, kind, case, *(row[k] for k in fields)] for row in batch)
            print(side, index, kind, case, flush=True)
    finally:
        env.close()


def combine(folder, dest):
    dest.mkdir(parents=True, exist_ok=False)
    for side in ("before", "after"):
        for tag, length in (("motion", 1001), ("policy", 40)):
            path = dest / f"{side}-{tag}.csv.gz"
            with path.open("xb") as raw, gzip.GzipFile(
                filename="", fileobj=raw, mode="wb", mtime=0, compresslevel=6
            ) as zipped, io.TextIOWrapper(zipped, encoding="utf-8", newline="") as stream:
                header = None
                for index in range(199):
                    src = folder / side / f"{index:03}-{tag}.csv"
                    with src.open(encoding="utf-8", newline="") as rows:
                        names = next(rows)
                        if header is None:
                            header = names
                            stream.write(names)
                        if header != names:
                            raise ValueError(f"inconsistent columns in {src}")
                        data = rows.readlines()
                        if len(data) != length:
                            raise ValueError(f"incomplete trial {src}")
                        stream.writelines(data)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--side", choices=("before", "after"))
    parser.add_argument("--worker", type=int, default=0)
    parser.add_argument("--workers", type=int, default=1)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--combine", type=Path, help="folder containing both sets of completed workers")
    args = parser.parse_args()
    if args.combine is not None:
        combine(args.combine, args.out)
    elif args.side is not None:
        collect(args.side, args.out, args.worker, args.workers)
    else:
        parser.error("set --side to capture trials, or --combine to package them")
