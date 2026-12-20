"""Run the full 199-target closed-loop validation in two isolated source trees.

For a cheaper check on a laptop, use audit_motion.py with the bundled tables.
This program requires the Linux robosuite environment from REPRODUCE.md.
"""

import argparse
import os
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from tempfile import TemporaryDirectory

from reproduce import BASE, PATCH, ROOT


def run(repo, out, workers=1):
    if out.exists():
        raise FileExistsError(f"choose a fresh output directory instead of {out}")
    if not 1 <= workers <= 199:
        raise ValueError("choose 1 to 199 workers per revision")
    subprocess.run(["git", "-C", repo, "cat-file", "-e", BASE + "^{commit}"], check=True)
    env = dict(
        os.environ,
        OPENBLAS_NUM_THREADS="1",
        OMP_NUM_THREADS="1",
        MKL_NUM_THREADS="1",
        NUMBA_DISABLE_JIT="1",
        PYTHONDONTWRITEBYTECODE="1",
    )
    if sys.platform.startswith("linux"):
        env.setdefault("MUJOCO_GL", "egl")
        env.setdefault("PYOPENGL_PLATFORM", env["MUJOCO_GL"])
    with TemporaryDirectory(prefix="ik-tracking-") as temporary:
        stage = Path(temporary)
        capture = stage / "trials"
        program = [sys.executable, "-u", "-m", "lab.trajectories"]
        envs = {}
        for side in ("before", "after"):
            source = stage / side
            subprocess.run(
                ["git", "clone", "--quiet", "--no-checkout", "--local", "--shared", repo, source], check=True
            )
            git = ["git", "-C", source, "-c", "core.autocrlf=false"]
            subprocess.run(git + ["checkout", "--quiet", "--detach", BASE], check=True)
            if side == "after":
                subprocess.run(git + ["apply", "--check", PATCH], check=True)
                subprocess.run(git + ["apply", PATCH], check=True)
            envs[side] = dict(env, PYTHONPATH=str(source))
        with ThreadPoolExecutor(max_workers=2 * workers) as pool:
            jobs = []
            for side, environment in envs.items():
                for number in range(workers):
                    args = [
                        "--out",
                        capture,
                        "--side",
                        side,
                        "--worker",
                        str(number),
                        "--workers",
                        str(workers),
                    ]
                    jobs.append(
                        pool.submit(subprocess.run, program + args, cwd=ROOT, env=environment, check=True)
                    )
            for job in jobs:
                job.result()
        subprocess.run(
            program + ["--combine", capture, "--out", out], cwd=ROOT, env=envs["before"], check=True
        )
    subprocess.run(
        [sys.executable, ROOT / "audit_motion.py", "--data", out, "--write-summary"],
        cwd=ROOT,
        env=env,
        check=True,
    )


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument(
        "--repo", type=Path, required=True, help="local robosuite clone with the pinned revision"
    )
    cli.add_argument(
        "--out", type=Path, required=True, help="new destination for the compressed trajectories"
    )
    cli.add_argument(
        "--workers", type=int, default=1, help="worker processes per side, two sides run at once"
    )
    args = cli.parse_args()
    run(args.repo.resolve(), args.out.resolve(), workers=args.workers)
