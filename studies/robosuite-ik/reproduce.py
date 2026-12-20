"""Replay both sides in a disposable clone. Never patch the supplied checkout."""
import argparse
import os
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parent
BASE = "5ce6643f3092639d08f7b0f90ed1c6a84f50552c"
PATCH = ROOT / "patches/robosuite-ik.patch"


def run(repo, out, *, groups=False, logs_only=False):
    if out.exists():
        raise FileExistsError(f"choose a fresh output directory instead of {out}")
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
    with TemporaryDirectory(prefix="ik-study-") as staging:
        source = Path(staging) / "robosuite"
        # The object store is read through a local clone. checkout and apply
        # operate only inside the new temporary directory.
        subprocess.run(
            ["git", "clone", "--quiet", "--no-checkout", "--local", "--shared", repo, source], check=True
        )
        git = ["git", "-C", source, "-c", "core.autocrlf=false"]
        subprocess.run(git + ["checkout", "--quiet", "--detach", BASE], check=True)
        subprocess.run(git + ["apply", "--check", PATCH], check=True)
        env["PYTHONPATH"] = str(source)
        for side in ("before", "after"):
            print(f"Capturing {side}", flush=True)
            if side == "after":
                subprocess.run(git + ["apply", PATCH], check=True)
            if logs_only:
                subprocess.run(
                    [
                        sys.executable,
                        "-m",
                        "lab.command_capture",
                        "--side",
                        side,
                        "--out",
                        out / f"{side}.csv",
                    ],
                    cwd=ROOT,
                    env=env,
                    check=True,
                )
                continue
            if side == "after":
                subprocess.run(
                    [sys.executable, "-m", "pytest", "-q", "tests/test_controllers/test_ik_utils.py"],
                    cwd=source,
                    env=env,
                    check=True,
                )
            subprocess.run(
                [sys.executable, "-m", "lab.capture", source, out / side], cwd=ROOT, env=env, check=True
            )
            if groups:
                print(f"Capturing group placement tests for {side}", flush=True)
                subprocess.run(
                    [
                        sys.executable,
                        "-m",
                        "lab.group_capture",
                        "--side",
                        side,
                        "--out",
                        out / "groups" / side,
                    ],
                    cwd=ROOT,
                    env=env,
                    check=True,
                )
        if logs_only:
            subprocess.run(
                [sys.executable, ROOT / "audit_commands.py", "--commands", out, "--write-summary"],
                cwd=ROOT,
                env=env,
                check=True,
            )
            return
        print("Checking the four hand errors on nominal and additional states", flush=True)
        subprocess.run(
            [sys.executable, "-m", "lab.guard", "--out", out / "guard.csv"], cwd=ROOT, env=env, check=True
        )
    subprocess.run([sys.executable, ROOT / "verify.py", out, "--write-summary"], check=True)

    if groups:
        subprocess.run(
            [
                sys.executable,
                ROOT / "audit_groups.py",
                "--data",
                out,
                "--groups",
                out / "groups",
                "--write-summary",
            ],
            cwd=ROOT,
            env=env,
            check=True,
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--repo", type=Path, required=True, help="trusted local clone of ARISE-Initiative/robosuite"
    )
    parser.add_argument("--out", type=Path, required=True, help="new output directory")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        "--logs-only",
        action="store_true",
        help="only record and audit TIAGo positions with all configured limits enabled",
    )
    mode.add_argument(
        "--groups",
        action="store_true",
        help="also capture and audit 39,800 limiter-enabled responses on GR1 and TIAGo",
    )
    args = parser.parse_args()
    run(args.repo.resolve(), args.out.resolve(), groups=args.groups, logs_only=args.logs_only)
