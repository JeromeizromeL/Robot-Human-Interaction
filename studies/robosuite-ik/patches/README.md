# Apply the robosuite correction

The [portable patch](robosuite-ik.patch) changes a single implementation file and adds seven small test cases. The first line records the original Git commit. It applies to [ARISE-Initiative/robosuite at 5ce6643](https://github.com/ARISE-Initiative/robosuite/tree/5ce6643f3092639d08f7b0f90ed1c6a84f50552c). It does not add the experimental optimization or diagnostic tools to robosuite.

## Review in a disposable checkout

Run the commands below from the study directory using a fresh Python 3.10 environment with Git. The new checkout lives under the ignored directory `runs`. The checkout requires the indicated commit. Git can fetch it directly from GitHub.

```sh
mkdir -p runs
git init -q runs/upstream
git -C runs/upstream remote add origin https://github.com/ARISE-Initiative/robosuite.git
git -C runs/upstream fetch --depth=1 origin 5ce6643f3092639d08f7b0f90ed1c6a84f50552c
git -C runs/upstream switch -c review-ik FETCH_HEAD
python -m pip install -r requirements.txt -e runs/upstream
git -C runs/upstream apply --check ../../patches/robosuite-ik.patch
git -C runs/upstream apply ../../patches/robosuite-ik.patch
cd runs/upstream
python -m pytest -q tests/test_controllers/test_ik_utils.py
```

For a headless Linux machine with Mesa EGL, export `MUJOCO_GL=egl`, `PYOPENGL_PLATFORM=egl` and `NUMBA_DISABLE_JIT=1` before running the tests. The full project suite uses `python -m pytest` with no extra arguments because some existing test files parse command-line options during import.

To retain the original patch author's metadata in a new commit, use `git am ../../patches/robosuite-ik.patch` in the fresh checkout in place of the second `git apply` command. A Git identity is required to create a commit. Do not use both.

## Scope

The solver consumes a scalar position and velocity for each controlled hinge or slide. Free and ball joints elsewhere in the scene are supported. Selecting a free or ball joint as a scalar command now reports an explicit input error. The default TIAGo configuration uses a different controller. To exercise the reported case, explicitly select `default_tiago_whole_body_ik.json`.

The patch was prepared for Jerome Johny with OpenAI Codex assistance. Upstream code is subject to the [robosuite license and notices](LICENSE-robosuite.txt).

## Reproduce the failure before applying the patch

With the original checkout installed, run `python patches/reproduce_limit.py` from the study directory. It prints the rates and requested positions, then deliberately fails its assertion on the original solver. After applying the patch, rerun it in a fresh process. It should print `[0.2 0.8] [0.02 0.08]` and finish successfully. The [validation record](../VALIDATION.md) covers the full local upstream suite and the seven new tests.
