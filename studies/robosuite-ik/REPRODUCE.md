# Reproduce and review

Work in this directory (`studies/robosuite-ik`). All experiments are offline simulations. Running them against a physical robot or overriding a hardware limiter is outside the protocol.

## 1. Audit the supplied measurements

With Python 3.10 or newer, run the checks without installing any packages.

```sh
python verify.py
```

The script checks the recorded solver hashes, all 720 permutations per scene, 199 controller targets, 40 control intervals and 1,000 simulation steps, probe compatibility, the analytic bound and the recorded endpoint decisions. This audit recomputes statistics from saved data. The independent simulation replay below regenerates the data.

## 2. Test the reusable tools

Create an isolated Python environment and run the example, then the mathematical and regression checks. These require no MuJoCo installation.

```sh
python -m venv .venv
. .venv/bin/activate
python -m pip install numpy scipy pytest
python example.py
python -m pytest -q tests
```

On Windows, use `.venv\Scripts\Activate.ps1` in PowerShell to activate the environment. Use Linux for the full headless run below. Sampling uses fixed seeds. The optimizer tests include face enumeration, a numerical comparison against SciPy BVLS and a permutation check. The diagnostic tests include direct hypothesis enumeration, exact subset design, noisy observations and an intentionally ambiguous midpoint.

## 3. Rebuild the complete study

Use Git and a fresh Python 3.10 virtual environment on Linux with Mesa EGL. Depending on your distribution, installing upstream's input device dependencies may require a compiler and Linux input headers. Allow a few gigabytes for the checkout, packages, temporary clone and model assets.

```sh
mkdir -p runs
git init -q runs/source
git -C runs/source remote add origin https://github.com/ARISE-Initiative/robosuite.git
git -C runs/source fetch --depth=1 origin 5ce6643f3092639d08f7b0f90ed1c6a84f50552c
git -C runs/source switch --detach FETCH_HEAD
python -m pip install -r requirements.txt -e runs/source
export MUJOCO_GL=egl PYOPENGL_PLATFORM=egl NUMBA_DISABLE_JIT=1
python reproduce.py --repo runs/source --out runs/check-01
python verify.py runs/check-01
```

`reproduce.py` requires the pinned commit in a trusted local clone and a **new** output path. It makes a temporary clone, records the baseline, checks and applies the exported patch, runs the seven focused upstream tests, then starts a fresh Python process for the correction. It also checks the guarded step on the patched simulation. It leaves the supplied checkout unchanged. Git may warn that it cannot use its local copy shortcut with a shallow repository. The usual Git transfer still works. MuJoCo 3.9.0 on Python 3.12 was also exercised with NumPy 1.26.4 and SciPy 1.17.1.

The diagnostic is deliberately constructed from paired queries to a resettable software model. A separate solver instance has only its extra torso cap disabled. The global cap remains. The estimator reads the two returned position vectors and the starting positions. The reference comparison for the IK solver additionally uses its measured task twist. See the [data dictionary](data/README.md).

## 4. Inspect or test the upstream patch alone

Follow the [patch instructions](patches/README.md) in a disposable checkout. For the full upstream suite, install upstream's optional test dependencies, including `gymnasium`, `h5py`, `hidapi`, `usd-core` and `mink==0.0.5`. Run `python -m pytest` from the robosuite root. Upstream's CI omits the optional external robot model package. Rendering and large robot combinations can take substantially longer than the focused tests.

## 5. Interpret failures

- A missing hash or a source checksum mismatch can mean the wrong robosuite revision or import path was used.
- A `ValueError` for a controlled ball or free joint is intentional. The scalar solver cannot directly integrate a quaternion as one coordinate.
- Check the primary [version record](data/after/versions.json) before comparing exact floating point values. Expect small differences in dynamics across versions. Avoid relying on exact equality of simulated velocities.
- If you only need to inspect the evidence, the committed tables and standard-library verifier are enough.

## 6. Inspect the motion between controller updates

The 20 Hz rollout records 40 commands. The [physics logger](lab/physics.py) wraps the local simulator step for the duration of the experiment. It copies positions and reads the torso velocity after each of 1,000 integrations. A scratch model state provides the two hand positions. The standard-library audit cross-checks the 20 Hz values and the integrated torso displacement.

For the [comparison video](figures/tiago-replay.mp4), start in the same headless environment as the full study. Install FFmpeg with H.264 support and the Open Sans TrueType fonts. The example font directory is the Debian location under `/usr/share/fonts/truetype/open-sans`. Choose a new directory for frames and a new output filename.

```sh
python -m lab.movie --frames runs/film --out runs/replay.mp4
```

The camera views come directly from the full recorded MuJoCo positions. The renderer checks both grip sites against the saved RMS error. The movie uses every fourth physics step, playing at one-fifth speed with introductory and concluding holds. The curves include the intervening steps. The additional views at 50 and 710 ms let a viewer inspect the exact peaks.

## 7. Repeat the coupled group study

Start with the supplied outputs. With NumPy installed, the first command identifies a deliberately misplaced group in a recorded GR1 experiment, after one lost and one corrupted response. The second audits every placement against a separate implementation of group rescaling and performs 119,400 perturbation checks. It can take several minutes.

```sh
python group_example.py
python audit_groups.py
```

To regenerate everything from a fresh robosuite checkout, follow step 3 and add `--groups`. Choose a new output folder. The grouped experiment runs 39,800 additional limiter-enabled solver calls on two models. It takes considerably longer than the main experiment. The audit is run automatically, or can be repeated as shown.

```sh
python reproduce.py --repo runs/source --out runs/with-groups --groups
python audit_groups.py --data runs/with-groups --groups runs/with-groups/groups
```

Run `python -m lab.group_view --out runs/gr1-views` in the simulator environment for two GR1 images. The figures show a static model, with the first probe's hand goals in orange and grip sites in cyan. To use a new design, pass `--design runs/with-groups/groups/before/gr1.json`.

The [derivation](GROUPS.md) and [data dictionary](data/README.md) specify the symbol definitions and assumptions. None of these experiments require access to a physical robot.

## 8. Identify a group without a reference solver

Work through the [assumptions and exact boundaries](NO_REFERENCE.md) first. These commands need only NumPy. The first two read small self-contained JSON examples. The third tests the two TIAGo logs including the explicit ambiguity at 91 bad rows. The last recomputes 9,950 clean and 119,400 perturbed decisions from the grouped records. Allow several minutes.

```sh
python inspect_log.py
python inspect_log.py data/membership/after-case-524.json
python audit_commands.py
python audit_membership.py
```

The 398-command collection is separate from the paired experiments. With the software and pinned source from step 3, the following command rebuilds both traces using the configured limits throughout. Use a new output path. The flag `--logs-only` excludes `--groups`. The audit reads the calibrated robot metadata already supplied in `data/before/model.json` and `data/after/model.json`.

```sh
python reproduce.py --repo runs/source --out runs/capped --logs-only
python audit_commands.py --commands runs/capped
```

To use freshly rebuilt group data from step 7 for the second audit, run `python audit_membership.py --groups runs/with-groups/groups`. To generate a new copy of the two examples and summary, add `--out runs/decisions --write-summary`. Keep these separate from the checked-in measurements.

## 9. Rebuild the illustrations and offline lesson

The following plotting commands regenerate PNG and PDF figures in `figures/` using the committed tables. Run in a disposable copy to preserve the supplied images. Use the step 3 environment and Open Sans fonts. The renderer places stills in a fresh directory. Step 6 provides the additional views needed to make the interactive HTML, including the two peak frames.

```sh
python -m lab.figures
python -m lab.group_figures
python -m lab.log_figures
python -m lab.render --out runs/stills
python -m lab.explorer --frames runs/film --out runs/explorer.html
```

Open `runs/explorer.html` locally in a current browser with JavaScript enabled. All simulation data and pictures are embedded in the file. No web server is required. The included [browser consistency check](lab/check_lesson.cjs) reads the lesson distributed at the root of the study directory. Run `node lab/check_lesson.cjs` with a current Node.js installation. It checks the GR1 classifications, the ambiguous cases and both TIAGo limit identifications across the corruption budgets.

See the [typesetting instructions](report/README.md) for the report, slide deck and speaking notes. [Validation results](VALIDATION.md) separate the checks of upstream code from checks of this study.

## 10. Check all 398 trajectories and the speed bounds

From the study directory, the first command uses only Python's standard library. It streams the supplied motion and policy logs, matches every case to its one-step experiment, checks all 398,000 integrations, and verifies the summaries. The second uses NumPy to reconstruct extremal velocity histories for the illustrated reach. The third runs the independent linear-programming comparisons with SciPy.

```sh
python audit_motion.py
python inspect_peak.py
python -m pytest -q tests/test_peak_bounds.py tests/test_tracking.py
```

To rebuild the full trajectory collection, use the trusted pinned robosuite repository, software environment and system dependencies from step 3. Choose a new path. One worker per revision is the default. The original capture used two per revision, four in total. Allow time for 398 complete simulations and enough space for two temporary source checkouts. Parallel workers use separate simulation states.

```sh
python replay_motion.py --repo runs/source --out runs/feedback --workers 2
python audit_motion.py --data runs/feedback
```

The runner uses a fresh directory per source version and a temporary directory for individual trials. It creates the combined compressed files and JSON records at the destination. The collection checks the primary 20 cm reach against the reference physics trace, so use the pinned primary MuJoCo version. This consistency check is deliberately sensitive to dynamics differences.

## 11. Rebuild the tracking viewer

Use the step 3 packages for plots. The viewer builder uses the Python standard library. Use a disposable copy for the plots, which regenerate images in `figures/`. The Node.js check uses the supplied `tracking.html` at the study root. It reads every plotted speed and error value and checks the rounding against the compressed data. It needs Node.js 18 or later.

```sh
python -m lab.tracking_figures
python -m lab.tracking_web --out runs/tracking.html
node lab/check_tracking.cjs
```

The `runs` folder must exist for the example destination. To test the rebuilt HTML directly, generate it with the default output name `python -m lab.tracking_web` in a disposable copy, followed by `node lab/check_tracking.cjs`. For freshly simulated tables add `--data runs/feedback` to the two Python commands. The Node.js check always uses `data/motion/`. See the [motion study](MOTION.md) and [peak proof](PEAKS.md) for interpretation and limitations.

## 12. Check rounded logs

Use Python 3.10 or later. The first commands need no additional packages or network access. They reproduce the corrected lift example from the rounded file, then test the full collection against all 398 high-rate records. Running the full audit can take several minutes.

```sh
python rounded_peak.py data/rounding/lift.csv --dt 0.002 --steps 25 --position-error 0.5 --rate-error 0.5
python audit_rounding.py --all
python -m lab.long_log
```

The first command should require a missed peak. Its critical radius is 37/16 mm. At `--position-error 2.3125` an alternative exists. Add `--json` for a threshold witness. The synthetic long log uses 72,001 observations and checks each optimal height against the analytic triangular wave. It represents one hour of telemetry at 20 Hz. Its critical radius is 7.5 mm. Reported CPU time depends on the machine.

To regenerate the three data files in a new directory, run `python audit_rounding.py --write runs/rounded-check`. The source is the 20 Hz policy logs in `data/motion/`. High-rate trajectories are used only to check the calculation. See [the derivation](ROUNDING.md) and [the result columns](data/README.md#rounded-velocity-logs).

For independent optimization and rendering use the pinned packages from section 3. The lift check has a separate signed velocity variable for every one of 1,001 ticks. The figure command regenerates files in `figures/`, so work in a disposable copy.

```sh
python -m pytest -q tests/test_rounded_peak.py
python -m lab.check_rounding_lp
python -m lab.rounding_figure
```

To recreate the offline lesson, run the following commands in a disposable copy. Only the Python standard library is needed to build it. The checker uses Node.js 18 or later. It checks all 2,786 boundary values and intervals, reconstructs each alternative trajectory, and validates all 114,226 CSV rows available for download.

```sh
python -m lab.rounding_web
node lab/check_rounding.cjs
```

Open [rounding.html](rounding.html) locally in a browser and select **Save the 41-row CSV**. The example command updates to match the selected file, clock and error radii. Use a different location for each download if the browser renames repeated files. The displayed measurements and calculations run entirely in the browser.
