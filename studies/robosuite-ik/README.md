# Which joint did the robot limit?

**Jerome Johny** · Robot control and physical AI · A reproducible study of [robosuite](https://github.com/ARISE-Initiative/robosuite)

[**One-page brief**](report/jerome-johny-ik-brief.pdf) · [**Read the illustrated report**](report/jerome-johny-robosuite-ik.pdf) · [**Watch the motion**](https://github.com/JeromeizromeL/Robot-Human-Interaction/raw/refs/heads/main/studies/robosuite-ik/figures/tiago-replay.mp4) · [**Download the interactive lesson**](https://github.com/JeromeizromeL/Robot-Human-Interaction/raw/refs/heads/main/studies/robosuite-ik/explorer.html)

A simulated TIAGo reaches for a target with both hands. Its torso is joint **3** in MuJoCo and entry **0** in the inverse kinematics controller. In the original code, entry **3** receives the torso speed limit. That entry belongs to the first joint of the right arm.

In a 20 cm upward reach, the whole-body solver requested **1.414 m/s** at the torso despite a **0.200 m/s** setting. The [proposed patch](patches/README.md) restores the intended command limit. These are rates inside a simulator. Hardware behavior requires separate measurements.

![Simulated TIAGo at reset. Orange points mark the requested two-hand lift, 20 centimetres above the cyan gripper sites.](figures/tiago-reset.jpg)

*The test uses robosuite's supplied `default_tiago_whole_body_ik.json`. TIAGo normally selects another controller. The same target can be reached by sliding the torso alone.*

## Learn it and explain it

- **For a quick explanation**, start with report pages 2–5. Page 24 gives a 90-second explanation. For a longer talk, use the [12 slides](report/jerome-johny-ik-talk.pdf) with [speaker notes](report/jerome-johny-ik-notes.pdf).
- **For a demonstration**, save [explorer.html](explorer.html) with GitHub's **Download raw file** button and open the saved file locally in a browser. Change the hand target, replay the motion, remove an observation, and see when two different answers become possible. The lesson works offline.
- **For a different goal**, save [the 199-target viewer](https://github.com/JeromeizromeL/Robot-Human-Interaction/raw/refs/heads/main/studies/robosuite-ik/tracking.html) locally. Choose a target, click either chart to set the time, and compare the 20 Hz dots with the 500 Hz trace.
- **For a measurement exercise**, save [the rounded-log lesson](https://github.com/JeromeizromeL/Robot-Human-Interaction/raw/refs/heads/main/studies/robosuite-ik/rounding.html). Adjust the error radius, inspect the alternative motion and export any 41-row example for the Python checker.
- **For code review**, run the [minimal reproducer](patches/reproduce_limit.py), inspect the [two-file patch](patches/robosuite-ik.patch) and compare the [test logs](VALIDATION.md).

## Run a small example

With Python 3.10 or newer and NumPy, run the example from this directory.

```sh
python -m pip install numpy
python example.py
```

Start with two sliding joints at 10 and 20 cm. With the special limiter disabled in the example, the requested positions are 16 and 28 cm. A 2 cm step limit on the first joint should give **12 and 28**. If the returned positions are **16 and 22**, the limit went to the second joint. The numerical example locates the fault and solves the corrected command.

## Inspect the results

Run `python verify.py` with the standard library to recheck the saved evidence. [Read the measurement guide](data/README.md) for the units, thresholds and two independent simulation environments. The default data include both the original and corrected code. Only the [focused patch](patches/robosuite-ik.patch) is intended for upstream.

| Check | Original | Corrected |
| --- | ---: | ---: |
| Deliberate scene and order variations differing from reference | 3,504 / 3,600 | 0 / 3,600 |
| Initial TIAGo torso request above the setting | 179 / 199 | 0 / 199 |
| Right-arm rate differing from the reference | 118 / 199 | 0 / 199 |
| Over-limit torso requests across all 199 two-second reaches | 2,035 / 7,960 | 0 / 7,960 |
| Peak simulated torso speed at 500 Hz in a 20 cm upward reach | 0.525 m/s | 0.084 m/s |

These are designed tests, so they do not estimate the rate of failures in real use. The patch can increase one-step tracking error. The separate bounded solver and four-error check explore that trade-off. [Reproduce the study](REPRODUCE.md).

![Two-second hand tracking and torso motion measured in simulation for the original and corrected solver.](figures/rollout.png)

*The corrected trajectory was slower to approach the target. The RMS distance of the hands from their goals first fell below 25 mm at 0.856 s, compared with 0.506 s originally. The curve shows why a single final error is insufficient.*

Across 199 pairs, peak simulated torso speed fell in 184, tied in nine and rose in six. In 117 of the 199 pairs it fell while the two-second RMS hand error increased. [Inspect the six higher peaks](MOTION.md#inspect-the-six-higher-peaks) for cases where a lower command limit alone cannot predict motion.

## A rate sample can miss the peak

Across the corrected 20 cm reach, a controller log sampled at 20 Hz reports a peak of **0.07203 m/s**. Combining its signed velocities with the recorded positions proves that the missing simulation steps must have reached at least **0.07920 m/s**. The 500 Hz recording shows **0.08414 m/s**. The [derivation](PEAKS.md) gives sharp bounds under the stated discrete assumptions. Run `python inspect_peak.py` to reconstruct the example.

The [full tracking experiment](MOTION.md) holds each of the 199 hand targets for two seconds per version. Its [interactive viewer](tracking.html) includes the two measurements in every trial, alongside the error at each hand pair and the last 100 ms test.

## What if the measurements are rounded?

Take the corrected lift. The first 750 ms show a 59 mm rise after rounding. Even with 0.5 mm error per reading the lift rose by at least 58 mm. If the sampled peak really were the maximum, the largest rate allowed by the rounded log would give at most 54.375 mm. **Something moved faster between readings.**

[Try the 41-row CSV](data/rounding/lift.csv) with Python 3.10 or newer. The [proof](ROUNDING.md) gives an exact threshold and a way to compute it in $O(N\log N)$ arithmetic operations for $N$ samples.

```sh
python rounded_peak.py data/rounding/lift.csv --dt 0.002 --steps 25 --position-error 0.5 --rate-error 0.5
```

Across 199 corrected reaches rounded to 1 mm and 1 mm/s, the individual 50 ms checks could not establish a missed peak in any run. Enforcing consistent heights across the full record proved a miss in 179 of 199. The high-rate records reveal one in all 199. This count measures what the log can establish. Its numerical match to the first-command count above is coincidental.

![The corrected 20 cm lift exceeds the combined rounding allowance. A separate comparison shows which missed peaks can be proved from local gaps and from the full log.](figures/rounding.png)

## Find a shared limit with missing or corrupted observations

[Read the derivation](GROUPS.md) or run `python group_example.py` to find three grouped joints on a simulated GR1. Four deliberately chosen hand targets allow one missing answer and one arbitrary bad answer under the stated noise bound. The [audit](audit_groups.py) checks all 4,960 possible groups of three from 32 joints. The original GR1 order already works. Deliberately changing the order exposes the issue.

## What if you only have commands?

The [second diagnostic](NO_REFERENCE.md) starts with a known group size. It returns an answer only when the observations admit one group. With both limits left active, 199 targets from one starting posture still leave three plausible TIAGo joints. Repeating the targets with the head turned leaves one.

![Candidate groups shrink to right arm 1 in the original and the lift in the corrected controller.](figures/candidates.png)

Run `python inspect_log.py` for a damaged GR1 example. Use `python audit_commands.py` to verify a sharp boundary for the recorded TIAGo requests. At a hypothetical 0.4% measurement allowance, 90 arbitrary rows among 398 can be tolerated under the interval model. A [constructed log](audit_commands.py) admits a rival explanation at 91.

## Software

| File | Role |
| --- | --- |
| [Portable patch and seven regression tests](patches/README.md) | Apply a focused correction to robosuite at the pinned revision. |
| [Limit identification](limit_probe.py) | Predict possible limiter locations from position outputs and choose diagnostic probes. |
| [Known-size inference](membership.py) | Return the two best distinct explanations and the exact interval of error tolerances permitting unique identification. |
| [Bounded inverse kinematics](bounded_ik.py) | Solve a local damped least-squares problem with position and velocity bounds. Report stationarity and an objective-gap bound. |
| [Peak inference](peak_bounds.py) | Construct the smallest and largest possible hidden peak consistent with a discrete log and an optional velocity increment bound. |
| [Rounded-log checker](rounded_peak.py) | Find the exact height tolerance that admits an alternative without a hidden speed peak. Includes CSV input, a constructed history and a [worked example](ROUNDING.md). |
| [Trajectory audit](audit_motion.py) | Check all 398 trajectories, match controller samples and compare each pair of reaches. |
| [Independent tests](tests/) | Check the estimators against exhaustive search and the bounded solver against SciPy and face enumeration. |

```sh
python -m pip install scipy pytest
python -m pytest -q tests
```

Only the patch is intended for robosuite. The diagnostic and optimization experiments are separate tools for simulation. Never disable a physical safety mechanism to reproduce an experiment.

## Credit and scope

Jerome Johny commissioned and directed this project. OpenAI Codex assisted with investigation, implementation, experiments and writing. The underlying simulator and robot models are the work of the robosuite and MuJoCo contributors. See [Zhu et al.](https://arxiv.org/abs/2009.12293), [Todorov et al.](https://doi.org/10.1109/IROS.2012.6386109) and the [original code](https://github.com/ARISE-Initiative/robosuite/blob/5ce6643f3092639d08f7b0f90ed1c6a84f50552c/robosuite/utils/ik_utils.py). This directory is an independent contribution. It makes no claim of upstream acceptance or hardware certification.

Use [CITATION.cff](CITATION.cff) with the specific Git revision when citing the study. The [MIT license](LICENSE) applies to the original study code in this directory. The patch includes code under the [upstream notices](patches/LICENSE-robosuite.txt).
