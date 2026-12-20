# Which joint did the robot limit?

**Jerome Johny** · Robot control and physical AI · A reproducible study of [robosuite](https://github.com/ARISE-Initiative/robosuite)

A simulated TIAGo reaches for a target with both hands. Its torso is joint **3** in MuJoCo and entry **0** in the inverse kinematics controller. In the original code, entry **3** receives the torso speed limit. That entry belongs to the first joint of the right arm.

In a 20 cm upward reach, the whole-body solver requested **1.414 m/s** at the torso despite a **0.200 m/s** setting. The [proposed patch](patches/README.md) restores the intended command limit. These are rates inside a simulator. Hardware behavior requires separate measurements.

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
| TIAGo torso rate above the setting | 179 / 199 | 0 / 199 |
| Right-arm rate differing from the reference | 118 / 199 | 0 / 199 |
| Peak simulated torso speed at 500 Hz in a two-second reach | 0.525 m/s | 0.084 m/s |

These are designed tests, so they do not estimate the rate of failures in real use. The patch can increase one-step tracking error. The separate bounded solver and four-error check explore that trade-off. [Reproduce the study](REPRODUCE.md).

## Find a shared limit with missing or corrupted observations

[Read the derivation](GROUPS.md) or run `python group_example.py` to find three grouped joints on a simulated GR1. Four deliberately chosen hand targets allow one missing answer and one arbitrary bad answer under the stated noise bound. The [audit](audit_groups.py) checks all 4,960 possible groups of three from 32 joints. The original GR1 order already works. Deliberately changing the order exposes the issue.

## Software

| File | Role |
| --- | --- |
| [Portable patch and seven regression tests](patches/README.md) | Apply a focused correction to robosuite at the pinned revision. |
| [Limit identification](limit_probe.py) | Predict possible limiter locations from position outputs and choose diagnostic probes. |
| [Bounded inverse kinematics](bounded_ik.py) | Solve a local damped least-squares problem with position and velocity bounds. Report stationarity and an objective-gap bound. |
| [Independent tests](tests/) | Check the estimators against exhaustive search and the bounded solver against SciPy and face enumeration. |

```sh
python -m pip install scipy pytest
python -m pytest -q tests
```

Only the patch is intended for robosuite. The diagnostic and optimization experiments are separate tools for simulation. Never disable a physical safety mechanism to reproduce an experiment.

## Credit and scope

Jerome Johny commissioned and directed this project. OpenAI Codex assisted with investigation, implementation, experiments and writing. The underlying simulator and robot models are the work of the robosuite and MuJoCo contributors. See [Zhu et al.](https://arxiv.org/abs/2009.12293), [Todorov et al.](https://doi.org/10.1109/IROS.2012.6386109) and the [original code](https://github.com/ARISE-Initiative/robosuite/blob/5ce6643f3092639d08f7b0f90ed1c6a84f50552c/robosuite/utils/ik_utils.py). This directory is an independent contribution. It makes no claim of upstream acceptance or hardware certification.

The [MIT license](LICENSE) applies to the original study code in this directory. The patch includes code under the [upstream notices](patches/LICENSE-robosuite.txt).
