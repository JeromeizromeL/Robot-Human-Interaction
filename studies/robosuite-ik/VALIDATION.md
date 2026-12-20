# Validation record

**Jerome Johny** · 20 December 2026 · [Study](README.md) · [Reproduction instructions](REPRODUCE.md)

These are local results on Linux x86-64. Upstream acceptance, independent replication and physical deployment each require separate evidence.

## Which code was compared?

| Revision | Identifier |
| --- | --- |
| robosuite base | [`5ce6643f3092639d08f7b0f90ed1c6a84f50552c`](https://github.com/ARISE-Initiative/robosuite/commit/5ce6643f3092639d08f7b0f90ed1c6a84f50552c) |
| Proposed commit, based directly on that revision | [`90a0923ffd5a9bc172a5dc780305d32d8ae4a242`](patches/robosuite-ik.patch) |
| Original IK source SHA-256 | `06c1fc872cebdf63cd27f1053be19e4b25b069a761865cbbf4859c757bf43c68` |
| Corrected IK source SHA-256 | `ce762383d2b86859925c951d502068bdf6a1a2db40474375744f580ccc2d29bf` |

The [patch](patches/README.md) changes `robosuite/utils/ik_utils.py` and adds `tests/test_controllers/test_ik_utils.py`. It contains 93 insertions and 13 deletions. This portfolio repository has its own history. The proposed fix is a direct child of the upstream base. The proposed commit ID is embedded in the patch header.

## Test suites

Each full run used `python -m pytest` in a separate upstream checkout. The primary environment used Python 3.10.22, NumPy 1.26.4, MuJoCo 3.3.7, SciPy 1.15.3 and pytest 8.4.2. The logs below replace the absolute checkout prefix with a single dot.

| Run | Collected | Passed | Failed | Skipped | Elapsed |
| --- | ---: | ---: | ---: | ---: | ---: |
| [Original](data/validation/upstream-original.txt) | 322 | 261 | 0 | 61 | 3 h 21 min 13 s |
| [With patch](data/validation/upstream-corrected.txt) | 329 | 268 | 0 | 61 | 3 h 27 min 21 s |

The original run logged a deprecation warning for an escape sequence in the upstream logo. The change leaves the logo untouched. The skipped cases in both logs occur in the upstream composite controller, robot combination and renderer tests. The counts exclude those skips. The elapsed times are included for planning and offer no performance comparison.

**Why did the original suite pass?** It lacked the new regression file. Placing those seven cases against the unmodified implementation separately produced **six failures and one pass**. One parameterization puts the torso at a matching index by coincidence. Two misordered or partial selections expose the limit bug. Two more cases exercise a preceding uncontrolled free or ball joint. The last two require a clear exception for a controlled joint with multiple coordinates.

| Focused checks after correction | NumPy | MuJoCo | Result |
| --- | --- | --- | --- |
| Python 3.10.22 | 1.26.4 | 3.3.7 | 7 / 7 |
| Python 3.12.14 | 1.26.4 | 3.9.0 | 7 / 7 |
| Python 3.12.14, JIT enabled | 2.2.6 | 3.3.0 | 7 / 7 |

**Smallest reproducer.** In an environment importing the appropriate robosuite checkout, run `python patches/reproduce_limit.py` from the study directory. It uses three translation axes, two of which are controlled. The original produces `[0.6, 0.2]` m/s and fails the assertion. The patch produces `[0.2, 0.8]` m/s and passes. These rates follow directly from the orthogonal Jacobian, displacement, damping and integration interval in [the script](patches/reproduce_limit.py).

## Independent checks within this study

- **Kinematics.** A central-difference Jacobian and rectangular least-squares calculation check the solver in the same task frame. Across five layouts and all 720 orders per layout, discrepancies fall from 3,504 to zero. [Measurement definitions](data/README.md).
- **Simulated motion.** A 500 Hz trace cross-checks 20 Hz controller samples. The two-second trial exposes a cost. After correction the RMS hand error crosses below 25 mm at 0.856 s, compared with 0.506 s originally. The lower peak speed and slower approach are both relevant. [Recorded motion](data/after/physics.csv).
- **Fresh replay.** A separate virtual environment and clean GitHub clone at [the grouped-experiment revision](https://github.com/JeromeizromeL/Robot-Human-Interaction/commit/d228a66b095e013e7b3752cb3d9e9baadcedad7c) reproduced the main before/after tables, guard, summaries and grouped measurements byte for byte. The all-limits-on experiment was regenerated separately and compared to [the command logs](data/commands/). Changing MuJoCo version can change numerical motion. [Second engine results](data/mujoco-3.9.0/).
- **Separate study tests.** The 70 tests in [this directory](tests/) include exhaustive oracles on small instances, permutation and unit changes, bounded solves against SciPy and explicit ambiguity examples. These checks are separate from the seven in the patch.
- **Two diagnostics.** The [paired](GROUPS.md) and [known-size](NO_REFERENCE.md) approaches reuse the same set of 39,800 capped group responses. Each evaluation runs 9,950 clean and 119,400 damaged decisions. The two damage schemes differ. These checks are deterministic stress tests.
- **Closed-loop reaches.** The [tracking audit](audit_motion.py) checks every two-second trajectory against the matching first command, all integration increments and the 20 Hz samples. Each side contributes 7,960 commands and 199,199 physics readings including 199 resets. The original 20 cm lift is checked again at every timestamp.
- **Speed bounds.** [Independent tests](tests/test_peak_bounds.py) compare lower and upper speed bounds and witnesses against 896 linear programs over 64 seeded instances. On the two observed lift traces, the measured velocities serve as a separate consistency check. The assumed 0.04 m/s increment limit is retrospective for that example.
- **Tracking viewer.** The [viewer audit](lab/check_tracking.cjs) checked all 796,796 embedded values against the motion tables. The largest rounding differences were below 0.000025 m for hand error and 0.000025 m/s for speed. Chromium tests covered all 199 selections and layouts at 320, 390, 830 and 1,400 pixels.
- **Rounded logs.** The [exact test](rounded_peak.py) and its quadratic reference matched on 2,786 rounded records, including the optimal sample and window. The [audit](audit_rounding.py) checked the alternative at each boundary and the simulated motion in every box. There were no false certificates relative to the high-rate traces. With 1 mm position and 1 mm/s rate increments the full calculation proved a missed peak on 179 corrected traces, the individual-gap comparison on zero. The original logs yielded 19 and eight respectively. These results describe synthetic rounding.
- **Optimization cross-check.** The [small tests](tests/test_rounded_peak.py) used 336 signed linear programs on 48 logs. For the lift the [separate check](lab/check_rounding_lp.py) solved 82 programs with 1,001 velocity variables each. Forty sign choices were infeasible. All 42 feasible costs agreed within 0.0000001 mm. A [one-hour synthetic example](lab/long_log.py) reproduced a 7.5 mm boundary and all 72,001 optimal heights.
- **Rounded-log viewer.** The [Node.js audit](lab/check_rounding.cjs) matched all 2,786 thresholds, reconstructed histories at the computed radii and checked all 114,226 CSV data rows available for export. Chromium tests at 320, 390, 835 and 1,370 pixels exercised the boundary, original and corrected settings, CSV downloads and a round trip through the Python checker.
- **Interactive lesson.** The [Node.js audit](lab/check_lesson.cjs) agrees with 59,520 GR1 identifications, 19,840 intentionally ambiguous decisions, ten TIAGo candidate sets and 400 budget checks. The offline HTML was also exercised in Chromium at widths 320, 390, 768 and 1,440 pixels.

## What remains open?

The evidence is limited to the selected code, simulated models, targets and mathematical assumptions. An upstream reviewer can independently run the two-slider assertion and seven regression cases. Extending the diagnosis to uncertain starting positions, additional controllers and actual robot logs would require new data. No hardware safety, novelty or field failure rate is inferred here.

Project direction by Jerome Johny. OpenAI Codex assisted with source inspection, software, experiments and documentation. See the [report](report/jerome-johny-robosuite-ik.pdf) for full attribution and references.
