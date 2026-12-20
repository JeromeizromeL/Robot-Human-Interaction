# Reading the measurements

The primary data were captured with Python 3.10.22, MuJoCo 3.3.7 and NumPy 1.26.4 on Linux. **before** is robosuite at `5ce6643f3092639d08f7b0f90ed1c6a84f50552c`. **after** is the same revision with the [two-file correction](../patches/robosuite-ik.patch). Run `python verify.py` from the parent directory to recalculate the comparisons with the Python standard library. [summary.json](summary.json) holds the computed totals. All lengths use metres, angles use radians and time uses seconds unless a column says otherwise.

## Files in each side

| File | Interpretation |
| --- | --- |
| [versions.json](after/versions.json) | Interpreter, host architecture, numerical libraries and SHA-256 of the actual solver source. |
| [layouts.csv](after/layouts.csv) | 720 joint orders in each of five scenes. A permutation such as `p201345` lists which canonical joint occupies each slot. Order 0–5 denotes lift, torso yaw, shoulder, elbow, wrist and head. Each row records maximum absolute Jacobian, rate and position errors, two torso rates, a cap violation indicator and a combined mismatch flag. The threshold is 1e−6 for any of the three numerical comparisons, in their native units. This is a diagnostic tolerance across separate arrays, not a physical norm. |
| [goals.csv](after/goals.csv) | The 71 vertical cases use height change in millimetres as the case ID. The 128 pose cases use a zero-based index from NumPy seed 47521. Each starts at the same TIAGo reset state. The dynamic simulation does not advance during this sweep. |
| [model.json](after/model.json) | Named joint layout, positions, exact joint intervals, input sites, rate caps, finite-difference Jacobian, singular values, projected null-space velocity and all commands for the 200 mm lift. |
| [rollout.csv](after/rollout.csv) | A fresh 20 cm bimanual target held for 40 steps at 20 Hz. Each row pairs the rate command computed at the beginning with the end-of-step simulated position and sampled velocity. The IK integration interval is 0.1 s. The environment step is 0.05 s. |
| [physics.csv](after/physics.csv) | Initial state and 1,000 post-integration states at 500 Hz. Each tick is 0.002 s. The full MuJoCo position vector is stored in q0 through q36, with the torso at q3. Velocity is the simulated torso velocity in m/s. The two-hand error is recomputed from the saved positions. Every 25th integration step also appears in the 20 Hz command log. |
| [probes.csv](after/probes.csv) | 398 calibration probes. Rows 0–198 use the reset state. Rows 199–397 start with head angles 0.50 and −0.45. The columns `ref0`…`ref14` are position outputs with the special limiter off in an isolated simulation. `d0`…`d14` are potential changes divided by each axis's travel. Each row is a paired-query design candidate. |
| [diagnosis.json](after/diagnosis.json) | Exact starting poses, travel scales, step limits, worst-case separations, maximizing probes, observations and classifications. A budget of two or three may choose fewer probes. The one-pose optimum already reaches the ceiling. The 16 outcomes consist of one disabled control and each of 15 possible physical joints placed at slot 3. |

### Goal fields

- `torso_dq` and `right_dq` are solver rates before the final position clip. `torso_des` is the resulting position target. `reference_*` uses a central-difference Jacobian, rectangular least squares and the solver's measured task twist. This isolates joint addressing while sharing the input transformation.
- `error_m` and `error_rad` measure per-hand root mean square of the Euclidean position distance and shortest rotation distance after forward kinematics. `cost` is the local damped objective of the effective velocity following range clipping. The unweighted linear and angular components have different units. The objective is a numerical design criterion.
- `box_*` describes the experimental bounded solve, which is outside the proposed upstream change. `gap` is the maximum linearized improvement across the box. `kkt` checks stationarity and boundary signs. `ref_max_abs` compares the active-set result with SciPy BVLS.
- `torso_over` allows 1e−10 for rounding around the cap. `bound_violation` measures the largest violation of any rate or one-step joint bound for the effective command. An original step can exceed a rate cap and still land on a valid final joint position.
- The [endpoint checks](guard.csv) contain the corrected and proposed errors for each hand, the selected segment fraction, and the guarded errors. The first 199 rows match the regular sweep. The other 256 rows use 16 changed starts × 16 targets with seed 813711. Zero fraction means the corrected baseline was retained.

## Why the sampling rate matters

In the primary run, the 40 end-of-step readings give peak speeds of 0.525 and 0.072 m/s. Reading every physics step reveals a higher corrected peak of **0.084 m/s at 0.710 s**. The neighbouring controller samples at 0.700 s and 0.750 s both round to 0.072 m/s. The original peak occurred at exactly 0.050 s and appears at both rates. In the summary, the motion section describes the slower sampling, while the physics section uses the full integration trace.

On the original and corrected trajectories, the RMS hand distance first goes below 25 mm at 0.506 and 0.856 s respectively. Over the 1,001 recorded instants including reset, the time-series RMS error is 54.77 and 77.44 mm. After two seconds, the corresponding errors are 17.41 and 16.28 mm. A smaller final error alone conceals the slower approach.

## Independent environment replay

[Python 3.12.14 and MuJoCo 3.9.0](mujoco-3.9.0/summary.json) reproduced the static measurements byte for byte on the test platform. Only the version records and the two motion files changed. The second replay includes [original commands](mujoco-3.9.0/before-rollout.csv), [corrected commands](mujoco-3.9.0/after-rollout.csv), [original states](mujoco-3.9.0/before-physics.csv) and [corrected states](mujoco-3.9.0/after-physics.csv). A change of engine version can affect the motion even when kinematics agrees.

## Limits of interpretation

The layouts and probes are deliberately constructed. They are correlated observations. These figures cannot estimate a field failure rate. The target poses have kinematic witnesses inside the joint ranges. Self-collision, actuator effort, balance and real-world safety are outside the experiment. No policy was trained and no hardware was operated.

## Coupled limiter captures

[Group study](../GROUPS.md) · [Totals](groups/summary.json) · [Before](groups/before/) · [After](groups/after/)

Each side contains a design JSON and a compressed CSV for each robot. Axis numbers are zero-based, using the physical order in `names`. TIAGo has one slide measured in metres and 14 angles measured in radians. GR1 uses 32 angles. The intervals and rates use seconds. `solver_slots` identifies the intended group and `joint_ids` the positions the original code indexed in the compact rate vector. `bounds` contains lower and upper joint positions. `q` is the fixed start. `frame` records the input frame.

Each design has four `probes`. The `twist` array contains linear and angular rates for the two hand sites in world coordinates. `target` contains two position and rotation-vector goals in the specified frame. `relative_size` is the linear program's normalized size. `reference` gives the output positions without the extra limiter, and `unscaled_rates` supports a separate check of the limiter implementation. The membership estimator uses only starts, reference and test outputs, steps and scales. `visibility` is distance to each allowed interval divided by its joint travel.

To read a compressed table in Python, use `gzip.open(path, "rt", newline="", encoding="utf-8")` and `csv.DictReader`. The space-separated `slots` field lists the physical joints placed at the old numerical indices. It labels the experiment on **both** versions. The corrected code always limits the torso. `probe` runs from 0 to 3 per placement. Columns `y0` through `y14` or `y31` are the returned next positions in restored physical order. Rows contain clean simulation outputs. [The auditor](../audit_groups.py) regenerates the deterministic noise, erasures and corruptions. The records use a fixed gzip timestamp.

Use `python group_example.py` from the parent directory for one corrupted GR1 case or `python audit_groups.py` to recheck the measurements, margin, library design and all membership decisions with NumPy. The main `verify.py` command audits the original study separately.

## Commands recorded with both limits active

[Before](commands/before.csv) · [After](commands/after.csv) · [Summary and counterexample](commands/summary.json) · [Mathematics](../NO_REFERENCE.md)

The two CSV files each have 398 rows. Columns `q0` through `q14` are the starting positions and `y0` through `y14` the requested next positions in `joint_names` order from each side's `model.json`. The lift uses metres and the remaining joints use radians. `posture` is either `reset` or `turned`, with only the two head angles changed. The `case` field is vertical displacement in millimetres for `kind=vertical` and a zero-based sample number for `kind=pose`. There is no physical integration between rows.

The summary uses zero-based indices for slots and rows. For the clip-only test `eligible_slots` includes every axis whose normalized excess over the step cap stays at most 0.004. The `separated_counts` entries count rows strictly above **twice** that level, which is the threshold for worst-case distinguishability. In `boundary_example`, `projected_rows` lists exactly which rows take the alternate head command. The remaining separated rows use the true command and the rows without separation use the midpoint. The [audit](../audit_commands.py) rebuilds and classifies this matrix.

## Three retained GR1 observations

[Before case 524](membership/before-case-524.json) · [After case 524](membership/after-case-524.json) · [Decision totals](membership/summary.json)

The two files contain inputs to `inspect_log.py`. They use a known group size of three. Each starts with four limited measurements from the grouped study. The [test harness](../audit_membership.py) removes one, adds deterministic perturbations up to 0.0039 of each travel to good rows and fabricates a row that suggests a disjoint group. Inference sees no reference outputs, placement labels or target twists. The synthetic damage is an experimental assumption. The raw [grouped records](groups/) remain unmodified.

A decision's lower endpoint is the first error tolerance admitting any group. The upper endpoint is the first admitting a second, distinct group. A recorded tolerance exactly at the upper endpoint permits both. All reported errors are fractions of travel unless the label includes a percent sign.

## Feedback trajectories

[Motion study](../MOTION.md) · [Data audit](../audit_motion.py) · [Whole collection](motion/) · [Summary tables](motion/summary.json) · [Per-trial values](motion/trials.json)

Each of the 199 initial hand targets is held for two seconds. The data contain 398 independent simulation runs. Experiments share the same model, initial state and target library, so they are paired and statistically dependent. Each record has a zero-based `trial`, `kind` and `case` in the order of its side's `goals.csv`.

| Compressed file | Rows excluding header | Meaning |
| --- | ---: | --- |
| [Original controller](motion/before-policy.csv.gz) and [corrected controller](motion/after-policy.csv.gz) | 7,960 each | 40 updates per trial. `step` starts at one. `torso_command` is the solver velocity in m/s. `torso_goal` is the requested position after clipping to travel. `torso_before`, `torso_after` and `torso_qvel` are the starting height, final height and final signed velocity of each control interval. `error_m` and `error_rad` are the end-of-interval RMS hand distance and rotation error. |
| [Original motion](motion/before-motion.csv.gz) and [corrected motion](motion/after-motion.csv.gz) | 199,199 each | `tick` runs from 0 through 1,000 per trial. Multiply by 0.002 for seconds. `torso` is height in metres, `velocity` signed m/s and `error_m` RMS hand position error in metres. |

Read the files with `gzip.open(path, "rt", encoding="utf-8", newline="")` and `csv.DictReader`. The viewer uses number 1 for the first varied pose, which is `kind=pose`, `case=0` and `trial=71` in the CSV files.

The per-trial summaries include the absolute 500 Hz `peak_speed`, speed sampled at 20 Hz (`sampled_peak`), `inferred_floor` from position increments and endpoints, and `max_jump`, the largest absolute change in signed lift velocity in one 2 ms step. A peak's tick is its first maximizer. `first_below_tick` is null if the RMS hand distance never fell strictly below 25 mm. `terminal_100ms` requires 51 consecutive in-band readings ending at tick 1,000.

In the group summary, differences are corrected minus original within a pair. A median change uses these paired differences. It can differ from the difference between separately calculated medians. `forced_undercount` counts peak underestimates that the low-rate record alone proves under the checked integration rule. `peak_undercount` uses the complete record. The 0.2 m/s line for physical motion is a numerical comparison to the command setting. This study establishes no hardware speed threshold.

## Rounded velocity logs

[Study and proof](../ROUNDING.md) · [Offline lesson](../rounding.html) · [Regenerate](../REPRODUCE.md#12-check-rounded-logs)

The [example](rounding/lift.csv) records 41 samples of the corrected 200 mm lift, including reset. Tick numbers start at zero. Heights and signed rates are **mm** and **mm/s**. Samples are 25 simulation steps apart. One step takes 0.002 seconds. The [standalone checker](../rounded_peak.py) accepts this format with consistent units.

The [per-case CSV](rounding/results.csv) contains 2,786 rows. Each of 398 trajectories was rounded seven ways using the [policy logs](motion/). The [summary](rounding/summary.json) aggregates the rows per code version and increment. These are different representations of the same motion. Do not treat them as 2,786 independent robot trials.

| Column | Meaning |
| --- | --- |
| `side`, `trial` | Original (`before`) or corrected (`after`) and zero-based index into [the trial summaries](motion/trials.json). Trial 60 is the 200 mm lift. |
| `grid_um` | Nearest rounding increment for position in micrometres. The rate increment is always 1 mm/s. |
| `single_nm` | Critical error radius in nanometres using the largest allowed sampled magnitude as a ceiling, considering each 50 ms gap separately. |
| `shared_nm` | Radius in nanometres using the same ceiling and enforcing one height at each sample across all gaps. |
| `critical_nm` | Exact critical radius in nanometres, with a signed sample assigned to dominate hidden speeds. Equality admits an alternative with no missed peak. |
| `sample`, `signed_rate_um_s` | Zero-based sample index and selected signed rate in micrometres per second in the alternative. |
| `window_start`, `window_end` | The sample indices bounding a limiting interval for that choice. Multiply by 50 for milliseconds. |
| `direction` | +1 if the upper displacement bound binds, −1 for the lower. A zero radius uses 0 for the direction and both window indices. |
| `miss_proved` | 1 if `critical_nm > grid_um * 500`, else 0. The factor converts a full micrometre increment to a half-width in nanometres. |
| `actual_peak_missed` | 1 if a higher absolute speed occurred between samples in the 500 Hz trace. Used for evaluation only. |

The hypothetical history minimizes the required position radius. It can differ from the original trace even when the same sampled positions fit. The Python checker and the interactive lesson may choose different histories with that same optimal radius. The tests verify the displacement and bounds for both choices.
