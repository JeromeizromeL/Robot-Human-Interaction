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
