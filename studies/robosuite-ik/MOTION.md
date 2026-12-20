# Following 199 hand targets through closed-loop motion

**Jerome Johny** · [Interactive viewer](tracking.html) · [Summary](data/motion/summary.json) · [All trials](data/motion/trials.json) · [Reproduction](REPRODUCE.md)

When a controller applies a rate limit to the wrong joint, a small test can reveal the indexing error. A different experiment is needed to measure the effect on motion. This extension holds a target for two seconds while the controller reacts to what the simulated robot actually did. It tests the original and corrected robosuite implementations on the same 199 targets.

To explore a particular reach, use GitHub's **Download raw file** button on [tracking.html](tracking.html). Open the saved file locally. The **Original peak** and **Corrected peak** buttons move the cursor to the measured maxima. Hide the 20 Hz dots to see the faster trace. All 398 trajectories work offline.

## How the comparison works

- **Target library.** Use the same 71 vertical offsets and 128 seeded hand pose pairs as the [initial study](data/README.md). Both hands move together in the vertical tests. The varied targets are the two gripper poses computed from bounded changes in torso height and arm angles. A kinematic witness establishes reachability in the joint ranges. Contact, balance and successful grasp are outside this test.
- **Starts.** TIAGo in robosuite Lift with `default_tiago_whole_body_ik.json`, initialization noise disabled and seed 42. A reset precedes every reach. The collector restores the original simulation time, positions and velocities. The first torso rate and target must agree with the existing one-step record for that target.
- **Motion.** Each two-second reach contains 40 feedback commands and 1,000 physics updates. The target remains constant. Each command uses the latest simulated state. The IK position step uses a 0.10 s integration interval. The controller period is 0.05 s and the physical simulation step is 0.002 s. These three times serve different purposes.
- **Matched comparison.** The versions differ by the [proposed upstream patch](patches/robosuite-ik.patch). There is no learned policy, replacement optimizer or diagnostic intervention in these trajectories. The test sets are deliberately constructed and correlated.
- **Measurement.** For two Euclidean hand distances $d_L,d_R$, the position error at an instant is $\sqrt{(d_L^2+d_R^2)/2}$. The two-second RMS combines all 1,001 instants including reset. The last 100 ms criterion checks all 51 samples from 1.900 through 2.000 s. The 25 mm threshold is a descriptive choice for this reach experiment. Orientation is tracked separately. Floating-point comparisons of rates and changes use a tolerance of $10^{-10}$ in each metric's SI units.

## The first 71 pairs

![Peak torso speed and hand tracking RMS over vertical offsets from minus 100 to plus 250 millimetres.](figures/vertical-tracking.png)

In the vertical subset, the original solver exceeded its 0.2 m/s torso setting on **785 of 2,840** commands, compared with **zero** for the corrected solver. Peak torso speed decreased in 63 of 71 pairs. In eight it tied. In 61 of those pairs, lower peak speed coincided with higher two-second hand RMS. The controller's job is to respect the configured command limit. How closely the hands follow is another question.

A trajectory can enter an error band briefly. Before correction 64 of these reaches passed below 25 mm at least once, and 57 stayed there for the final 100 ms. After correction both counts were 57. The [viewer](tracking.html) lets you compare a threshold crossing and the final hold for each individual pair.

## Beyond vertical targets

![Each point compares the same seeded target with both solvers. The diagonal marks equality.](figures/tracking-pairs.png)

Each of the 128 paired poses has the original value on the horizontal axis and the corrected value on the vertical axis. A point below the dashed diagonal means the measured value fell. A lower RMS distance indicates closer hand tracking. A lower peak speed alone cannot tell us whether the reach accomplished the intended task.

## Results across all 199 pairs

| Measured quantity | Original | Corrected |
| --- | ---: | ---: |
| Torso IK requests above the configured rate | 2,035 / 7,960 | 0 / 7,960 |
| Reaches with at least one over-limit request | 180 / 199 | 0 / 199 |
| Median of the peak simulated speeds | 0.30882 m/s | 0.08440 m/s |
| Maximum simulated torso speed | 0.63310 m/s | 0.08725 m/s |
| Median two-second tracking RMS | 66.31 mm | 68.81 mm |
| Median final hand position error | 19.51 mm | 14.78 mm |
| Median final orientation error | 0.03203 rad | 0.00843 rad |
| Entered the 25 mm position band at least once | 137 | 153 |
| Inside the band throughout the final 100 ms | 115 | 132 |

**Why 180 here and 179 earlier?** The one-step experiment asks about the first update. The present comparison checks all 40. One more original trajectory began inside the rate setting and exceeded it later. The corrected solver remained within its setting throughout the full collection.

The corrected peak speed was lower in **184** pairs, tied within tolerance in **nine** and higher in **six**. Two-second RMS improved in 73 pairs, tied in eight and increased in 118. In 117 pairs a lower peak coincided with higher two-second RMS. The median paired RMS change was +2.34 mm. That statistic uses one difference per target. Taking the difference between two independently calculated medians answers another question.

## Inspect the six higher peaks

Both the goals and the feedback change the next velocity. Removing an unintended arm constraint can change the trajectory, even when a torso command on the original path stayed within its setting. Use the viewer to select any of these cases. The user-facing pose numbers start at 1 and the CSV case numbers start at 0.

| Viewer selection | CSV case | Original peak (m/s) | Corrected peak (m/s) | Original RMS (mm) | Corrected RMS (mm) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Varied pose 16 | 15 | 0.07812 | 0.07831 | 59.37 | 57.20 |
| Varied pose 21 | 20 | 0.02993 | 0.08378 | 204.44 | 130.28 |
| Varied pose 47 | 46 | 0.02876 | 0.03563 | 87.36 | 74.27 |
| Varied pose 50 | 49 | 0.02302 | 0.05337 | 218.18 | 119.20 |
| Varied pose 74 | 73 | 0.05456 | 0.05489 | 27.64 | 21.57 |
| Varied pose 103 | 102 | 0.03252 | 0.03256 | 33.53 | 33.60 |

The largest increase occurred in **Varied pose 21**. The peak torso *command* rose from 0.07853 to 0.20000 m/s. Peak *simulated speed* rose from 0.02993 to 0.08378 m/s. Two-second RMS improved by about 74 mm. This example rules out a blanket claim that enforcing this limit slows every trajectory. The desired invariant is that the selected joint receives the configured rate limit.

## Can the low-rate logs flag unseen peaks?

The 20 Hz records understate the 500 Hz peak in 194 original and all 199 corrected reaches. In 102 original and 199 corrected traces, displacement plus the signed endpoint velocities already prove the peak had to exceed the sampled value. These numbers rely on the [discrete integration rule and proof](PEAKS.md). They require no assumed bound on changes of velocity.

The 0.200 m/s number can also serve as a reference line when plotting motion. Of the original traces, sampled velocities cross that line in 123, adding the displacement bound proves a crossing in 126, and the full simulation shows a crossing in 132. All three counts are zero after correction. The controller setting governs its IK request. A crossing in motion is a separate measurement and does not establish a safety violation.

## Inspect the evidence

- [Raw records and units](data/README.md) · [Aggregates](data/motion/summary.json) · [Per-trial indices and values](data/motion/trials.json)
- [Collector](lab/trajectories.py) · [Replay driver](replay_motion.py) · [Audit](audit_motion.py) · [Tests](tests/test_tracking.py) · [Reproduction instructions](REPRODUCE.md)
- [Upstream IK implementation](https://github.com/ARISE-Initiative/robosuite/blob/5ce6643f3092639d08f7b0f90ed1c6a84f50552c/robosuite/utils/ik_utils.py) · [Configuration](https://github.com/ARISE-Initiative/robosuite/blob/5ce6643f3092639d08f7b0f90ed1c6a84f50552c/robosuite/controllers/config/robots/default_tiago_whole_body_ik.json) · [MuJoCo computation](https://mujoco.readthedocs.io/en/3.3.7/computation/)

Jerome Johny directed this project. OpenAI Codex assisted with code, experiments, mathematical analysis and writing. The simulated robot and scene use the models distributed with robosuite.
