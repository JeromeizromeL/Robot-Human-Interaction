# Can four queries locate a shared joint limit?

**Jerome Johny** · [Visual report](report/jerome-johny-robosuite-ik.pdf) · [Python estimator](group_probe.py) · [Reproduction](REPRODUCE.md)

A robot controller can scale three waist commands together. From its returned positions alone, can we tell which three joints the controller actually grouped? Now suppose one answer disappears, a second is wrong, and all other readings contain small errors.

There is an exact answer under the assumptions below. We derived it for this study and tested it by changing joint order in two [robosuite](https://github.com/ARISE-Initiative/robosuite/tree/5ce6643f3092639d08f7b0f90ed1c6a84f50552c) models. We make no claim of scientific priority.

**Quick check.** In this directory with Python 3.10+ and NumPy, run the following commands. The short example reads one measured GR1 case. The audit checks the entire dataset.

```sh
python group_example.py
python audit_groups.py
```

![A GR1 query in MuJoCo. Orange markers show hand goals and cyan markers show grip sites.](figures/gr1-probe.jpg)

*The simulation evaluates a position command at a fixed posture. No steps are executed. This design says nothing about balance, contacts or safety on a physical robot.*

## A small example

A slider starts at 10 cm. A limit lets it move at most 2 cm per solve. A reference solver without the extra limit returns 16 cm. Members of the limited group must finish between 8 and 12 cm. The distance from 16 cm to that interval is 4 cm. If each observation has strictly less than 2 cm of error, the two explanations cannot overlap. Exactly 14 cm, with 2 cm allowed error, fits either explanation.

A group need not clip every joint independently. A fast-moving partner can cause a much slower member to scale down too. Locating a member only requires that it stays in the permitted interval and that nonmembers keep their reference output.

## Conditions for the guarantee

1. The input is a library of repeatable **software** queries. Each row starts from a known state. Every response and reference is labelled by physical joint, in the same order. The added limiter acts on the same unknown subset $S$ in all rows.
2. The reference $y^0_{ij}$ is the next-position output at probe $i$ on axis $j$ with only this extra limit removed. It can include global rate scaling and final position clipping. We obtain it from a second isolated simulation. **Never disable a limiter on hardware.**
3. The feasible start $q_{ij}$, positive permitted displacement $a_j$ and positive scale $L_j$ are known. Here $a_j=h c_j$ and $L_j$ is joint travel. Revolute and sliding coordinates have different physical units. Division by travel makes comparisons dimensionless. The coordinates are scalar, with no unwrapping across a periodic seam.
4. For $j\notin S$ the clean output equals $y^0_{ij}$. For $j\in S$ it lies in $K_{ij}=[q_{ij}-a_j,q_{ij}+a_j]$. A shared rescaling followed by clipping to feasible joint ranges satisfies this because the start is feasible. The class includes the empty set and each singleton acting by projection onto $K_{ij}$. Two intervals with a common point commute under one-dimensional clipping.
5. Up to $e$ response rows may be missing with known indices. Up to $b$ other rows may be arbitrarily corrupted. Each remaining coordinate is within $\varepsilon L_j$ of its clean value. No independence or probability model is needed. Starts and calibration are exact for the sharp bound.

If the controller redistributes effort to nonmembers, if there is no trustworthy reference, if the group changes between rows, or if measurements are actual post-dynamics positions, these assumptions may fail. With only groups of a known size, the criterion below is sufficient and can be conservative.

## Deriving a sharp bound

Compute one signal per probe and axis. A large value means the reference is far from the permitted interval.

$$
d_{ij}=\frac{\operatorname{dist}(y^0_{ij},K_{ij})}{L_j}
=\frac{\max(0,|y^0_{ij}-q_{ij}|-a_j)}{L_j}.
$$

Let $r=2b+e+1$. Take the $r$-th largest score down each column and the smallest result across columns. Use zero for a column shorter than $r$.

$$
\Delta_r=\min_j\operatorname{rthLargest}_i d_{ij}.
$$

**Claim.** Uniform exact identification of all possible groups, including the empty group, is possible if and only if $2\varepsilon<\Delta_r$. The admissible radius has a strict endpoint.

**Sufficiency.** A nonmember reading lies within $\varepsilon L_j$ of its reference. A member reading lies in $K_{ij}$ expanded by the same amount. Whenever $d_{ij}>2\varepsilon$ these sets are disjoint. Each axis has at least $2b+e+1$ such rows. Even after $e$ erasures and $b$ corruptions there are at least $b+1$ clean rows that refute the wrong choice. At most $b$ rows can refute the correct choice. Count contradictions to both possibilities, separately for each axis. No enumeration of the $2^n$ groups is needed.

**Necessity.** Take an axis attaining the minimum. Compare the empty group with a singleton projection on this axis. All other columns agree. If $2\varepsilon\ge\Delta_r$, at most $2b+e$ rows differ by more than $2\varepsilon$ in normalized units. Erase up to $e$ of those rows and split the remainder into two sets of at most $b$ each. On the first set return the empty-group prediction, on the second return the singleton prediction. Use their midpoint on every other row. The readings fit both explanations. This also covers zero margin, and proves why replacing the strict inequality by equality would be wrong.

The count $2b+e$ is the familiar error-and-erasure principle from coding theory. The extra step here is reducing a many-group comparison with a coupled actuator constraint to column order statistics. The proof also explains why the reference and singleton cases matter. See Hamming and Scott et al. below.

**Calibration uncertainty.** If the reference used by the decoder is within $\eta L_j$ of truth on every retained row, expand the nonmember band to $(\varepsilon+\eta)L_j$. Use the *measured* reference in $d_{ij}$. Then $d_{ij}>2\varepsilon+\eta$ is sufficient for a separated row. This extension is conservative. We claim sharpness only for exact calibration.

**What the software reports.** [`identify`](group_probe.py) returns `identified`, `unresolved` or `inconsistent`. A contradiction to a forced membership decision consumes a whole row from the common corruption budget. The decoder also checks the union of these rows. Outside the guarantee it may leave cases unresolved even if a more expensive joint search could decide them. An identification is about group membership under the observation model. Other faults could imitate the same outputs.

## Finding useful queries

### Selecting from an existing library

For one arbitrary bad response and one known erasure, $r=2(1)+1+1=4$. At a proposed margin $t>0$, mark a miss where $d_{ij}<t$. With four rows, none may miss any axis. With five, each column can have at most one miss. Equivalently, the five sets of missed axes must be pairwise disjoint. This gives an exact budgeted search for $r$ or $r+1$ distinct rows, for any $r$.

[`design_one_extra`](group_probe.py) searches ordered score levels. It keeps all fully covering rows and one representative of each inclusion-minimal nonempty miss set. Removing a nonempty superset cannot hurt because it never coexists with its subset in a disjoint packing. A cached backtracking search completes the packing. Computing a given design's margin or decoding its rows is linear in the number of readings. Searching for a design can take exponential time.

In the [398-row TIAGo library](data/after/probes.csv), only rows **299** and **379** cover all axes at the largest attainable margin. At least five distinct rows are therefore necessary to attain that value. The algorithm found the following five, using zero-based row numbers.

| Row | Below threshold | Count at or above threshold |
| ---: | --- | ---: |
| 277 | Left arm joint 3 | 14 |
| 291 | Left arm joint 5 | 14 |
| 299 | None | 15 |
| 309 | Head joint 1 | 14 |
| 379 | None | 15 |

Every joint receives four or five informative probes. Repeating a target is a separate design choice. With repetitions and independent row budgets, one could repeat a fully informative row four times. Repeated measurements cannot repair a shared calibration bias.

### Constructing targets at a chosen posture

We can do better than picking distinct targets from this finite library. [`lab/group_capture.py`](lab/group_capture.py) constructs **four distinct hand targets** at a single fixed posture for each robot. A separate upper bound certifies the achieved margin at that posture.

For a 12-component vector $w$ of two hand twists, let $J$ be the stacked hand Jacobian, $g$ the posture gains and $q_0$ the rest posture. The controller first computes

$$
v=Mw+c,\quad M=J^\top(JJ^\top+\lambda^2 I)^{-1},\quad c=(I-J^\dagger J)[g\odot(q_0-q)].
$$

A column of $J$ is zero for an axis outside both hand chains. Its row in $M$ is zero and, at unit posture gain and zero rest, $v_j=-q_j$. Global scaling and final position clipping can only decrease the change from a feasible start. For the set $F$ of these axes the margin obeys

$$
\Delta_r\le C=\min_{j\in F}\frac{h\max(0,|q_j|-c_{\rm lim})}{L_j}.
$$

We use $h=0.1$ s, $c_{\rm lim}=0.2$ in the axis rate unit and a global numerical cap of $4$. The head and leg starts are explicit in the [source](lab/group_capture.py). The TIAGo head yaw gives $C=0.03/2.61799\ldots$. GR1 head roll and pitch give $C=0.005/0.523599\ldots$. These bounds concern the given posture, model, gains, normalization and limits. A different start can change them.

For the remaining axes, sample a vector of signs $\sigma_j$ from trial hand twists using seed 8757. Check that enough joint travel remains in the chosen direction. For each feasible sign choice solve a linear program minimizing $z$ with the following constraints.

$$
0\le z\le1,\quad |w_i|\le z\rho_i,\quad
0.2+C L_j/h+0.001\le \sigma_j(Mw+c)_j\le 3.9.
$$

The components of $\rho$ are 1.9 m/s for translation and 4.75 rad/s for rotation. The 0.001 rate slack allows for numerical error. The upper bound avoids global rescaling. A feasible axis must have at least $h(0.2+CL_j/h+0.001)$ remaining travel in its signed direction. This condition permits some position clipping while retaining the target visibility. The program minimizes size within the chosen sign pattern. Failure of the sign search would not prove infeasibility.

Use a finite-difference Jacobian to construct the targets. For gain $G=0.95$, convert each hand twist $(u,\omega)$ to $p'=p+hu/G$ and $R'=\exp([h\omega/G]_\times)R$ in the world frame. GR1 takes a base-relative target, so the implementation checks its reset base orientation and applies the required translation. Query the real solver for each reference and verify every score. All four queries on each robot attained $C$ within $10^{-11}$ in the numerical replay. This gives a witness for the margin at the tested posture. There is no claim of globally minimum target motion or a feasible physical trajectory.

## How the experiment isolates routing

1. Build the four calibration outputs for each model, separately for the original and corrected code. Each record contains the start, bounds, physical names, hand targets, reference outputs and audit data.
2. Choose the joints occupying the original numerical slots. Put every joint in those slots once for TIAGo and every triple there once for GR1. Keep the remaining names in a fixed order and permute gains and rest values with the names.
3. Call the real whole-body solver four times per placement with the additional limiter enabled. Undo the order change on its returned positions. The decoder sees those positions and the references. It never reads the commanded rates, candidate group size or array indexing used inside the solver.
4. Run the independent group-rescaling check from the recorded unconstrained rates. Also check all 12 ordered choices of one lost and one bad row. Drop the lost row, replace the bad row with its reference and perturb all other readings in alternating signs across columns by 99% of the strict radius. Ask the decoder to allow 99.5% of that radius. Only these stress errors are synthetic.

The **usual GR1 order already maps its three waist joints correctly**. The other placements are deliberately constructed tests of order independence. The TIAGo case uses the explicit whole-body configuration and its original order already exposes a misrouting. The counts describe the test design and cannot estimate field incidence.

| Robot and code | Placements | Group differs from intended | Clean identifications | With losses, faults and noise |
| --- | ---: | ---: | ---: | ---: |
| TIAGo, original | 15 | 14 | 15 / 15 | 180 / 180 |
| TIAGo, corrected | 15 | 0 | 15 / 15 | 180 / 180 |
| GR1, original | 4,960 | 4,959 | 4,960 / 4,960 | 59,520 / 59,520 |
| GR1, corrected | 4,960 | 0 | 4,960 / 4,960 | 59,520 / 59,520 |

The distinction between **identifying** and **correcting** a bug matters. A decoder that correctly discovers the wrong three joints succeeds even when the controller fails. Across both code versions there were 39,800 limiter-enabled solver responses, 9,950 clean decisions and 119,400 stress decisions reusing the measured outputs. The GR1 tests cover every set of three out of 32 axes, with one order per set. In 4,956 of the original GR1 placements, independently clipping each axis would have predicted a different response from the coupled solver on at least one probe.

| Robot | Achieved $\Delta_4$ | Error radius as a percentage of travel |
| --- | ---: | ---: |
| TIAGo | 0.0114591559 | 0.5729578% |
| GR1 | 0.0095492966 | 0.4774648% |

The radius is rounded for display. Use the strict inequality with the unrounded values in [the summary](data/groups/summary.json). A guarantee under these assumptions does not establish robustness to unknown model changes or real sensors.

## Reproducibility and sources

- [Data definitions](data/README.md) · [Raw captures](data/groups/) · [Audit](audit_groups.py) · [Full rebuild](REPRODUCE.md) · [Small exhaustive oracles](tests/test_group_probe.py). The tests compare the radius with direct enumeration of group pairs through five axes and the design with exhaustive subset search in 192 small settings. A constructed midpoint at equality forces an unresolved answer.
- ARISE Initiative, [GR1 model](https://github.com/ARISE-Initiative/robosuite/blob/5ce6643f3092639d08f7b0f90ed1c6a84f50552c/robosuite/models/assets/robots/gr1/robot.xml), [GR1 controller](https://github.com/ARISE-Initiative/robosuite/blob/5ce6643f3092639d08f7b0f90ed1c6a84f50552c/robosuite/controllers/config/robots/default_gr1.json) and [original solver](https://github.com/ARISE-Initiative/robosuite/blob/5ce6643f3092639d08f7b0f90ed1c6a84f50552c/robosuite/utils/ik_utils.py). The data and images use the included simulator models.
- R. W. Hamming, [Error Detecting and Error Correcting Codes](https://doi.org/10.1002/j.1538-7305.1950.tb00463.x), *Bell System Technical Journal* 29, 147–160 (1950). Background on minimum distance and adversarial errors.
- J. K. Scott, R. Findeisen, R. D. Braatz and D. M. Raimondo, [Input design for guaranteed fault diagnosis using zonotopes](https://doi.org/10.1016/j.automatica.2014.03.016), *Automatica* (2014). Prior work on distinguishing systems by choosing separating inputs under bounded uncertainty.
- C. W. Wampler, [Manipulator Inverse Kinematic Solutions Based on Vector Formulations and Damped Least-Squares Methods](https://doi.org/10.1109/TSMC.1986.289285) (1986). Background on damped inverse kinematics.
- P. Virtanen et al., [SciPy 1.0](https://doi.org/10.1038/s41592-019-0686-2) (2020). See [HiGHS via linprog](https://docs.scipy.org/doc/scipy-1.15.3/reference/generated/scipy.optimize.linprog.html) and [rotation vectors](https://docs.scipy.org/doc/scipy-1.15.3/reference/generated/scipy.spatial.transform.Rotation.from_rotvec.html).

Jerome Johny directed this project. OpenAI Codex assisted with the derivation, implementation, experiments and writing. The mathematical arguments above are presented for independent review.
