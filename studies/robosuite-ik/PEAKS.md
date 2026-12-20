# What can a slow log prove about a fast motion?

**Jerome Johny** · [Reconstruct the bounds](inspect_peak.py) · [Reusable routine](peak_bounds.py) · [Independent tests](tests/test_peak_bounds.py)

A simulated torso moves between the readings in a 20 Hz controller log. In the corrected 20 cm reach the highest recorded speed is 0.07203 m/s. Could that really have been the peak? With a particular integration rule, **the positions in the same log rule it out**. They imply at least 0.07920 m/s. Reading the simulator at 500 Hz reveals 0.08414 m/s.

![Torso velocities at two endpoints and possible intermediate histories, with the same total displacement.](figures/peak-witnesses.png)

*The corrected reach from 700 to 750 ms. Both panels use the same two endpoint velocities and signed displacement. Panel A magnifies the recorded motion and a history attaining the smallest possible peak. Panel B includes a mathematically possible history attaining the largest peak under an assumed increment bound. Its orange curve is synthetic. It does not imply that the actuator could execute that trajectory.*

## Run it

In the study directory, with Python 3.10 or newer and NumPy, run `python inspect_peak.py`. The estimator reads only the [20 Hz original](data/before/rollout.csv) and [corrected](data/after/rollout.csv) logs and a known rest start. The check then loads the [original](data/before/physics.csv) and [corrected](data/after/physics.csv) high-rate records to verify the result.

| Peak over two seconds, in m/s | Original | Corrected |
| --- | ---: | ---: |
| Largest sampled speed at 20 Hz | 0.52530 | 0.07203 |
| Necessary minimum from 20 Hz positions and velocities | 0.52530 | 0.07920 |
| Minimum with the additional increment assumption | 0.52530 | 0.07920 |
| Maximum with the additional increment assumption | 0.74337 | 0.33274 |
| Measured at 500 Hz | 0.52530 | 0.08414 |

The sharpest unrestricted lower bound in the corrected run occurs between 300 and 350 ms. The highest observed speed occurs later at 710 ms. The interval that best proves a missed peak can differ from the interval containing the actual peak.

For **rounded height and velocity readings**, use [the separate interval test](ROUNDING.md). It shares uncertain positions across the whole log and constructs an alternative history at the decision boundary.

## 1. Start with an exact discrete log

Take one scalar slide or unwrapped scalar angle. Let $v_0,v_m$ be signed velocities at two consecutive readings, separated by $m$ equal physics steps of length $\delta$. Assume the integration rule

$$
q_j = q_{j-1}+\delta v_j .
$$

Here we check that rule against **every step** in the saved motion. The endpoints give an exact sum of the missing velocities,

$$
D = \frac{q_m-q_0}{\delta}-v_m = \sum_{j=1}^{m-1}v_j .
$$

The maximum absolute speed must exceed or equal the magnitude of the missing velocities' mean and both endpoint speeds. The lower bound is attained by setting every interior velocity to that mean. For $m>1$ it is

$$
P_{\min}=\max\left(|v_0|,|v_m|,\frac{|D|}{m-1}\right).
$$

With two or more missing velocities, add a value to one and subtract it from another. Their sum stays fixed while their magnitudes can grow arbitrarily. There is no finite upper bound from these measurements alone. With one missing velocity the sum fixes it exactly. With no missing velocity the displacement must match $\delta v_m$.

### A hand calculation

For $m=4$, $\delta=1$, $v_0=v_4=0$ and a displacement of 3, the hidden values could be $(1,1,1)$ or $(10,-7,0)$. Both logs read zero at the boundaries. Both have the same signed displacement. Their total travel differs. Their peak speeds are 1 and 10. Large back-and-forth motion can remain invisible.

## 2. Add a stated bound on changes in signed velocity

Suppose $|v_j-v_{j-1}|\le h$. A bound on the finite-difference acceleration would give $h=A\delta$. In the illustrated experiment use $h=0.04$ m/s per 2 ms tick. This value was selected after examining those two trajectories. Their measured maxima were about 0.03985 and 0.03874 m/s per tick. The numerical example is retrospective. Other goals can exceed this increment. The full 199-target analysis uses only the unconditional lower bound from section 1.

Reject endpoints farther apart than $mh$. Every missing value must lie between the two envelopes

$$
\ell_j=\max(v_0-jh,\ v_m-(m-j)h),\qquad
u_j=\min(v_0+jh,\ v_m+(m-j)h).
$$

Both envelopes themselves satisfy the increment limit and the endpoint conditions. Extend them by the known endpoint velocities. A maximum or minimum of functions with this common Lipschitz bound preserves the bound. A convex combination of the two envelopes preserves it too. Therefore **a sequence exists exactly when** the endpoint check succeeds and $\sum\ell_j\le D\le\sum u_j$. All sums below run over the missing ticks alone.

## 3. The smallest peak with bounded changes

For a proposed peak $p\ge\max(|v_0|,|v_m|)$, clip the lower envelope upward to $-p$ and the upper envelope downward to $p$. The same interpolation proof applies. We need

$$
\sum_j\max(\ell_j,-p)\le D\le\sum_j\min(u_j,p).
$$

Introduce the function $F(t,B)$, the largest $z$ satisfying $\sum_j\max(0,z-t_j)\le B$ for $B\ge0$. For sorted values $t_{(1)}\le\cdots\le t_{(m-1)}$,

$$
F(t,B)=\min_{1\le r\le m-1}\frac{B+\sum_{j=1}^r t_{(j)}}{r}.
$$

To see it, the positive-part sum is the maximum of zero and all sorted prefix sums of $z-t_{(j)}$. It is at most the budget exactly when every prefix obeys that budget.

Set $B_- = D-\sum\ell_j$ and $B_+ = \sum u_j-D$. The two clipped inequalities require $-p\le F(\ell,B_-)$ and $-p\le F(-u,B_+)$. The least feasible peak is thus the maximum of the endpoint speeds, $-F(\ell,B_-)$ and $-F(-u,B_+)$. Interpolating the two clipped envelopes to sum to $D$ produces a minimizing witness.

## 4. The largest peak with bounded changes

Fix an interior index $i$. A value $p$ there forces $v_j\ge p-h|i-j|$. This consumes additional area above $\ell$. The largest achievable signed velocity at $i$ is

$$
p_i=\min\left(u_i,\ F\left((\ell_j+h|i-j|)_j,B_-\right)\right).
$$

Necessity follows from the envelope and the area budget. To see attainability, take any feasible sequence. Its value at $i$ cannot exceed $p_i$. The new lower envelope $\max(\ell_j,p_i-h|i-j|)$ sums to at most $D$ by construction. The new upper envelope $\min(u_j,p_i+h|i-j|)$ dominates the old feasible sequence, so it sums to at least $D$. Both meet at $i$. Interpolating them produces the required trace.

Repeat after reversing the signs of velocities and displacement. Take the greater of the positive and negative maxima and both endpoint speeds. That gives the tight absolute upper bound. For multiple consecutive logged intervals, take the maximum of the interval minima and separately the maximum of their maxima. Adjacent witnesses agree at the shared endpoint. Concatenation preserves all stated constraints.

The routine returns both signed witnesses. It uses $O(m^2\log m)$ time and $O(m^2)$ memory for constrained intervals and is intended for short gaps. The scalar formula in section 1 needs only a constant amount of work per interval when the witness is omitted.

## 5. Independent checks and limits

- Each of 64 seeded examples uses a separate linear program for the minimum and two programs per tick for the largest signed excursions. With eight examples at each $m=2,\ldots,9$, that totals 896 solves. [Run the tests](tests/test_peak_bounds.py) with `python -m pytest -q tests/test_peak_bounds.py`.
- Other tests cover repeated values, tight transitions, a zero increment bound, impossible displacements, sign reversal, unbounded peaks and the illustrated TIAGo reach.
- Use exact ticks, signed unwrapped positions and the stated integration rule. Noise, timestamp jitter, rounded measurements, alternate integrators, quaternion coordinates, actuator equations and collisions can all change the admissible histories. These bounds describe a discrete scalar interpolation problem. They provide no hardware certification.
- For background, see the [MuJoCo computation documentation](https://mujoco.readthedocs.io/en/3.3.7/computation/index.html#numerical-integration), S. Boyd and L. Vandenberghe, [Convex Optimization](https://stanford.edu/~boyd/cvxbook/bv_cvxbook.pdf), and the [SciPy HiGHS interface](https://docs.scipy.org/doc/scipy-1.15.3/reference/generated/scipy.optimize.linprog.html). The calculations specialize elementary convex and bounded-slope arguments to this logging convention. No claim of historical priority is made.

Project direction by Jerome Johny. OpenAI Codex assisted with mathematical development, code, verification and writing.
