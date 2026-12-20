# Did the logger miss a speed peak?

**Jerome Johny** · [Study](README.md) · [Checker](rounded_peak.py) · [Worked CSV](data/rounding/lift.csv) · [Tests](tests/test_rounded_peak.py)

A plot of a robot's position often looks smooth even when many velocity samples are missing. Here is a narrower, answerable question. **Can every unobserved speed have been at or below the highest speed at a sampled tick?** The recorded heights and velocities may both be rounded.

A single gap sometimes gives no answer. Adjacent gaps share a position. Giving that position a different value for each gap can hide a contradiction. We keep one position for each reading across the whole log and calculate the exact measurement tolerance at which the contradiction disappears.

## Try the lift

Open [the offline lesson](rounding.html) locally to try all 398 reaches. Choose **Exact boundary**, **Just below** and **Reveal the original measurements** in turn. GitHub provides a **Download raw file** button. The page can export a CSV for use with the checker.

The included CSV has 41 samples from the corrected TIAGo lift. Positions are rounded to millimetres and signed rates to millimetres per second. The first sample comes from the reset state. Every 25th physics tick is retained. The checker only needs Python 3.10 or later.

```sh
python rounded_peak.py data/rounding/lift.csv --dt 0.002 --steps 25 --position-error 0.5 --rate-error 0.5
```

The checker reports a **required missed peak**. With these same readings, replace `--position-error 0.5` by `--position-error 2.3125`. A trajectory in which the sampled speeds include the maximum now exists. Add `--json` for a complete witness at the critical radius, expressed as rational numbers. This second run enlarges the uncertainty of the existing data. Rounding the data again would change the centers and answer a different question.

The file format is exactly `tick,position,velocity`. Use signed velocity and one unwrapped scalar coordinate. The input position unit must match the velocity unit times seconds. Set `--dt` to the physics step in seconds and `--steps` to the integer difference between adjacent tick numbers. Error arguments are **radii**, half a rounding increment for ideal rounding. The log reader rejects missing columns and irregular ticks.

## A calculation you can do by hand

At 0 and 750 ms, the rounded heights are 100 and 159 mm. The largest recorded speed across the entire two seconds is 72 mm/s. Allow 0.5 mm/s on each velocity. Any history that never exceeded the sampled peak would have to travel at most $72.5 \times 0.75 = 54.375$ mm in those first 750 ms. The two height readings require at least $159-100-2(0.5)=58$ mm of upward motion. That is impossible.

The strongest isolated 50 ms gap runs out of evidence at a position error radius of **0.1875 mm**. The full record remains decisive up to a radius of **2.3125 mm**, excluding equality. Each endpoint needs $(59-54.375)/2=2.3125$ mm of freedom to remove the 750 ms contradiction. The checker constructs a history for *all* 41 readings at exactly this radius.

For that witness the first height is 102.3125 mm and the height at 750 ms is 156.6875 mm. All velocities through that interval after the initial sample equal 72.5 mm/s. This is a mathematical alternative under the logging model. The actuator dynamics can rule out such a history.

![Evidence accumulates when the same position is shared across consecutive gaps. The second chart compares the counts at seven simulated rounding increments.](figures/rounding.png)

## Define the measurement model

Use sample indices $0,\ldots,N$ and $m\ge 2$ physics ticks per gap. Let $\delta>0$ be one tick. The signed velocity at a tick produces the position increment **ending** at that tick, as in the [exact-log analysis](PEAKS.md). There are $n=m-1$ hidden velocities in every gap. A sample at its right endpoint accounts for the remaining tick.

Let $x_i$ be the reported position, $y_i$ the reported signed velocity, $e$ the common position error radius and $r$ the common velocity error radius. The true sampled position is in $[x_i-e,x_i+e]$ and the sampled velocity is in $[a_i,b_i]=[y_i-r,y_i+r]$. Treat all boxes as independent and closed. Equality counts as an observed peak. The initial velocity belongs to the sampled set but contributes no displacement in this record.

We use no acceleration, collision, position-range or force constraints here. Every admissible history satisfies the scalar integration rule. To use the checker on a different system, first verify that rule and the units. Delayed timestamps, filtered velocities, drift, coupled uncertainty, angle wrapping and alternative integrators need a different model.

## Why only two endpoints per sample matter

Suppose a history exists in which all hidden speeds are at most some sampled speed. Choose such a sample $k$ and keep its sign. Push its signed velocity outwards to the end of its allowed interval, increasing its magnitude by $d\ge0$. If $k>0$, subtract the signed change from **one hidden tick** in the gap ending at $k$. This preserves the displacement. The magnitude of that tick rises by at most $d$. The chosen sample still dominates all hidden speeds. For $k=0$ the initial velocity changes no displacements.

This gives an exact finite test. For each $k$ try $c=b_k$ if $b_k\ge0$ and $c=a_k$ if $a_k\le0$. The magnitude $p=|c|$ is the proposed ceiling on hidden speeds. Other sampled speeds may exceed it. The aim is to find just one sample large enough. Testing the largest possible sampled magnitude while allowing its own signed rate to float would be a relaxation.

## Find the exact position tolerance for one choice

Fix the chosen sampled rate by setting $a_k=b_k=c$. For gap $j=1,\dots,N$ the full range of attainable signed displacements is

$$
L_j=\delta(a_j-np),\qquad U_j=\delta(b_j+np).
$$

Every intermediate value is possible. Choose an admissible last velocity, then split the remaining displacement equally among the $n$ hidden ticks.

For any consecutive group of gaps from sample $i$ to sample $j>i$, the displacement lies between the sums of these lower and upper endpoints. Its measured value can be wrong by at most $2e$. Thus

$$
x_j-x_i-\sum_{t=i+1}^j U_t \le 2e,
\qquad
x_i-x_j+\sum_{t=i+1}^j L_t \le 2e.
$$

These conditions are also sufficient. Let $[A_j,B_j]$ be the reachable interval at sample $j$. Begin with $[x_0-e,x_0+e]$ and propagate

$$
A_j=\max(x_j-e,A_{j-1}+L_j),\qquad
B_j=\min(x_j+e,B_{j-1}+U_j).
$$

Expanding these recurrences gives a maximum over starting indices for $A_j$ and a minimum over starting indices for $B_j$. To compare any lower term to any upper term, cancel their common suffix of increments using $L_t\le U_t$. The remaining inequality is one of the two window tests, or $-e\le e$ for a common start. Thus all reachable intervals are nonempty. Pick a final position and work backwards, intersecting each prior interval with the interval allowed by the next step. This constructs one consistent history.

For this choice of $k,c$ the required radius is half the largest positive left-hand side, or zero when there is none. Denote it $E(k,c)$. The overall boundary is

$$
e_*=\min_{k,c}E(k,c).
$$

**A strictly higher hidden peak is forced exactly when $e<e_*$.** At equality a witness exists. When at least two speeds are missing in a gap, opposite perturbations can also produce arbitrarily high peaks at unchanged displacement. Losing the certificate never establishes a safety guarantee.

## Running time and two useful counterexamples

Each left-hand side is a consecutive sum of per-gap differences. Maintaining the largest sum ending at the current gap, resetting a negative sum to zero, finds the strongest window in one pass. Checking up to two choices per sample takes quadratic time and linear storage in the number of readings, excluding the bit complexity of exact arithmetic. The implementation uses integers on a common lattice for the search. It returns exact fractions for the tolerance and witness.

- **One reading cannot be spent twice.** Use two ticks per interval, unit tick duration, positions $(0,4,8)$ and three exact zero velocity readings. Either interval alone needs a radius of 2 for zero hidden speed. The middle reading cannot be both 2 and 6. Across both gaps the radius must reach 4.
- **A maximum speed may depend on its sign.** With the same clock, positions $(0,2)$, velocity centers $(0,-1)$ and rate radius 1, the highest possible sampled magnitude is 2. Reaching it forces a final tick at $-2$. A hidden tick of $+2$ then yields zero displacement. The true critical radius is $1/2$, even though independently using a ceiling of 2 would suggest zero.

## A faster search for long recordings

Trying every candidate on every gap is easy to inspect and takes quadratic time. Request it as `resolution_test(..., all_branches=True)`. The default returns the **same optimal branch, limiting window and witness** with $O(N\log N)$ arithmetic operations and $O(N)$ storage. Counts exclude the bit cost of integer arithmetic. Use consistent units and avoid excessively long decimal inputs. Here is the reduction.

### 1. Split a candidate's cost into two parts

For gap $j$ let $d_j=x_j-x_{j-1}$, $f_j=d_j-\delta b_j$ and $g_j=\delta a_j-d_j$. For a proposed hidden speed ceiling $p$ write $z=\delta n p$. With the sampled rates still free in their intervals, the strongest displacement violation is

$$
G(z)=\max\left(0,\ \max_W\sum_{j\in W}(f_j-z),\ \max_W\sum_{j\in W}(g_j-z)\right)
$$

over all nonempty consecutive windows $W$. This is a **doubled position radius**. It is nonincreasing in $z$. Two running sums evaluate it in linear time.

Fixing $c=b_k$ at sample $k>0$ leaves $f$ unchanged and raises $g_k$ by $2\delta r$. Thus only a window containing gap $k$ can acquire a larger violation. Define

$$
C_{k,c}=\max\left(0,\ 2\delta r+\max_{W\ni k}\sum_{j\in W}(g_j-z)\right).
$$

For $c=a_k$ use $f$ instead. For sample zero or exact rate readings use $C_{k,c}=0$. The candidate's doubled radius is precisely $\max(G(z),C_{k,c})$. With zero rate error the extra term vanishes because fixing an endpoint changes no interval.

### 2. Compute all the local costs in two sweeps per direction

Let $S_j$ be the prefix sum of the selected sequence $f$ or $g$, starting at $S_0=0$. For the window to contain gap $k$, its start must be left of $k$ and its end at or to the right. Its best value splits as

$$
\max_{0\le i<k}(iz-S_i)+\max_{k\le j\le N}(S_j-jz).
$$

Each maximum is an upper envelope of lines queried at the specific penalty $z$ for this candidate. Sweep forward for the first term, adding the line with slope $k-1$. Sweep backward for the second, adding the line with slope $-k$. The slopes increase on both sweeps. If the intersection with a new line comes before or at the previous intersection, discard the intervening line. Each line is inserted once and removed at most once. Compare intersections by integer cross multiplication. A binary search among the remaining lines evaluates each query even when the penalties arrive out of order.

### 3. Find the crossing and recover the witness

Order the candidates by **decreasing** $z$. Write $G_j$ for the corresponding common cost, $C_j$ for the local cost and $P_j=\min_{i\le j}C_i$. Then

$$
\min_j\max(G_j,C_j)=\min_j\max(G_j,P_j).
$$

The right side cannot be larger since $P_j\le C_j$. Conversely, choose an earlier or equal index $i$ attaining $P_j$. Since $G_i\le G_j$, that candidate's true objective is at most $\max(G_j,P_j)$. This proves equality.

Now $G_j$ increases weakly and $P_j$ decreases weakly. Binary search for the first $G_j\ge P_j$ and evaluate it and its predecessor when present. If they never cross, take the last entry. The smaller value is the optimum $D$. Another binary search finds the last index with $G_j\le D$. Among feasible choices up to that point with $C_j\le D$, select the earliest sample index, breaking remaining ties by signed rate. A final full scan checks the result and locates the limiting window. Each search uses logarithmically many linear passes. Sorting and the envelope queries have the same asymptotic cost.

## What survived rounding in the simulated reaches?

The [motion study](MOTION.md) contains a total of 398 trajectories. For each one we rounded the 41 positions to each of seven increments and the 41 signed velocity readings to 1 mm/s. We rounded to nearest with ties to even, then allowed a closed interval of half an increment on each side of every reading, including reset. This is a synthetic rounding experiment. No claims about actual encoder performance follow.

The simplified test considers one gap at a time, with ceiling $\max_i |y_i|+r$. The full test shares each sampled position and checks the signed velocity of the candidate sample. Counts give the number of logs proving a missed peak out of **199 per implementation**.

| Position increment | Original, separate gaps | Original, full log | Corrected, separate gaps | Corrected, full log |
| --- | ---: | ---: | ---: | ---: |
| 0.1 mm | 85 | 86 | 194 | 195 |
| 0.2 mm | 65 | 67 | 184 | 189 |
| 0.5 mm | 23 | 31 | 3 | 183 |
| 1 mm | 8 | 19 | 0 | 179 |
| 2 mm | 3 | 15 | 0 | 159 |
| 5 mm | 0 | 1 | 0 | 123 |
| 10 mm | 0 | 1 | 0 | 135 |

- **The score is about evidence.** A strictly higher speed occurred between samples in 194 original and all 199 corrected high-rate recordings. The inference only gets the rounded low-rate inputs. All 2,786 tests were checked against the full traces. Twenty corrected runs remained inconclusive with 1 mm rounding. The 179 conclusive runs include 65 vertical and 114 varied targets. The separate count of 179 original first-command violations is a numerical coincidence.
- **Where the gain came from.** Sharing positions while allowing the largest sampled speed to float gave the same critical radii as the exact signed test on all these logs. Linking consecutive gaps explains the measured gain. The sign counterexample above shows why the final check still matters for arbitrary data.
- **Why 135 exceeds 123.** Increasing a radius around fixed readings can only remove evidence. Rounding again to 10 mm changes the centers. A 5 mm bin centered at 5 mm straddles the boundary of two 10 mm bins. Thirteen corrected runs gained a certificate and one lost it. Coarser measurement has no general advantage.
- **Meaning of a certificate.** The test proves there was an unobserved speed higher than every sampled speed, conditional on the clock, integration rule and uncertainty boxes. A separate comparison to a physical threshold would be needed to establish overspeed. A reported miss alone says nothing about damage or safety.

## Independent checks and source files

- [Python checker](rounded_peak.py) and [unit tests](tests/test_rounded_peak.py). The tests compare 48 small problems against the best solution among 336 signed linear programs. They optimize every tick individually. Other tests cover ties, sign reversals, degenerate envelopes, changes of units and the clock.
- [Full lift check](lab/check_rounding_lp.py). Each of 82 linear programs chooses the 1,001 individual signed velocities, 41 sampled positions and one common position error radius. It fixes which sample and sign must dominate, leaving that value free within its box. The 42 feasible optima matched the exact candidate costs within $10^{-7}$ mm. The remaining 40 sign choices were infeasible.
- [All rounded cases](data/rounding/results.csv) and [totals](data/rounding/summary.json). The audit treats the saved decimal velocities as exact and reconstructs the full trajectory from reset using rational integration. It checks the reconstructed samples against every rounded box. It also checks an alternative history at the calculated boundary in every case. The tests apply to these files and prescribed experiments.
- [One hour of synthetic logs](lab/long_log.py). A 20 Hz triangular wave rises 160 mm in two seconds and then descends by the same amount, repeated for 900 cycles. The maximum admissible observed speed is 72.5 mm/s. A 145 mm leg leaves 15 mm to share between endpoints. The fast method finds a radius of 7.5 mm and the analytic alternative at all 72,001 sampled heights.
- [Rebuild instructions](REPRODUCE.md#12-check-rounded-logs) and [input format](data/README.md#rounded-velocity-logs).

The scalar integration assumption follows the individual checks in [the motion audit](audit_motion.py) and the [MuJoCo integrator documentation](https://mujoco.readthedocs.io/en/3.3.7/computation/index.html#numerical-integration). For the maximum consecutive sum algorithm see J. Bentley, [Programming Pearls, algorithm design techniques](https://doi.org/10.1145/358234.381162), *Communications of the ACM* 27(9), 865–873, 1984. For the line envelope technique see the [convex hull trick](https://cp-algorithms.com/geometry/convex_hull_trick.html) and for the numerical comparison see [SciPy's HiGHS interface](https://docs.scipy.org/doc/scipy-1.15.3/reference/generated/scipy.optimize.linprog.html). The proofs above specialize these elementary tools to the stated logging problem. Priority and external replication remain open.

Project direction by Jerome Johny. OpenAI Codex assisted with mathematics, implementation, checking and writing.
