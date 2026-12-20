# Can we find a misplaced limiter without turning it off?

**Jerome Johny** · [Technical report, pages 27–30](report/jerome-johny-robosuite-ik.pdf) · [Implementation](membership.py) · [Example log](data/membership/before-case-524.json) · [Experiments](REPRODUCE.md)

The [paired method](GROUPS.md) uses an isolated reference solver. Sometimes only a log of requested joint positions is available. There is a useful trade. If we know how many joints receive the extra limit, we can sometimes locate the entire group without a reference run.

This is an offline method for scalar joint commands. It cannot establish that a physical robot is safe or identify a particular line of code from motion alone. Both rate limits remained enabled in the new [TIAGo capture](lab/command_capture.py).

## Try a three-joint case

With Python 3.10 or newer and NumPy, run these commands from the study directory.

```sh
python -m pip install numpy
python inspect_log.py
python inspect_log.py data/membership/after-case-524.json
```

The two JSON files contain only start positions, limited commands, axis names, travel, bounds and the diagnostic settings. In both, four simulated responses have been reduced to three by a known loss. One retained row is fabricated to point at a different group. Small synthetic errors have been added to the other two.

The **original** GR1 example identifies waist pitch, head roll and right shoulder pitch. The **corrected** example identifies all three waist joints. Placement 524 deliberately reorders the controller. GR1's usual ordering already mapped its waist correctly.

![A log admits no group below about 0.39% error, one through the 0.400% test point and a rival at roughly 0.6143%.](figures/fit-interval.png)

*The closest fit for the original case needs about 0.3900% error. A distinct group first fits at about 0.6143%. With 0.400% allowed, the first group is the only one that fits. Use the full precision output to check either boundary.*

## What a log must contain

A local JSON file follows the schema in [case 524](data/membership/before-case-524.json). The program never requests credentials or communicates with a robot.

| Key | Meaning |
| --- | --- |
| `names` | A list of distinct, consistently ordered physical joint names. |
| `position` | One row per retained query, with the feasible position of each joint at the start of the query. |
| `observed` | The corresponding requested next positions. Drop known erasures from **both** input matrices. |
| `max_step` | Positive displacements in metres or radians. For this solver the step is the IK integration interval times the cap. |
| `scale` | Positive lengths, one per joint, used to normalize errors. Here each is the joint's full travel. |
| `bounds` | Optional feasible interval per joint, included for all examples. |
| `size` | The known number of group members. This comes from the controller specification. |
| `corrupt` | The largest number of entire retained rows allowed to be arbitrary. |
| `error` | Maximum absolute error on each good coordinate divided by its scale. Use `0.004` for 0.4%. |

Choose the error and corruption budgets independently of the desired result. The software cannot estimate a true sensor noise bound. A row listed in `ignored_rows_zero_based` is one possible omission that makes the fit feasible. Other explanations for damaged rows can exist.

## The observation model

Let $m$ be the response count and $n$ the number of scalar axes. The same group $S$ of known size $k$ applies to all rows. The true command $x_{ij}$ is in the feasible interval $Q_j$ and, if $j\in S$, in the step interval $K_{ij}=[q_{ij}-a_j,q_{ij}+a_j]$. Here $q$ is the known starting position, $a_j$ the extra step cap and $L_j$ the positive error scale. Omit $Q_j$ when range constraints are unavailable.

The nominal command of a nonmember is otherwise unrestricted. It may already be inside its step interval. Shared rescaling followed by position clipping obeys these conditions when the start is feasible. The class permits more behaviors than one exact implementation. A unique answer for this wider class is useful for a controller satisfying the assumptions. An ambiguity for this class may disappear with additional knowledge of a specific controller.

On a good observation $|y_{ij}-x_{ij}|\le\varepsilon L_j$. At most $b$ whole rows are arbitrary. A bad row has one common index across all columns. Excusing different rows independently for every axis can produce an infeasible answer.

## Result 1 · Decide the recorded case

Compute the normalized distance to each interval. A row outside a known position range matters even if that joint is a nonmember.

$$
u_i=\max_j \frac{\operatorname{dist}(y_{ij},Q_j)}{L_j},
\qquad
d_{ij}=\frac{\max(0,|y_{ij}-q_{ij}|-a_j)}{L_j}.
$$

For a proposed group $S$ the least possible good-row tolerance is

$$
r_i(S)=\max\left(u_i,\max_{j\in S}d_{ij}\right).
$$

This is exact because $q_{ij}\in Q_j\cap K_{ij}$. For intersecting intervals on a line, the distance to their intersection is the larger of the distances to them. Project each observed coordinate onto its allowed interval to construct a feasible clean row.

Discard the $b$ largest residuals. The remaining maximum $t(S)$ is the smallest allowable error for that group, with zero when no rows remain. Let $t_1,t_2$ be the two smallest such values for **different groups**. Use $t_2=+\infty$ if there is only one group of that size.

| Observed error budget | Answer |
| --- | --- |
| $\varepsilon<t_1$ | Inconsistent. No group meets the model. |
| $t_1\le\varepsilon<t_2$ | Unique. Return the first group. |
| $t_2\le\varepsilon$ | Ambiguous. Return both witnesses and leave the identification empty. |

A tie $t_1=t_2$ leaves no error budget for unique identification. Boundaries are inclusive for feasibility, with no rounding before comparison.

### Finding the second group without enumerating every group

For each set $B$ of $b$ removed rows, compute $w_j=\max_{i\notin B}d_{ij}$ and $u=\max_{i\notin B}u_i$. Use zero for empty maxima. Sort the weights in increasing order.

- The first $k$ indices give the lowest threshold $\max(u,w_{(k)})$.
- Replace the final selected index by the next one. This gives a different group at threshold $\max(u,w_{(k+1)})$. Every other group must contain an axis outside the original $k$, so none can do better than this second threshold.

For each such row choice, retain these two witnesses. The global first two **distinct** groups are recovered by keeping the smallest threshold per group and the two cheapest groups overall. Every discarded local candidate is preceded by two distinct candidates of no higher cost. Ties do not change either threshold. The implementation handles $k=0$ and $k=n$ separately.

This route enumerates $\binom{m}{b}$ omissions. A direct route enumerates $\binom{n}{k}$ groups and drops the largest row residuals for each. The code chooses the smaller count. Both routes can be expensive on large problems. The three retained rows in the GR1 stress test have only three choices of a single bad row, versus 4,960 candidate triples. For the long one-member TIAGo logs, enumerating 15 groups is cheaper for nonzero $b$.

## Result 2 · How much damage can a clean trace withstand?

This is a different question. Start with a **clean** command matrix $x$ compatible with one group $S$, with $0<k<n$. Take distances $d$ as above, now evaluated at $x$. Let $e$ be the maximum number of known erasures and $b$ the maximum number of additional bad rows with unknown locations. Assume that the starts and bounds are exact and available for every retained row.

1. Set $r=2b+e+1$.
2. For each axis, take the $r$-th **largest** value of $d_{ij}$ down its column. Use zero when the column has fewer than $r$ rows.
3. Take the $(k+1)$-st **smallest** of those column scores and call it $\Delta$.

Every observation of this particular clean trace under these error budgets identifies the true group in the interval model **if and only if**

$$
2\varepsilon < \Delta .
$$

The $k$ true members have zero scores. The formula therefore picks the weakest outsider, even if its score is zero. This calculation uses two order statistics. It avoids comparing every pair of groups.

### Why it suffices

Each alternative of the same size introduces at least one outsider $j$. Along that axis at least $2b+e+1$ rows have $d_{ij}>2\varepsilon$. Even after erasing $e$ and spoiling $b$, at least $b+1$ good readings are still more than $\varepsilon$ from the step interval. The alternative cannot excuse that many rows. The true group fits by construction.

### Why the strict boundary is sharp

Suppose $2\varepsilon\ge\Delta$. Swap the weakest outsider $j$ into the group in place of any true member. Keep every other column fixed. Project column $j$ onto its step intervals. Each projection lies in the feasible travel range because it sits between two in-range points, $x_{ij}$ and $q_{ij}$. This gives a possible clean trace for the rival group. The two histories are separated by more than $2\varepsilon$ on at most $2b+e$ rows.

Erase up to $e$ of these separated rows and split the rest into two sets of at most $b$ each. On one set return the original command, on the other the rival command. Everywhere else return the midpoint. Each history can explain the same data by marking at most $b$ rows as bad. No decision rule using only these assumptions can always identify the group. At equality the midpoint is permitted.

Use `clean_margin` for this prospective question. On a log already containing errors, use `certify` and its two witnesses. Reporting half a noisy trace's apparent margin as a guarantee would count uncertainty incorrectly.

## A test that keeps both limits enabled

![Remaining TIAGo candidates decrease as the start position of the head is changed.](figures/candidates.png)

The [capture](lab/command_capture.py) never disables either configured rate limit. It records **398** independent position requests per version, without integrating the resulting motion. A library of 71 vertical and 128 seeded hand goals runs at reset, then again with the two head angles set to 0.50 and −0.45 radians. Each column's scale is its travel. We know that one joint receives an extra limit and allow 0.4% error per good coordinate.

| Requests used | Original | Corrected |
| --- | --- | --- |
| One 20 cm lift | 6 candidates | 7 candidates |
| 199 at reset | Head 1, Head 2, right arm 1 | Head 1, Head 2, lift |
| All 398 | Right arm 1 only | Lift only |

The 20 cm lift already rules out the torso in the original code. Its requested movement exceeds the 2 cm step by about 12.14 cm. A joint that barely moves can still *look* limited. Repeating hand targets at the same starting posture leaves two head joints indistinguishable from a constrained joint. Varying the starting posture resolves this ambiguity. The large batch tests redundancy. After recording the batch, 13 original rows and 12 corrected rows would each suffice individually at the stated noise allowance, with no loss or corruption.

![Strict error radius as the corruption budget increases. At 90 it clears 0.4 percent. At 91 it falls below.](figures/robust-radius.png)

In both clean matrices the weakest outsider is the first head joint. It exceeds twice the 0.4% allowance on **181** rows. Consequently $2b+e<181$ is necessary and sufficient for a uniform guarantee on either trace at this error level. With no erasures this permits **90** arbitrary rows.

[The audit](audit_commands.py) constructs an actual counterexample at 91. Of the 181 separated rows, project the first 90 head commands, leave 91 untouched, and use midpoints on the other 217 rows. Keep the rest of the columns fixed. The same matrix gives one answer when $b=90$ and two or more when $b=91$. The implementation verifies both histories and their counts. Losing the uniform guarantee means ambiguity **can** occur. Many particular logs still have a unique answer.

## Scope, tests and background

- [TIAGo measurements](data/commands/) and [the audit](audit_commands.py) include the two explicit thresholds. At $b=90$ and $b=91$ the strict radii are approximately 0.40595% and 0.37209% of travel. Use the unrounded values for comparisons.
- [Another audit](audit_membership.py) reuses the 39,800 simulated responses of the [paired study](GROUPS.md). Those targets were designed using a reference. The decision here uses only the limited responses, starts, bounds, scales, caps and known group size. All 9,950 clean and 119,400 deliberately damaged decisions recovered the actual membership at the chosen 0.4% tolerance. The perturbations reuse records, so these counts do not represent independent trials. [Results and examples](data/membership/) · [Small exhaustive checks](tests/test_membership.py).
- The argument adapts the separation idea from R. W. Hamming, [Error Detecting and Error Correcting Codes](https://doi.org/10.1002/j.1538-7305.1950.tb00463.x) (1950). Related work on choosing inputs under bounded uncertainty includes J. K. Scott et al., [Input design for guaranteed fault diagnosis using zonotopes](https://doi.org/10.1016/j.automatica.2014.03.016) (2014).
- The interval formulation and proof here are submitted for scrutiny. We have no evidence of priority over all prior work. Unknown group size, uncertain starting positions, coupled motion constraints beyond intervals and physical sensor validation remain outside the result.

Jerome Johny directed this study. OpenAI Codex assisted with derivations, code, testing and writing. The simulator, model and controller are credited in the [technical report](report/jerome-johny-robosuite-ik.pdf).
