"""Draw the shared-position experiment from the archived results."""
import json

import numpy as np
from matplotlib.lines import Line2D
from matplotlib.patches import Patch

from audit_rounding import demonstration

from .figures import DATA, INK, RUST, TEAL, WHITE, axes_pair, save


def rounding():
    positions, velocities, test = demonstration()
    centers = np.asarray(positions, float) / 1_000
    reach = 15
    ceiling = max(map(abs, velocities)) / 1_000 + 0.5
    ms = 50 * np.arange(reach + 1)
    residual = centers[: reach + 1] - centers[0] - ms * ceiling / 1_000
    gap_allowance = 1
    if test.best.interval != (0, reach) or residual[-1] != float(2 * test.radius / 1_000):
        raise ValueError("check the lift window before rendering")
    rows = json.loads((DATA / "rounding/summary.json").read_text(encoding="utf-8"))
    corrected = [x for x in rows if x["side"] == "after"]
    fig, (left, right) = axes_pair(3.43)
    fig.subplots_adjust(left=0.079, right=0.984, bottom=0.19, top=0.78, wspace=0.30)
    left.set_title("A   Extra travel above the ceiling", loc="left", fontsize=9.7, pad=9)
    left.set_xlabel("Elapsed time (ms)", fontsize=8.5)
    left.set_ylabel("Excess rise (mm)", fontsize=8.5)
    left.set_xlim(-12, 770)
    left.set_xticks(range(0, 751, 150))
    left.set_ylim(-0.1, 5.28)
    left.set_yticks([0, 1, 2, 3, 4, 5])
    left.axhspan(0, gap_allowance, color="#fbece3")
    left.axhline(gap_allowance, color=RUST, linestyle=(0, (3, 2)), lw=1.35)
    left.plot(ms, residual, color=TEAL, lw=1.8, marker="o", ms=4.6, mec=WHITE, mew=0.6)
    left.annotate(
        "4.625 mm",
        (750, residual[-1]),
        xytext=(-5, 7),
        textcoords="offset points",
        ha="right",
        fontsize=8.5,
        color=TEAL,
        weight="bold",
    )
    left.text(730, 0.41, "1 mm combined allowance", va="center", ha="right", color=RUST, fontsize=8.0)
    right.set_title("B   Missed peaks proved in 199 runs", loc="left", fontsize=9.7, pad=9)
    ticks = np.arange(len(corrected))
    labels = [format(a["position_grid_um"] / 1_000, "g") for a in corrected]
    right.set_xticks(ticks, labels)
    right.set_xlabel("Position increment (mm)", fontsize=8.5)
    right.set_yticks([0, 50, 100, 150, 199])
    right.set_ylim(0, 219)
    right.set_xlim(-0.57, len(labels) - 0.48)
    right.axvspan(2.50, 3.50, color="#edf4f5", zorder=0)
    for column, delta, color in (("single", -0.19, RUST), ("exact", 0.19, TEAL)):
        heights = [a[column] for a in corrected]
        right.bar(ticks + delta, heights, width=0.35, color=color, zorder=3)
        right.text(
            3 + delta,
            heights[3] + 4,
            str(heights[3]),
            ha="center",
            va="bottom",
            color=color,
            fontsize=8,
            weight="bold",
        )
    fig.legend(
        handles=[
            Line2D(
                [0],
                [0],
                marker="o",
                markersize=4,
                lw=1.6,
                color=TEAL,
                label="Reported rise less 72.5 mm/s × time",
            ),
            Patch(color=RUST, label="Separate 50 ms gaps"),
            Patch(color=TEAL, label="Shared positions, full log"),
        ],
        ncol=3,
        loc="upper center",
        bbox_to_anchor=(0.51, 1.005),
        columnspacing=2.2,
        borderaxespad=0.35,
        handlelength=1.45,
        handletextpad=0.6,
        labelcolor=INK,
        fontsize=8.0,
    )
    save(fig, "rounding")


if __name__ == "__main__":
    rounding()
