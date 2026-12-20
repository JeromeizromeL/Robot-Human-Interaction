"""Generate the three command-log figures from the supplied position records."""

import json

import numpy as np

from inspect_log import inspect_log

from .figures import DATA, GRID, INK, PALE, RUST, SOFT, TEAL, WHITE, plt, rows, save


def read(path):
    return json.loads((DATA / path).read_text(encoding="utf-8"))


def candidates():
    summary = read("commands/summary.json")
    fig, ax = plt.subplots(figsize=(7.4, 3.22))
    fig.subplots_adjust(left=0.246, right=0.985, bottom=0.095, top=0.784)
    ax.set(xlim=(-0.5, 14.5), ylim=(-0.5, 6.58))
    ax.axis("off")
    fig.text(0.025, 0.924, "Which joint could carry the extra limit?", size=11.2, weight="bold")
    fig.text(
        0.025,
        0.856,
        "Coloured cells still fit the observations. Labelled columns are physical joints.",
        color=SOFT,
    )
    labels = ["Lift", "H1", "H2", *[f"R{i}" for i in range(1, 7)], *[f"L{i}" for i in range(1, 7)]]
    for j, label in enumerate(labels):
        ax.text(j, 6.14, label, size=8.4, ha="center", weight="bold", color=INK)
    for side, initial, hue in (("before", 5.42, RUST), ("after", 2.08, TEAL)):
        for r, (key, name) in enumerate(
            [("lift", "20 cm lift"), ("reset", "199 at reset"), ("combined", "All 398")]
        ):
            y = initial - r
            slots = summary[side][key]["eligible_slots"]
            ax.text(-0.80, y, name, ha="right", va="center", color=INK, size=8.4)
            ax.text(-5.20, y, str(len(slots)), ha="center", va="center", color=hue, weight="bold", size=10)
            for j in range(15):
                ax.barh(y, 0.91, left=j - 0.455, height=0.81, color=hue if j in slots else "#eaf0f3")
                if j in slots:
                    ax.scatter(j, y, s=12, color=WHITE, zorder=3)
    fig.text(
        0.024,
        0.031,
        "Orange = original     /     Green = corrected     /     H = head, R and L = right and left arms",
        fontsize=8.1,
        color=SOFT,
    )
    save(fig, "candidates")


def radius(side):
    sheet = read(f"{side}/model.json")
    commands = rows("commands", side)
    lo, hi = np.array(sheet["ranges"]).T
    q = np.array([[float(r[f"q{j}"]) for j in range(15)] for r in commands])
    y = np.array([[float(r[f"y{j}"]) for j in range(15)] for r in commands])
    step = sheet["dt"] * sheet["max_dq_torso"]
    scores = np.maximum(0.0, np.abs(y - q) - step) / (hi - lo)
    # Select the second-smallest entry at each rank for one unknown member.
    curve = np.sort(np.sort(scores, axis=0)[::-2], axis=1)[:, 1]
    return 50 * np.r_[curve, 0.0]


def reliability():
    y = radius("before")
    np.testing.assert_allclose(y, radius("after"), atol=1e-11, rtol=0)
    x = np.arange(len(y))
    fig, (left, right) = plt.subplots(1, 2, figsize=(7.4, 3.13), width_ratios=(1.4, 1))
    fig.subplots_adjust(left=0.09, right=0.961, bottom=0.19, top=0.795, wspace=0.32)
    for ax in (left, right):
        ax.axhline(0.4, ls=(0, (4, 3)), lw=1.4, color=RUST)
        ax.plot(x, y, "-", color=TEAL, lw=2)
        ax.grid(axis="y", color=GRID, lw=0.6)
        ax.set_xlabel("Arbitrary response rows")
    left.set(xlim=(0, 199), ylim=(-0.017, 0.61), xticks=[0, 50, 90, 150, 199], yticks=[0, 0.2, 0.4, 0.6])
    left.set_title("A    Full log, 398 responses", loc="left")
    left.set_ylabel("Strict radius (% of travel)")
    left.text(102, 0.44, "0.400% allowance", fontsize=8.4, color=RUST)
    left.axvline(90, color=SOFT, lw=0.9, ls=":")
    right.set(
        xlim=(87.9, 93.12),
        ylim=(0.32, 0.466),
        xticks=[88, 89, 90, 91, 92, 93],
        yticks=[0.32, 0.36, 0.4, 0.44],
    )
    right.set_title("B    At the boundary", loc="left")
    right.scatter([90, 91], y[[90, 91]], color=[TEAL, RUST], s=38, zorder=4, edgecolor=WHITE)
    right.text(90.14, y[90] + 0.011, f"{y[90]:.4f}%", color=TEAL, weight="bold", size=8.7)
    right.text(90.7, y[91] - 0.022, f"{y[91]:.4f}%", ha="right", color=RUST, weight="bold", size=8.7)
    save(fig, "robust-radius")


def threshold():
    result = inspect_log(read("membership/before-case-524.json"))
    a = 100 * result["closest"]["threshold"]
    b = 100 * result["alternative"]["threshold"]
    dose = 100 * result["error"]
    fig, ax = plt.subplots(figsize=(7.4, 1.95))
    fig.subplots_adjust(left=0.056, right=0.958, bottom=0.30, top=0.90)
    ax.set(
        xlim=(0.23, 0.78),
        ylim=(0, 1),
        yticks=[],
        xticks=[0.25, 0.30, 0.35, 0.40, 0.45, 0.50, 0.55, 0.60, 0.65, 0.70, 0.75],
    )
    ax.spines["left"].set_visible(False)
    ax.set_xlabel("Allowed error (% of travel)")
    for start, end, colour, fg, label in [
        (0.23, a, "#FDE9DF", RUST, "Inconsistent"),
        (a, b, PALE, TEAL, "One group fits"),
        (b, 0.78, "#e9eff3", INK, "Ambiguous"),
    ]:
        ax.barh(0.36, end - start, left=start, color=colour, height=0.42)
        ax.text((start + end) / 2, 0.36, label, ha="center", va="center", color=fg, weight="bold", size=9.1)
    for x, label, align in [(a, f"{a:.4f}%", "right"), (b, f"{b:.4f}%", "left")]:
        ax.vlines(x, 0.13, 0.76, color=SOFT, lw=1.2)
        ax.text(x, 0.81, label, ha=align, color=SOFT, size=8.3, weight="bold")
    ax.scatter([dose], [0.36], color=TEAL, marker="D", s=29, zorder=5)
    ax.text(dose + 0.01, 0.634, "Test at 0.400%", weight="bold", color=TEAL, size=8.5)
    save(fig, "fit-interval")


if __name__ == "__main__":
    candidates()
    reliability()
    threshold()
