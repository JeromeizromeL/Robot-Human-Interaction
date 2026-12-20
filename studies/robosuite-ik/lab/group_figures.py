"""Print and screen illustrations for the grouped-limiter experiment."""

import csv
import gzip
import json
from itertools import islice

import numpy as np

from .figures import BLUE, DATA, GRID, INK, RUST, SOFT, TEAL, WHITE, plt, rows, save


def read(path):
    return json.loads((DATA / path).read_text(encoding="utf-8"))


def intervals():
    """Two observation bands for the slider example in GROUPS.md."""
    fig, ax = plt.subplots(figsize=(7.4, 2.25))
    fig.subplots_adjust(left=0.153, right=0.957, top=0.80, bottom=0.235)
    ax.set(xlim=(5.45, 18.55), ylim=(-0.62, 1.92), xticks=np.arange(6, 19, 2))
    ax.set_yticks([0, 1], labels=["±2 cm", "±1 cm"])
    ax.tick_params(axis="y", labelsize=10, pad=9)
    ax.spines["left"].set_visible(False)
    ax.grid(axis="x", color=GRID, alpha=0.7)
    ax.set_xlabel("Reported slider position (cm)")
    ax.set_title("Allowed readings for two different error budgets", pad=5, loc="left")
    for y, error in [(0, 2), (1, 1)]:
        for left, right, hue in [(8 - error, 12 + error, TEAL), (16 - error, 16 + error, BLUE)]:
            ax.barh(y, right - left, height=0.52, left=left, color=hue, zorder=2)
        ax.text(10, y, "Limited", va="center", ha="center", color=WHITE, weight="bold", fontsize=9)
        ax.text(16, y, "Free", va="center", ha="center", color=WHITE, weight="bold", fontsize=9)
    ax.annotate("", (15, 1), (13, 1), arrowprops=dict(arrowstyle="<->", color=RUST, lw=1.4))
    ax.text(14, 1.3, "2 cm gap", color=RUST, weight="bold", ha="center", fontsize=8.5)
    ax.scatter([14], [0], marker="D", color=RUST, s=55, zorder=4, edgecolors="white")
    ax.text(14, 0.36, "Both fit 14 cm", color=RUST, weight="bold", ha="center", fontsize=8.5)
    save(fig, "bands")


def coverage():
    """Display the exact packing and the four new queries at their joint margin."""
    plan = read("groups/summary.json")["library"]
    library = rows("after", "probes")
    new = read("groups/before/tiago.json")
    a = np.array([[float(library[i][f"d{j}"]) for j in range(15)] for i in plan["rows"]])
    b = np.array([probe["visibility"] for probe in new["probes"]])
    t = plan["margin"]
    ok = np.concatenate([a, b]) >= t - 1e-12
    if not (np.min(ok[:5].sum(axis=0)) == 4 and ok[5:].all()):
        raise AssertionError("coverage does not match the recorded design")
    fig, ax = plt.subplots(figsize=(7.4, 3.95))
    fig.subplots_adjust(left=0.109, right=0.99, top=0.855, bottom=0.048)
    ax.axis("off")
    ax.set(xlim=(-1.93, 14.57), ylim=(-0.55, 11.4))
    fig.text(0.042, 0.938, "TIAGo coverage at the largest common margin", size=11, weight="bold")
    fig.text(
        0.042, 0.884, "Filled cells reach 1.1459% of travel. A cross marks a miss.", color=SOFT, size=9.2
    )
    labels = ["Lift", "H1", "H2", *[f"R{i}" for i in range(1, 7)], *[f"L{i}" for i in range(1, 7)]]
    for j, label in enumerate(labels):
        ax.text(j, 10.75, label, size=8.8, ha="center", weight="bold", color=SOFT)
    for i, line in enumerate(ok):
        y = 9.9 - i - (1.65 if i >= 5 else 0)
        label = str(plan["rows"][i]) if i < 5 else "New " + str(i - 4)
        ax.text(-0.72, y, label, size=9.2, ha="right", va="center", color=INK, weight="bold")
        hue = BLUE if i < 5 else TEAL
        for j, visible in enumerate(line):
            ax.barh(y, 0.91, left=j - 0.455, height=0.81, color=hue if visible else "#fbe4d9")
            if not visible:
                ax.scatter([j], [y], marker="x", color=RUST, s=35, linewidths=1.7)
    ax.text(
        -1.93,
        4.51,
        "Four new targets give the same coverage guarantee with one fewer query.",
        color=TEAL,
        weight="bold",
        size=9.1,
    )
    save(fig, "coverage")


def coupled():
    """Use the first probe from the same measured GR1 case as group_example.py."""
    design = read("groups/before/gr1.json")
    probe = design["probes"][0]
    with gzip.open(DATA / "groups/before/gr1.csv.gz", "rt", newline="", encoding="utf-8") as f:
        obs = next(islice(csv.DictReader(f), 523 * 4, None))
    ix = list(map(int, obs["slots"].split()))
    if ix != [1, 4, 6] or int(obs["probe"]) != 0:
        raise AssertionError("wrong GR1 example")
    rates = np.abs([probe["unscaled_rates"][j] for j in ix])
    actual = np.abs([float(obs[f"y{j}"]) - design["q"][j] for j in ix]) / design["dt"]
    independent = np.minimum(design["limit"], rates)
    np.testing.assert_allclose(actual, rates / rates.max() * design["limit"], atol=1e-12)
    fig, ax = plt.subplots(figsize=(7.4, 2.8))
    fig.subplots_adjust(left=0.202, right=0.96, top=0.756, bottom=0.181)
    x = np.arange(2, -1, -1)
    ax.set(xlim=(0, 0.885), ylim=(-0.54, 2.54))
    ax.set_xticks(np.arange(0, 0.81, 0.2))
    ax.set_yticks(x, ["Waist pitch", "Head roll", "R shoulder pitch"])
    ax.tick_params(axis="y", pad=9)
    ax.grid(axis="x", color=GRID)
    ax.spines["left"].set_visible(False)
    ax.set_xlabel("Magnitude of the rate (rad/s)")
    fig.text(0.02, 0.927, "Three GR1 joints receive the same scale factor", weight="bold", size=11)
    for offset, values, hue, label in [
        (0.257, rates, SOFT, "Before extra limit"),
        (0.0, independent, RUST, "Independent clipping"),
        (-0.257, actual, TEAL, "Measured group"),
    ]:
        ax.barh(x + offset, values, height=0.193, color=hue, label=label)
        for y, v in zip(x + offset, values):
            ax.text(v + 0.013, y, f"{v:.3f}", va="center", color=hue, size=8.4, weight="bold")
    fig.legend(ncol=3, loc="upper left", bbox_to_anchor=(0.008, 0.89), fontsize=9)
    save(fig, "coupled")


if __name__ == "__main__":
    intervals()
    coverage()
    coupled()
