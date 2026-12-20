"""Generate print and screen graphs from the checked-in CSV and JSON files."""

import csv
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib import colors
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle

ROOT = Path(__file__).resolve().parents[1]
DATA, FIGS = ROOT / "data", ROOT / "figures"
INK = "#102f43"
SOFT = "#4a6371"
TEAL = "#00756c"
BLUE = "#2b5998"
RUST = "#c04824"
GOLD = "#e6a735"
PURPLE = "#695598"
GRID = "#d9e3e8"
PALE = "#e2f3ef"
WHITE = "#ffffff"

plt.rcParams.update(
    {
        "font.family": "DejaVu Sans",
        "font.size": 9,
        "pdf.fonttype": 42,
        "axes.labelweight": "medium",
        "text.color": INK,
        "axes.labelcolor": SOFT,
        "axes.titlecolor": INK,
        "axes.edgecolor": GRID,
        "xtick.color": SOFT,
        "ytick.color": SOFT,
        "xtick.major.size": 0,
        "ytick.major.size": 0,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.labelpad": 6,
        "axes.titleweight": "bold",
        "axes.titlesize": 10.5,
        "legend.frameon": False,
        "legend.fontsize": 8.2,
        "axes.axisbelow": True,
        "lines.solid_capstyle": "round",
        "axes.titlepad": 11,
        "figure.facecolor": WHITE,
        "axes.facecolor": WHITE,
    }
)


def rows(side, stem):
    with (DATA / side / f"{stem}.csv").open(encoding="utf-8") as fp:
        return list(csv.DictReader(fp))


def series(table, name):
    return np.array([float(r[name]) for r in table])


def save(fig, name):
    FIGS.mkdir(exist_ok=True)
    fig.savefig(FIGS / f"{name}.pdf", metadata={"CreationDate": None, "Creator": "Jerome Johny / IK study"})
    fig.savefig(FIGS / f"{name}.png", dpi=210)
    plt.close(fig)


def axes_pair(height=3.45):
    fig, ax = plt.subplots(1, 2, figsize=(7.4, height))
    fig.subplots_adjust(left=0.087, right=0.963, top=0.783, bottom=0.187, wspace=0.35)
    for a in ax:
        a.grid(axis="y", color=GRID, lw=0.7)
        a.tick_params(pad=5, labelsize=8)
    return fig, ax


def legend(fig, entries):
    handles = [Line2D([], [], color=color, lw=2.3, label=text, ls=ls) for text, color, ls in entries]
    fig.legend(
        handles=handles,
        loc="upper center",
        ncol=len(handles),
        bbox_to_anchor=(0.5, 1.01),
        columnspacing=2.2,
        handlelength=2.1,
    )


def limits():
    fig, (a, b) = axes_pair()
    legend(fig, [("Original", RUST, "-"), ("Corrected", TEAL, "-"), ("Configured torso limit", SOFT, ":")])
    for side, color in (("before", RUST), ("after", TEAL)):
        results = rows(side, "goals")
        vertical = [r for r in results if r["kind"] == "vertical"]
        poses = [r for r in results if r["kind"] == "pose"]
        dz = series(vertical, "case")
        rates = series(vertical, "torso_dq")
        a.plot(dz, rates, lw=2.2, color=color)
        highlight = np.nonzero(dz == 200)[0][0]
        a.scatter([200], [rates[highlight]], s=34, edgecolor=WHITE, lw=0.9, color=color, zorder=4)
        a.annotate(
            f"{rates[highlight]:.3f}",
            (200, rates[highlight]),
            xytext=(-6, 8),
            textcoords="offset points",
            color=color,
            weight="bold",
            ha="right",
            fontsize=8,
        )
        b.scatter(
            series(poses, "reference_right"),
            series(poses, "right_dq"),
            s=13,
            alpha=0.78,
            marker="o" if side == "before" else "x",
            color=color,
            lw=1.0 if side == "after" else 0,
        )
    for rate in (0.2, -0.2):
        a.axhline(rate, ls=":", lw=1.1, color=SOFT, zorder=1)
    a.axvspan(199, 201, color=GRID, zorder=0)
    a.axvline(200, ls="--", lw=0.9, color=GRID, zorder=0)
    a.set(
        xlim=(-106, 256),
        ylim=(-2, 2.15),
        xticks=[-100, 0, 100, 200, 250],
        yticks=[-2, -1, 0, 1, 2],
        xlabel="Hand height change (mm)",
        ylabel="Torso rate (m/s)",
    )
    a.set_title("A   Two hands rise together", loc="left")
    b.set(
        xlim=(-4.25, 3.0),
        ylim=(-4.25, 3.0),
        xticks=[-4, -2, 0, 2],
        yticks=[-4, -2, 0, 2],
        xlabel="Reference rate (rad/s)",
        ylabel="First right-arm joint (rad/s)",
    )
    b.set_title("B   The arm loses its range", loc="left")
    b.annotate(
        "Unintended ±0.2",
        xy=(-3.1, -0.2),
        xytext=(-3.8, 1.7),
        color=RUST,
        fontsize=8.1,
        arrowprops=dict(arrowstyle="->", color=RUST, lw=0.85),
    )
    save(fig, "rate-limits")


def rollout():
    fig, (a, b) = axes_pair()
    legend(fig, [("Original", RUST, "-"), ("Corrected", TEAL, "-")])
    for side, color in [("before", RUST), ("after", TEAL)]:
        r = rows(side, "physics")
        t = series(r, "time")
        v = series(r, "velocity")
        a.plot(t, v, color=color, lw=1.25)
        b.plot(t, series(r, "error_m") * 1000, color=color, lw=1.5)
        peak = np.argmax(np.abs(v))
        a.plot(t[peak], v[peak], marker="o", ms=4, color=color)
        a.annotate(
            f"{v[peak]:.3f}",
            xy=(t[peak], v[peak]),
            xytext=(0.19, 0.54) if side == "before" else (0.8, 0.25),
            color=color,
            fontsize=8.5,
            weight="bold",
            arrowprops=dict(arrowstyle="-", color=color, lw=0.85),
        )
    a.axhline(0, color=SOFT, lw=0.8)
    for panel in [a, b]:
        panel.set(xlim=(0, 2.05), xticks=[0, 0.5, 1, 1.5, 2], xlabel="Simulated time (s)")
    a.set(ylim=(-0.085, 0.64), ylabel="Torso velocity (m/s)", yticks=[0, 0.2, 0.4, 0.6])
    b.set(ylim=(-2, 205), ylabel="RMS hand error (mm)", yticks=[0, 50, 100, 150, 200])
    a.set_title("A   Motion sampled at 500 Hz", loc="left")
    b.set_title("B   Remaining distance to goal", loc="left")
    b.annotate(
        "Slower first reach",
        xy=(0.36, 119),
        xytext=(0.85, 156),
        fontsize=8.3,
        color=TEAL,
        arrowprops=dict(arrowstyle="->", color=TEAL, lw=0.9),
    )
    save(fig, "rollout")


def layouts(stats):
    fig, ax = plt.subplots(figsize=(7.4, 2.8))
    ax.set_xlim(0, 1)
    ax.set_ylim(-0.95, 5)
    ax.set_axis_off()
    a, b = stats["before"]["layouts"], stats["after"]["layouts"]
    for x, t in [(0.01, "Scene"), (0.337, "Original mismatches"), (0.822, "After correction")]:
        ax.text(x, 4.56, t, weight="bold", va="center", size=9.2)
    for k, (key, title) in enumerate(
        [
            ("plain", "No preceding joint"),
            ("slide", "Uncontrolled slide"),
            ("ball", "Unrelated ball joint"),
            ("free", "Unrelated free joint"),
            ("floating", "Rotated floating base"),
        ]
    ):
        y = 3.68 - k * 0.95
        ax.text(0.01, y, title, va="center", fontsize=9.2)
        ax.add_patch(Rectangle((0.337, y - 0.15), 0.303, 0.30, color="#e9edf1"))
        ax.add_patch(
            Rectangle((0.337, y - 0.15), 0.303 * a[key]["mismatches"] / a[key]["n"], 0.3, color=RUST)
        )
        ax.text(0.659, y, f"{a[key]['mismatches']} / {a[key]['n']}", color=RUST, va="center", weight="bold")
        ax.text(
            0.89,
            y,
            f"{b[key]['mismatches']} / {b[key]['n']}",
            color=TEAL,
            va="center",
            ha="center",
            weight="bold",
        )
    save(fig, "layouts")


def probes():
    d = json.loads((DATA / "after" / "diagnosis.json").read_text())
    mat = 100 * np.array([d["vertical_max"], d["reset_max"], d["plans"][0]["peaks"], d["library_max"]])
    fig, ax = plt.subplots(figsize=(7.4, 2.66))
    fig.subplots_adjust(left=0.216, right=0.982, bottom=0.22, top=0.775)
    ax.set_xlim(-0.5, 14.5)
    ax.set_ylim(3.5, -0.5)
    cmap = colors.LinearSegmentedColormap.from_list(
        "visibility", ["#dff1ee", "#8acbc1", "#267e76", "#0f4f60"]
    )
    for i, col in enumerate(mat):
        for j, value in enumerate(col):
            fill = (
                cmap(np.clip((np.log10(max(value, 0.1)) + 0.25) / 1.78, 0, 1))
                if value > 0.0001
                else "#e7ebee"
            )
            ax.add_patch(Rectangle((j - 0.481, i - 0.465), 0.963, 0.93, facecolor=fill))
            txt = f"{value:.1f}" if value > 0.0001 else "0"
            ax.text(
                j,
                i,
                txt,
                color=WHITE if value > 4 else INK,
                ha="center",
                va="center",
                fontsize=7.6,
                weight="bold" if i == 2 else "normal",
            )
    ax.add_patch(Rectangle((0.515, 1.53), 0.97, 0.94, ec=RUST, lw=2, fc="none"))
    ax.set_xticks(
        range(15), ["Lift", "H1", "H2", *[f"R{j}" for j in range(1, 7)], *[f"L{j}" for j in range(1, 7)]]
    )
    ax.xaxis.tick_top()
    ax.set_yticks(range(4), ["Vertical only", "Reset library", "One pose · 299", "All 398 probes"])
    ax.tick_params(labelsize=8.4, pad=5)
    for s in ax.spines.values():
        s.set_visible(False)
    fig.text(0.017, 0.924, "Limiter response by joint", size=10.4, weight="bold")
    fig.text(0.982, 0.924, "Percent of that joint’s travel", ha="right", size=8.7, color=SOFT)
    fig.text(0.017, 0.071, "H = head     R = right arm     L = left arm", size=8.3, color=SOFT)
    fig.text(0.982, 0.071, "Outlined cell sets the worst-case margin", ha="right", size=8.3, color=RUST)
    save(fig, "visibility")


def tradeoff():
    r = rows("after", "goals")
    fig, ab = axes_pair()
    handles = [
        Line2D([], [], marker=mk, color=col, lw=0, markersize=5, label=label)
        for mk, col, label in [("o", TEAL, "Lower error"), ("x", RUST, "Higher error"), ("D", SOFT, "Tied")]
    ]
    fig.legend(handles=handles, loc="upper center", bbox_to_anchor=(0.5, 1.01), ncol=3, columnspacing=2.25)
    for ax, field, mult, limit, ticks, label, title in zip(
        ab,
        ["error_m", "error_rad"],
        [1000, 180 / np.pi],
        [205, 23],
        [[0, 50, 100, 150, 200], [0, 5, 10, 15, 20]],
        ["mm", "degrees"],
        ["A   Position", "B   Orientation"],
    ):
        p = series(r, field)
        q = series(r, "box_" + field)
        ax.plot([0, limit], [0, limit], ls="--", lw=1.0, color=SOFT)
        for select, mk, col, sz in [
            (p > q + 1e-8, "o", TEAL, 12),
            (p < q - 1e-8, "x", RUST, 20),
            (np.abs(p - q) <= 1e-8, "D", SOFT, 16),
        ]:
            ax.scatter(
                p[select] * mult,
                q[select] * mult,
                marker=mk,
                color=col,
                alpha=0.78,
                s=sz,
                lw=0.9 if mk == "x" else 0,
            )
        ax.set(
            xlim=(-0.02 * limit, limit),
            ylim=(-0.02 * limit, limit),
            xticks=ticks,
            yticks=ticks,
            xlabel=f"Corrected scaling ({label})",
            ylabel=f"Bounded solve ({label})",
        )
        ax.set_title(title, loc="left")
    save(fig, "tradeoff")


def guard(stats):
    d = stats["after"]["guard"]
    fig, ax = plt.subplots(figsize=(7.4, 2.3))
    ax.set_axis_off()
    ax.set(xlim=(0, 1), ylim=(0, 2.75))
    for k, (item, label) in enumerate([("reset", "Reset  ·  199"), ("additional", "New poses  ·  256")]):
        row = d[item]
        y = 1.7 - k * 0.86
        x = 0.239
        ax.text(0.006, y, label, va="center", fontsize=9.2)
        for name, tint, fg in [("full", TEAL, WHITE), ("shortened", GOLD, INK), ("fallback", "#dce5e9", INK)]:
            number = row[name]
            width = 0.747 * number / row["count"]
            ax.add_patch(Rectangle((x, y - 0.25), width, 0.5, fc=tint, ec=WHITE, lw=1.3))
            ax.text(x + width / 2, y, number, color=fg, weight="bold", ha="center", va="center")
            x += width
    for x, label, col in [
        (0.24, "Full step", TEAL),
        (0.45, "Shorter step", GOLD),
        (0.705, "Kept baseline", "#b6c7cf"),
    ]:
        ax.scatter(x, 2.45, marker="s", s=55, color=col)
        ax.text(x + 0.022, 2.45, label, va="center", fontsize=8.7)
    ax.text(
        0.006,
        0.178,
        "Each row shows the number of targets. The bar length represents the share of that row.",
        color=SOFT,
        fontsize=8.1,
    )
    fig.subplots_adjust(left=0.02, right=0.99, top=0.98, bottom=0.04)
    save(fig, "guard")


if __name__ == "__main__":
    summary = json.loads((DATA / "summary.json").read_text())
    limits()
    rollout()
    layouts(summary)
    probes()
    tradeoff()
    guard(summary)
