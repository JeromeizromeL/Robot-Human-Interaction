"""Build the reach, tracking and intersample figures from the logged data."""

import argparse
import json
from pathlib import Path

import numpy as np
from matplotlib.lines import Line2D

from inspect_peak import inspect

from .figures import BLUE, DATA, GRID, INK, RUST, SOFT, TEAL, WHITE, axes_pair, rows, save, series


def witnesses():
    _, trace = inspect("after")
    block = trace[14]
    clock = np.arange(700, 751, 2)
    source = rows("after", "physics")[350:376]
    actual = series(source, "velocity")
    fig, axes = axes_pair(height=3.24)
    fig.subplots_adjust(left=0.093, right=0.97, top=0.757, wspace=0.34, bottom=0.196)
    left, right = axes
    for ax in axes:
        ax.set_xlim(698.8, 751.2)
        ax.set_xticks([700, 710, 720, 730, 740, 750])
        ax.set_xlabel("Time in simulation (ms)", fontsize=8.6)
        ax.set_ylabel("Velocity (m/s)", fontsize=8.6)
        ax.set_axisbelow(True)
        ax.plot(clock, block["slowest"], lw=1.75, color=BLUE, ls="--")
        ax.plot(clock, actual, color=TEAL, lw=2)
        ax.scatter(clock[::25], actual[::25], marker="o", s=28, color=INK, zorder=6, edgecolors=WHITE)
    left.set_ylim(0.070, 0.086)
    left.set_yticks([0.072, 0.076, 0.080, 0.084])
    left.scatter([710], [actual[5]], marker="o", s=24, zorder=5, color=TEAL, edgecolors=WHITE)
    left.annotate(
        "0.08414",
        (710, actual[5]),
        xytext=(8, 0),
        textcoords="offset points",
        ha="left",
        va="center",
        fontsize=8.4,
        color=TEAL,
        weight="bold",
    )
    left.set_title("A    A missed peak", loc="left", pad=8)
    right.set_title("B    Same readings, different motion", loc="left", pad=8, fontsize=9.2)
    right.plot(clock, block["fastest"], color=RUST, lw=1.9, marker=".", markersize=3)
    right.set_ylim(-0.196, 0.37)
    right.set_yticks([-0.15, 0.0, 0.15, 0.30])
    right.axhline(0, lw=0.7, color=SOFT, zorder=1)
    fig.legend(
        handles=[
            Line2D([], [], color=INK, linestyle="none", marker="o", label="20 Hz readings", markersize=5),
            Line2D([], [], color=TEAL, lw=2, label="Simulation"),
            Line2D([], [], color=BLUE, lw=1.75, ls="--", label="Smallest peak"),
            Line2D([], [], color=RUST, lw=1.9, label="Largest peak"),
        ],
        loc="upper center",
        ncol=4,
        bbox_to_anchor=(0.517, 1.004),
        columnspacing=1.3,
    )
    save(fig, "peak-witnesses")


def vertical(trials):
    fig, axes = axes_pair(height=3.22)
    fig.subplots_adjust(left=0.09, right=0.973, wspace=0.3, top=0.75, bottom=0.185)
    for axis, field, label, scale in zip(
        axes,
        ("peak_speed", "rms_m"),
        ("A    Peak torso speed (m/s)", "B    Hand tracking RMS (mm)"),
        (1, 1000),
    ):
        axis.set_title(label, loc="left", pad=8)
        axis.set_xlabel("Vertical target offset (mm)", fontsize=8.6)
        axis.set_xticks([-100, 0, 100, 200, 250])
        axis.axvline(200, color=SOFT, lw=0.8, ls=":")
        for side, hue, name in [("before", RUST, "Original"), ("after", TEAL, "Corrected")]:
            part = [r for r in trials[side] if r["kind"] == "vertical"]
            distance = np.array([r["case"] for r in part])
            y = np.array([r[field] for r in part]) * scale
            axis.plot(distance, y, color=hue, label=name, lw=1.7)
            j = list(distance).index(200)
            axis.scatter([200], [y[j]], zorder=5, color=hue, s=22, edgecolors=WHITE)
        axis.set_xlim(-106, 256)
        axis.set_ylim(bottom=0)
    handles, labels = axes[0].get_legend_handles_labels()
    handles.append(Line2D([], [], ls=":", color=SOFT, lw=1))
    fig.legend(
        handles, labels + ["Illustrated 200 mm lift"], ncol=3, loc="upper center", bbox_to_anchor=(0.5, 1)
    )
    save(fig, "vertical-tracking")


def scatter(trials):
    fig, axes = axes_pair(height=3.63)
    fig.subplots_adjust(left=0.091, right=0.97, wspace=0.34, top=0.813, bottom=0.17)
    for ax, key, title, scale in zip(
        axes,
        ("peak_speed", "rms_m"),
        ("A    Peak torso speed (m/s)", "B    Hand tracking RMS (mm)"),
        (1, 1000),
    ):
        x, y = [
            np.array([q[key] for q in trials[side] if q["kind"] == "pose"]) * scale
            for side in ("before", "after")
        ]
        assert x.size == y.size == 128
        top = max(x.max(), y.max()) * 1.065
        ax.set(xlim=(0, top), ylim=(0, top))
        ax.plot([0, top], [0, top], color=SOFT, ls="--", lw=1.1)
        ax.grid(axis="x", color=GRID, lw=0.55)
        for cond, hue, marker in (
            (y < x - 1e-10 * scale, TEAL, "o"),
            (y > x + 1e-10 * scale, RUST, "^"),
            (np.abs(x - y) <= 1e-10 * scale, INK, "s"),
        ):
            ax.scatter(
                x[cond], y[cond], color=hue, s=17, marker=marker, edgecolors=WHITE, linewidths=0.3, alpha=0.84
            )
        ax.set_xlabel("Original", fontsize=8.7)
        ax.set_ylabel("Corrected", fontsize=8.7)
        ax.set_title(title, loc="left", pad=8)
        ax.set_aspect("equal", adjustable="box")
    handles = [
        Line2D([], [], marker=marker, color=hue, markersize=5, ls="none", label=label)
        for marker, hue, label in (
            ("o", TEAL, "Lower value"),
            ("^", RUST, "Higher value"),
            ("s", INK, "Tied"),
        )
    ]
    handles.append(Line2D([], [], ls="--", lw=1, color=SOFT, label="Equal on both sides"))
    fig.legend(handles=handles, ncol=4, loc="upper center", bbox_to_anchor=(0.5, 1))
    save(fig, "tracking-pairs")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--data", type=Path, default=DATA / "motion")
    cli.add_argument("--witnesses-only", action="store_true")
    cli.add_argument("--vertical-only", action="store_true")
    args = cli.parse_args()
    witnesses()
    if not args.witnesses_only:
        entries = json.loads((args.data / "trials.json").read_text(encoding="utf-8"))
        vertical(entries)
        if not args.vertical_only:
            scatter(entries)
