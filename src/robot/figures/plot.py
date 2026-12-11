"""Render annotated phase maps and planner comparison from the recorded CSVs.

Run from src/robot: python figures/plot.py
"""
from pathlib import Path
import csv
import statistics

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False})


def rows(name):
    with (ROOT / "results" / f"{name}.csv").open(encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def save(fig, name):
    path = HERE / name
    fig.savefig(path, dpi=145, bbox_inches="tight", facecolor="white")
    plt.close(fig)
    print(f"{path.name}: {path.stat().st_size} bytes")


def phase_plot():
    data = rows("phase")
    widths = sorted({float(r["width"]) for r in data})
    lookaheads = sorted({float(r["lookahead"]) for r in data})
    fig, axes = plt.subplots(1, 2, figsize=(10.4, 4), layout="constrained")
    for ax, source, title in zip(axes, ("centerline", "astar"), ("Corridor centre line", "A* on inflated grid")):
        values = np.array([[sum(int(r["success"]) for r in data if r["split"] == "tuning"
                               and r["path_source"] == source and float(r["width"]) == w
                               and float(r["lookahead"]) == ld) for ld in lookaheads] for w in widths])
        im = ax.imshow(values, origin="lower", cmap="cividis", vmin=0, vmax=5, aspect="auto")
        for i in range(len(widths)):
            for j in range(len(lookaheads)):
                ax.text(j, i, f"{values[i,j]}/5", ha="center", va="center",
                        color="white" if values[i,j] <= 2 else "black")
        ax.set(xticks=range(len(lookaheads)), xticklabels=lookaheads, yticks=range(len(widths)),
               yticklabels=widths, xlabel="Look-ahead (m)", ylabel="Corridor width (m)", title=title)
    fig.colorbar(im, ax=axes, label="Successful runs / 5", ticks=range(6), shrink=.8)
    fig.suptitle("Tuning seeds: success boundary at v_ref = 0.6 m/s")
    save(fig, "phase_map.png")


def matrix_plot():
    data = [r for r in rows("matrix") if r["split"] == "tuning"]
    planners = ["astar", "astar_smooth", "rrtstar", "rrtstar_smooth"]
    labels = ["A*", "A* + shortcut", "RRT*", "RRT* + shortcut"]
    fig, axes = plt.subplots(1, 2, figsize=(10.5, 3.8), layout="constrained")
    for ld, color, hatch, shift in ((.3, "#0072b2", "", -.24), (.6, "#e69f00", "//", 0),
                                   (1., "#009e73", "..", .24)):
        values = [sum(int(r["success"]) for r in data if r["planner"] == p and float(r["lookahead"]) == ld)
                  for p in planners]
        bars = axes[0].bar(np.arange(4) + shift, values, width=.24, label=f"ld = {ld:g} m", color=color, hatch=hatch)
        axes[0].bar_label(bars, fontsize=8)
    axes[0].set(ylabel="Successful runs / 5", ylim=(0, 6), xticks=range(4), xticklabels=labels)
    axes[0].legend(frameon=False, ncol=3, fontsize=8)
    times = [statistics.median(float(r["plan_time_ms"]) for r in data if r["planner"] == p) for p in planners]
    bars = axes[1].bar(labels, times, color="#516477")
    axes[1].bar_label(bars, fmt="%.1f")
    axes[1].set(ylabel="Median planning time (ms)", ylim=(0, max(times) * 1.2))
    for ax in axes:
        ax.tick_params(axis="x", rotation=12)
    fig.suptitle("Random rooms, five tuning seeds, v_ref = 0.6 m/s")
    save(fig, "planner_matrix.png")


if __name__ == "__main__":
    phase_plot()
    matrix_plot()
