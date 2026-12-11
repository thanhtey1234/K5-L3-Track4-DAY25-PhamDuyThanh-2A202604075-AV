"""Render submission figures using only runner-generated CSV files.

Run from src/av: python figures/plot.py
"""
from pathlib import Path
import csv
import statistics

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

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


def delay_plot():
    data = rows("delay_sweep")
    fig, axes = plt.subplots(1, 3, figsize=(12, 3.6), sharey=True, layout="constrained")
    settings = [("pure_pursuit", False, "Pure pursuit", "o", "#0072b2"),
                ("stanley", False, "Stanley", "s", "#d55e00"),
                ("mpc", False, "MPC", "^", "#009e73"),
                ("mpc", True, "MPC + delay prediction", "D", "#8b56a4")]
    for ax, speed in zip(axes, (15, 23, 30)):
        for kind, comp, label, marker, color in settings:
            sub = [r for r in data if r["kind"] == kind and float(r["v_set"]) == speed
                   and (float(r["comp_delay"] or 0) > 0) == comp]
            sub.sort(key=lambda r: float(r["delay"]))
            x, y = [float(r["delay"]) for r in sub], [float(r["cte_rms"]) for r in sub]
            ax.plot(x, y, marker=marker, color=color, label=label, linewidth=1.5, markersize=5)
            fail = [r for r in sub if r["completed"] == "0"]
            ax.scatter([float(r["delay"]) for r in fail], [float(r["cte_rms"]) for r in fail],
                       marker="x", color="black", s=70, zorder=5)
        ax.set(title=f"Cruise setpoint {speed} m/s", xlabel="Actuator delay (s)", xticks=[0, .1, .2, .3])
        ax.grid(alpha=.2)
        ax.set_ylim(bottom=0)
    axes[0].set_ylim(0, max(float(r["cte_rms"]) for r in data) * 1.12)
    axes[0].set_ylabel("CTE RMS (m)")
    handles, labels = axes[-1].get_legend_handles_labels()
    fig.legend(handles, labels, loc="outside lower center", ncol=4, frameon=False)
    fig.suptitle("Empty course: tracking error vs actuator delay (black x = off road)")
    save(fig, "delay_cte.png")


def eval_plot():
    data = rows("eval")
    fig, axes = plt.subplots(1, 3, figsize=(11, 3.6), layout="constrained")
    delays = [0, .1, .2, .3]
    for safety, label, marker, color in (("0", "Controller", "o", "#0072b2"),
                                        ("1", "Controller + safety", "s", "#d55e00")):
        for ax, metric, unit in zip(axes, ("cte_rms", "jerk_max_settled", "lat_acc_max"),
                                    ("CTE RMS (m)", "Settled peak jerk (m/s³)", "Peak lateral acceleration (m/s²)")):
            values = [statistics.median(float(r[metric]) for r in data
                      if r["safety"] == safety and float(r["delay"]) == d) for d in delays]
            ax.plot(delays, values, marker=marker, label=label, color=color)
            ax.set(xlabel="Actuator delay (s)", ylabel=unit, xticks=delays)
            ax.set_ylim(bottom=0)
            ax.grid(alpha=.2)
    axes[0].legend(frameon=False)
    fig.suptitle("Traffic course: medians over four eval seeds (includes failed runs)")
    save(fig, "eval_safety.png")


if __name__ == "__main__":
    delay_plot()
    eval_plot()
