"""Find the limits with a perfect sensor: speed, starting distance, wet road, and the threshold.

python sweep.py
"""
import csv
import sys
from pathlib import Path

import numpy as np
from matplotlib.colors import ListedColormap
from matplotlib.patches import Patch

from src.controllers import AEB, RequiredDecelTrigger, TTCTrigger
from src.plot_style import BLUE, INK, ORANGE, plt
from src.scenarios import KMH, Scenario, lane_change_set, standard_set
from src.simulate import simulate
from src.vehicle import Brake

SPEEDS = range(10, 131, 5)   # km/h
GAPS = range(5, 101, 5)      # m
ROADS = {"Dry road, 9 m/s²": Brake(), "Wet road, 5 m/s²": Brake(max_decel=5.0)}
AVOIDED, SLOWER, FAILED = 0, 1, 2
OUTCOMES = {AVOIDED: "Crash avoided", SLOWER: "Crash, but at least 10% slower", FAILED: "Crash at almost full speed"}
COLOURS = ["#dbe9fb", "#6ba6ea", "#12407a"]


def outcome(result):
    if not result.collided:
        return AVOIDED
    return SLOWER if result.impact_speed <= 0.9 * result.scenario.ego_speed else FAILED


def physical_limit(speed, brake):
    """Distance needed if full braking is requested at the very start."""
    dead_time = brake.delay + brake.max_decel / brake.jerk / 2
    return speed * dead_time + speed**2 / (2 * brake.max_decel)


def limits():
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.6), sharey=True)
    rows = []
    for ax, (road, brake) in zip(axes, ROADS.items()):
        grid = np.zeros((len(GAPS), len(SPEEDS)), int)
        for i, gap in enumerate(GAPS):
            for j, kmh in enumerate(SPEEDS):
                r = simulate(Scenario(f"{kmh} km/h, {gap} m", kmh * KMH, 0.0, gap), AEB(), brake=brake)
                grid[i, j] = outcome(r)
                rows.append([road, kmh, gap, OUTCOMES[grid[i, j]], round(r.impact_speed / KMH, 1)])
        ax.pcolormesh(SPEEDS, GAPS, grid, cmap=ListedColormap(COLOURS), vmin=0, vmax=2,
                      edgecolors="white", linewidth=0.8)
        v = np.linspace(10, 132, 100)
        ax.plot(v, physical_limit(v * KMH, brake), color=INK, ls="--", lw=1.5)
        ax.set(title=road, xlabel="Our speed (km/h)", ylim=(2.5, 102.5), xlim=(7.5, 132.5))
        ax.grid(False)
        counts = [int((grid == k).sum()) for k in OUTCOMES]
        print(f"| {road} | " + " | ".join(f"{c} ({c / grid.size:.0%})" for c in counts) + " |")
    axes[0].set_ylabel("Distance when the car ahead appears (m)")
    handles = [Patch(color=c, label=n) for c, n in zip(COLOURS, OUTCOMES.values())]
    handles.append(plt.Line2D([], [], color=INK, ls="--", lw=1.5, label="Needed if braking starts at once"))
    fig.legend(handles=handles, loc="upper center", ncols=4, bbox_to_anchor=(0.5, 0.01))
    fig.suptitle("Standing car ahead, braking at TTC < 1.5 s, perfect sensor", x=0.07, ha="left")
    fig.savefig("docs/limits.png")
    with open("outputs/limits.csv", "w", newline="", encoding="utf-8") as f:
        csv.writer(f).writerows([["road", "speed_kmh", "gap_m", "outcome", "impact_kmh"], *rows])


def threshold_tradeoff():
    crash_cases = [s for s in standard_set() if s.must_brake]
    quiet_cases = [s for s in standard_set() if not s.must_brake] + lane_change_set()
    sweeps = [
        ("TTC", TTCTrigger, np.round(np.arange(0.6, 3.01, 0.1), 1), 1.5, " s", BLUE, "o", {1.0: (-24, -4), 1.5: (12, 2), 2.0: (-4, 9), 3.0: (0, 9)}),
        ("Required deceleration", RequiredDecelTrigger, np.arange(1.0, 8.51, 0.5), 5.0, " m/s²", ORANGE, "s",
         {1.0: (-10, -17), 2.0: (-10, -17), 3.0: (7, 7), 5.0: (8, 9)}),
    ]
    fig, ax = plt.subplots(figsize=(7.5, 5))
    for name, trigger, thresholds, chosen, unit, colour, marker, labels in sweeps:
        points = []
        for th in thresholds:
            crashes = sum(simulate(s, AEB(trigger(th))).collided for s in crash_cases)
            alarms = sum(not simulate(s, AEB(trigger(th))).passed for s in quiet_cases)
            points.append((alarms / len(quiet_cases) * 100, crashes / len(crash_cases) * 100))
            print(f"| {name} | {th:g}{unit} | {crashes} of {len(crash_cases)} | {alarms} of {len(quiet_cases)} |")
        x, y = np.array(points).T
        ax.plot(x, y, color=colour, marker=marker, ms=5, label=name)
        for th, px, py in zip(thresholds, x, y):
            if th == chosen:
                ax.plot(px, py, marker, ms=12, color=colour, mec=INK, mew=1.5)
            if th in labels:
                ax.annotate(f"{th:g}{unit}", (px, py), xytext=labels[th], textcoords="offset points",
                            fontsize=9, fontweight="bold" if th == chosen else "normal")
    ax.set(xlabel="False alarms in normal driving and lane changes (% of 49 cases)",
           ylabel="Crashes (% of 20 collision cases)", xlim=(-5, 100), ylim=(-9, 105),
           title="Braking earlier trades crashes for false alarms\n(perfect sensor; large marker: chosen threshold)")
    ax.legend(loc="upper right")
    fig.savefig("docs/threshold_tradeoff.png")


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    Path("outputs").mkdir(exist_ok=True)
    print("| Road | " + " | ".join(OUTCOMES.values()) + " |\n|---|---|---|---|")
    limits()
    print("\n| Trigger | Threshold | Crashes | False alarms |\n|---|---|---|---|")
    threshold_tradeoff()


if __name__ == "__main__":
    main()
