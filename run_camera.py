"""Replay Project 1's real camera errors, and compare the result with a perfect sensor.

Needs Project 1's outputs/tracks_*.csv in data/.

python run_camera.py
"""
import csv
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from src.camera_errors import load_sequences
from src.controllers import AEB, RequiredDecelTrigger, TTCTrigger
from src.plot_style import AQUA, BLUE, ORANGE, plt
from src.scenarios import KMH, lane_change_set, standard_set
from src.sensors import CameraSensor
from src.simulate import simulate
from src.stats import bootstrap_mean, wilson

SCENARIOS = standard_set() + lane_change_set()
CREEP = 5 * KMH   # contacts slower than this are also counted separately
WORKERS = 4       # processes, since the runs don't depend on each other
EARLY = 2.5       # s, braking before this true TTC is earlier than even the warning should come


def shuffled(ratios, seed):
    """The same errors in random order: what independent noise in each frame would look like."""
    return np.random.default_rng(seed).permutation(ratios)


def ttc_at_braking(r):
    _, gap, ego, lead, _ = min(r.history, key=lambda h: abs(h[0] - r.brake_time))
    return gap / (ego - lead) if ego - lead > 0.1 else np.inf


def run_one_sensor(job):
    """All scenarios with one track. None as the track means a perfect sensor."""
    trigger, ratios = job
    row = []
    for s in SCENARIOS:
        r = simulate(s, AEB(trigger()), None if ratios is None else CameraSensor(ratios))
        braked = r.brake_time is not None
        row.append((r.collided, r.impact_speed / KMH, braked and not s.must_brake,
                    ttc_at_braking(r) if braked else np.nan))
    return row


class Runs:
    """All scenarios with all tracks of one kind. Arrays have one row per track."""

    def __init__(self, name, trigger, tracks, pool):
        self.name = name
        self.must = np.array([s.must_brake for s in SCENARIOS])
        rows = np.array(list(pool.map(run_one_sensor, [(trigger, t) for t in tracks], chunksize=4)), dtype=float)
        self.crash, self.impact = rows[..., 0].astype(bool), rows[..., 1]
        self.alarm, self.brake_ttc = rows[..., 2].astype(bool), rows[..., 3]

    def summary(self):
        crash, impact = self.crash[:, self.must], self.impact[:, self.must]
        if len(crash) == 1:  # no randomness, so no interval
            rate = f"{crash.mean():.1%}"
            speed = f"{impact.mean():.1f} km/h"
            alarm = f"{self.alarm[:, ~self.must].mean():.1%}"
        else:
            rate = "{:.1%} ({:.1%}-{:.1%})".format(*bootstrap_mean(crash))
            speed = "{:.1f} km/h ({:.1f}-{:.1f})".format(*bootstrap_mean(impact))
            alarm = "{:.1%} ({:.1%}-{:.1%})".format(*bootstrap_mean(self.alarm[:, ~self.must]))
        creep = (crash & (impact < CREEP / KMH)).mean()
        never = np.isnan(self.brake_ttc[:, self.must]).mean()
        early = (self.brake_ttc[:, self.must] > EARLY).mean()
        return f"| {self.name} | {rate} | {creep:.1%} | {speed} | {alarm} | {early:.1%} | {never:.1%} |"


def rate_with_interval(hits):
    return hits.mean() * 100, *(100 * b for b in wilson(int(hits.sum()), len(hits)))


def draw(ax, x, perfect, filtered, camera):
    ax.plot(x, perfect, color=BLUE, marker="o", ms=6, label="Perfect sensor", zorder=3)
    ax.plot(x, filtered, color=AQUA, marker="^", ms=6, ls="--", label="Perfect distance, but through the filter", zorder=3)
    middle, low, high = np.array([rate_with_interval(c) for c in camera]).T
    ax.fill_between(x, low, high, color=ORANGE, alpha=0.2, lw=0, label="95% confidence interval")
    ax.plot(x, middle, color=ORANGE, marker="s", ms=6, label="Real camera errors", zorder=3)
    ax.set_ylim(-4, 104)


def key_chart(perfect, filtered, camera, n):
    kinds = {"CCRs": "Car ahead stands still", "CCRm": "Car ahead drives 20 km/h", "CCRb": "Car ahead brakes, 1 s gap"}
    fig, axes = plt.subplots(1, 3, figsize=(12, 4), sharey=True)
    for ax, (kind, title) in zip(axes, kinds.items()):
        columns = [i for i, s in enumerate(SCENARIOS) if s.name.startswith(kind)]
        speeds = [int(SCENARIOS[i].name.split()[1]) for i in columns]
        draw(ax, speeds, perfect.crash[0, columns] * 100, filtered.crash[0, columns] * 100,
             camera.crash[:, columns].T)
        ax.set(title=title, xlabel="Our speed (km/h)", xticks=speeds)
    axes[0].set_ylabel("Crash rate (%)")
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="upper center", ncols=4, bbox_to_anchor=(0.5, 0.0))
    fig.suptitle(f"Crash rate by speed, braking at TTC < 1.5 s ({n} real camera tracks per point)", x=0.07, ha="left")
    fig.tight_layout()
    fig.savefig("docs/crash_rate.png")


def alarm_chart(perfect, camera):
    """False alarms by how late the driver changes lane, averaged over the five speed pairs."""
    late = np.array([4 - s.leaves_at if s.leaves_at is not None else np.nan for s in SCENARIOS])
    x = sorted(set(late[~np.isnan(late)]))
    fig, ax = plt.subplots(figsize=(7, 4.2))
    ax.plot(x, [perfect.alarm[0, late == v].mean() * 100 for v in x], color=BLUE, marker="o", ms=6,
            label="Perfect sensor", zorder=3)
    middle, low, high = np.array([bootstrap_mean(camera.alarm[:, late == v]) for v in x]).T * 100
    ax.fill_between(x, low, high, color=ORANGE, alpha=0.2, lw=0, label="95% confidence interval")
    ax.plot(x, middle, color=ORANGE, marker="s", ms=6, label="Real camera errors", zorder=3)
    ax.set(xlabel="TTC when the driver changes lane (s)", ylabel="False alarms (%)", ylim=(-4, 104),
           title="False alarms when the driver changes lane, braking at TTC < 1.5 s")
    ax.legend(loc="upper right")
    fig.savefig("docs/false_alarms.png")


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    sequences = load_sequences()
    if not sequences:
        sys.exit("No tracks found. Copy Project 1's outputs/tracks_*.csv into data/ first.")
    drives = sorted({drive for drive, _ in sequences})
    ratios = list(sequences.values())
    print(f"{len(ratios)} tracks: " + ", ".join(f"{sum(d == drive for d, _ in sequences)} from {drive}" for drive in drives))
    everything = np.concatenate(ratios)
    print(f"Frames not seen: {np.isnan(everything).mean():.1%}. "
          f"Median ratio of a track: {np.median([np.nanmedian(r) for r in ratios]):.2f}\n")

    ones = [np.ones(30)]
    mixed = [shuffled(r, i) for i, r in enumerate(ratios)]
    with ProcessPoolExecutor(WORKERS) as pool:
        runs = [Runs(name, trigger, tracks, pool) for name, trigger, tracks in [
            ("TTC, perfect sensor", TTCTrigger, [None]),
            ("TTC, perfect distance through the filter", TTCTrigger, ones),
            ("TTC, camera", TTCTrigger, ratios),
            ("TTC, camera errors in random order", TTCTrigger, mixed),
            ("Required deceleration, perfect sensor", RequiredDecelTrigger, [None]),
            ("Required deceleration, perfect distance through the filter", RequiredDecelTrigger, ones),
            ("Required deceleration, camera", RequiredDecelTrigger, ratios),
        ]]
    print("| System | Crash rate | of these below 5 km/h | Mean impact speed, 0 if avoided | False alarms | "
          "Braked before TTC 2.5 s | Never braked |\n|---|---|---|---|---|---|---|")
    for run in runs:
        print(run.summary())

    perfect, filtered, cam = runs[:3]
    print("\n| Drive | Tracks | Crash rate | False alarms |\n|---|---|---|---|")
    drive_of = np.array([drive for drive, _ in sequences])
    for drive in drives:
        rows = drive_of == drive
        print(f"| {drive} | {rows.sum()} | {cam.crash[rows][:, cam.must].mean():.1%} | "
              f"{cam.alarm[rows][:, ~cam.must].mean():.1%} |")

    print("\n| Scenario | Perfect | Through the filter | Camera crash rate (95% interval) | Camera mean impact, 0 if avoided |\n|---|---|---|---|---|")
    for i, s in enumerate(SCENARIOS):
        if s.must_brake:
            rate, low, high = rate_with_interval(cam.crash[:, i])
            before, after = (f"crash at {x.impact[0, i]:.0f} km/h" if x.crash[0, i] else "ok" for x in (perfect, filtered))
            print(f"| {s.name} | {before} | {after} | {rate:.0f}% ({low:.0f}-{high:.0f}%) | {cam.impact[:, i].mean():.1f} km/h |")
    follow = [i for i, s in enumerate(SCENARIOS) if s.name.startswith("Follow")]
    print("\nFalse alarms while following: " + ", ".join(
        f"{SCENARIOS[i].name.split()[1]} km/h {cam.alarm[:, i].mean():.0%}" for i in follow))

    key_chart(perfect, filtered, cam, len(ratios))
    alarm_chart(perfect, cam)
    Path("outputs").mkdir(exist_ok=True)
    with open("outputs/camera_runs.csv", "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["drive", "track", "scenario", "crashed", "impact_kmh", "false_alarm", "ttc_at_braking_s"])
        for row, (drive, track) in enumerate(sequences):
            for i, s in enumerate(SCENARIOS):
                writer.writerow([drive, track, s.name, cam.crash[row, i], round(cam.impact[row, i], 1),
                                 cam.alarm[row, i], round(cam.brake_ttc[row, i], 2)])


if __name__ == "__main__":
    main()
