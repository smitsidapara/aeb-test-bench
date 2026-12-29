"""Run every scenario with both triggers and a perfect sensor, and print a results table.

python run_scenarios.py
"""
import csv
import sys
from pathlib import Path

from src.controllers import AEB, NoBraking, RequiredDecelTrigger, TTCTrigger
from src.scenarios import KMH, lane_change_set, standard_set
from src.simulate import simulate

SYSTEMS = {
    "none": NoBraking,
    "ttc": lambda: AEB(TTCTrigger()),
    "required_decel": lambda: AEB(RequiredDecelTrigger()),
}


def cell(r):
    if r.collided:
        return f"crash at {r.impact_speed / KMH:.0f} km/h"
    if not r.passed:
        return "false alarm"
    return "ok" if not r.scenario.must_brake else f"ok, {r.min_gap:.1f} m left"


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    scenarios = standard_set() + lane_change_set()
    results = {name: [simulate(s, make()) for s in scenarios] for name, make in SYSTEMS.items()}

    print("| Scenario (km/h) | No system | TTC < 1.5 s | Required deceleration > 5 m/s² |\n|---|---|---|---|")
    for scenario, *row in zip(scenarios, *results.values()):
        print(f"| {scenario.name} | " + " | ".join(cell(r) for r in row) + " |")

    print("\n| System | Crashes | Mean impact speed, crashes only | False alarms |\n|---|---|---|---|")
    for name, rs in results.items():
        must = [r for r in rs if r.scenario.must_brake]
        quiet = [r for r in rs if not r.scenario.must_brake]
        crashes = [r.impact_speed / KMH for r in must if r.collided]
        mean = f"{sum(crashes) / len(crashes):.1f} km/h" if crashes else "-"
        print(f"| {name} | {len(crashes)} of {len(must)} | {mean} | "
              f"{sum(not r.passed for r in quiet)} of {len(quiet)} |")

    out = Path("outputs/results.csv")
    out.parent.mkdir(exist_ok=True)
    with out.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["system", "scenario", "passed", "impact_kmh", "min_gap_m", "brake_time_s"])
        for name, rs in results.items():
            for r in rs:
                writer.writerow([name, r.scenario.name, r.passed, round(r.impact_speed / KMH, 1),
                                 round(max(r.min_gap, 0.0), 2),
                                 "" if r.brake_time is None else round(r.brake_time, 2)])


if __name__ == "__main__":
    main()
