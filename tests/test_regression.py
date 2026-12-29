"""Fail if the system gets worse than it was when the README was written.

The real tracks are not in the repository, so the camera part uses synthetic errors with
a fixed seed. They only guard against changes. No result in the README comes from them.
"""
import numpy as np
import pytest

from src.controllers import AEB, RequiredDecelTrigger, TTCTrigger
from src.scenarios import lane_change_set, standard_set
from src.sensors import CameraSensor
from src.simulate import simulate


@pytest.mark.parametrize("trigger, max_crashes, max_alarms", [
    (TTCTrigger, 4, 10),
    (RequiredDecelTrigger, 12, 4),
])
def test_perfect_sensor(trigger, max_crashes, max_alarms):
    results = [simulate(s, AEB(trigger())) for s in standard_set() + lane_change_set()]
    assert sum(r.collided for r in results) <= max_crashes
    assert sum(not r.passed for r in results if not r.scenario.must_brake) <= max_alarms


def test_ttc_avoids_every_crash_it_did_before():
    crashed = {s.name for s in standard_set() if simulate(s, AEB()).collided}
    assert crashed <= {"CCRs 70", "CCRs 80", "CCRb 70", "CCRb 80"}


def synthetic_ratios(seed, frames=60):
    """A constant scale, errors related from frame to frame, and 10% missing frames."""
    rng = np.random.default_rng(seed)
    error = np.zeros(frames)
    for i in range(1, frames):
        error[i] = 0.65 * error[i - 1] + rng.normal(0, 0.1 * np.sqrt(1 - 0.65**2))
    ratios = rng.uniform(0.95, 1.3) * (1 + error)
    ratios[rng.random(frames) < 0.1] = np.nan
    ratios[0] = 1.1
    return ratios


def test_synthetic_camera_errors():
    results = [simulate(s, AEB(), CameraSensor(synthetic_ratios(seed)))
               for seed in range(20) for s in standard_set()]
    crash_rate = np.mean([r.collided for r in results if r.scenario.must_brake])
    alarm_rate = np.mean([not r.passed for r in results if not r.scenario.must_brake])
    assert 0.20 < crash_rate <= 0.33   # was 0.305. Below the perfect sensor's 0.20 would be too good
    assert alarm_rate <= 0.15          # was 0.125
