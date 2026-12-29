"""Check the test bench itself against hand calculations. A wrong bench makes every result wrong."""
import pytest

from src.controllers import NoBraking
from src.scenarios import KMH, braking, following, slower, stationary
from src.simulate import simulate
from src.vehicle import Brake, Vehicle


class FullBraking:
    def step(self, t, measurement, ego_speed):
        return 9.0


def test_stopping_distance_matches_the_formula():
    car = Vehicle(speed=20, brake=Brake(max_decel=8, delay=0, jerk=1e9))
    while car.speed > 0:
        car.step(8)
    assert car.position == pytest.approx(20**2 / (2 * 8), rel=0.01)  # v^2 / (2 a)


def test_brake_delay_adds_distance_at_full_speed():
    def distance(delay):
        car = Vehicle(speed=20, brake=Brake(delay=delay))
        while car.speed > 0:
            car.step(9)
        return car.position
    assert distance(0.5) - distance(0) == pytest.approx(20 * 0.5, rel=0.01)


def test_brake_builds_up_with_limited_jerk_and_stops_at_max():
    car = Vehicle(speed=30, brake=Brake(max_decel=9, delay=0, jerk=30))
    for _ in range(10):  # 0.1 s
        car.step(100)
    assert car.decel == pytest.approx(3)
    for _ in range(50):
        car.step(100)
    assert car.decel == pytest.approx(9)


@pytest.mark.parametrize("scenario, impact_kmh", [(stationary(50), 50), (slower(50), 30)])
def test_without_braking_we_hit_after_4_s_at_full_speed_difference(scenario, impact_kmh):
    result = simulate(scenario, NoBraking())
    assert result.collided and not result.passed
    assert result.impact_speed == pytest.approx(impact_kmh * KMH)
    assert result.history[-1][0] == pytest.approx(4, abs=0.02)


def test_lead_car_stops_where_expected():
    # Ramp of 1 s to 4 m/s^2 takes 2 m/s off, then constant braking to standstill.
    v = 50 * KMH
    result = simulate(braking(50, headway=10), NoBraking())
    lead = [(t, speed) for t, _, _, speed, _ in result.history]
    stopped = next(t for t, speed in lead if speed == 0)
    assert stopped == pytest.approx(2 + (v - 2) / 4, abs=0.02)


@pytest.mark.parametrize("scenario", [stationary(80), slower(80), braking(80)])
def test_braking_in_time_avoids_the_crash(scenario):
    assert simulate(scenario, FullBraking()).passed


def test_braking_in_normal_traffic_is_a_failure():
    assert simulate(following(50), NoBraking()).passed
    result = simulate(following(50), FullBraking())
    assert not result.collided and not result.passed
