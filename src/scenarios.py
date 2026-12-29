"""Test cases: how fast we drive, how far away the car ahead is, and what it does.

The three collision cases are modelled on the car-to-car rear tests in Euro NCAP's
"Crash Avoidance: Frontal Collisions" protocol v1.0 (March 2025). They are simplified:
straight road, full overlap, no driver. This is not an official test.
"""
from dataclasses import dataclass

KMH = 1 / 3.6  # km/h to m/s


@dataclass(frozen=True)
class Scenario:
    name: str
    ego_speed: float            # m/s
    lead_speed: float           # m/s, at the start
    gap: float                  # m, bumper to bumper, at the start
    lead_decel: float = 0.0     # m/s^2, positive when braking
    brake_start: float = 1.0    # s, when the lead car starts braking
    brake_ramp: float = 1.0     # s, until it reaches lead_decel
    must_brake: bool = True     # False: any braking is a false alarm
    leaves_at: float | None = None  # s, when we change lane and the car ahead is gone

    def lead_decel_at(self, t):
        ramp = min(max((t - self.brake_start) / self.brake_ramp, 0.0), 1.0)
        return self.lead_decel * ramp


def stationary(ego_kmh):
    """CCRs: the car ahead stands still. Starts 4 s before impact."""
    v = ego_kmh * KMH
    return Scenario(f"CCRs {ego_kmh}", v, 0.0, gap=4 * v)


def slower(ego_kmh, lead_kmh=20):
    """CCRm: the car ahead drives at a constant, lower speed. Starts 4 s before impact."""
    v, lead = ego_kmh * KMH, lead_kmh * KMH
    return Scenario(f"CCRm {ego_kmh}", v, lead, gap=4 * (v - lead))


def braking(kmh, headway=1.0, lead_decel=4.0):
    """CCRb: both drive at the same speed, `headway` seconds apart, then the lead car brakes."""
    v = kmh * KMH
    return Scenario(f"CCRb {kmh}", v, v, gap=headway * v, lead_decel=lead_decel)


def following(kmh, headway=1.5):
    """Normal driving behind another car. The system must stay quiet."""
    v = kmh * KMH
    return Scenario(f"Follow {kmh}", v, v, gap=headway * v, must_brake=False)


def lane_change(ego_kmh, lead_kmh, ttc):
    """The driver approaches a slower car and changes lane at the last moment, at this TTC.

    Starts 4 s before impact, like CCRm. The driver has it under control, so any
    braking is a false alarm.
    """
    v, lead = ego_kmh * KMH, lead_kmh * KMH
    return Scenario(f"Lane change {ego_kmh}/{lead_kmh} at {ttc:g} s", v, lead, gap=4 * (v - lead),
                    must_brake=False, leaves_at=4 - ttc)


def lane_change_set():
    """Town to motorway, from very late (1 s) to relaxed (3 s). An assumed grid, not driver data."""
    return [lane_change(ego, lead, ttc)
            for ego, lead in [(50, 20), (70, 30), (80, 50), (100, 60), (130, 80)]
            for ttc in (1.0, 1.25, 1.5, 1.75, 2.0, 2.25, 2.5, 2.75, 3.0)]


def standard_set():
    return (
        [stationary(v) for v in range(10, 81, 10)]
        + [slower(v) for v in range(30, 81, 10)]
        + [braking(v) for v in range(30, 81, 10)]
        + [following(v) for v in (30, 50, 80, 130)]
    )
