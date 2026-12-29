"""Run one scenario and record what happened."""
from dataclasses import dataclass, field

from src.sensors import PerfectSensor
from src.vehicle import Brake, Vehicle

DT = 0.01            # s, simulation step
SENSOR_CYCLE = 0.1   # s, 10 Hz like the KITTI camera
MAX_TIME = 40.0      # s
AFTER_LEAVING = 2.0  # s, keep watching after the car ahead has left our lane


@dataclass
class Result:
    scenario: object
    collided: bool = False
    impact_speed: float = 0.0        # m/s, speed difference at contact
    min_gap: float = float("inf")    # m
    min_ttc: float = float("inf")    # s, from the true values
    brake_time: float | None = None  # s, first braking request
    history: list = field(default_factory=list)  # (t, gap, ego speed, lead speed, deceleration)

    @property
    def passed(self):
        if self.collided:
            return False
        return self.scenario.must_brake or self.brake_time is None


def simulate(scenario, controller, sensor=None, brake=Brake()):
    sensor = sensor or PerfectSensor()
    ego = Vehicle(scenario.ego_speed, brake, DT)
    lead_position, lead_speed = scenario.gap, scenario.lead_speed
    every = round(SENSOR_CYCLE / DT)
    request = 0.0
    result = Result(scenario)

    for i in range(round(MAX_TIME / DT)):
        t = i * DT
        in_lane = scenario.leaves_at is None or t < scenario.leaves_at - 1e-9
        if not in_lane and t > scenario.leaves_at + AFTER_LEAVING:
            break
        gap = lead_position - ego.position
        closing = ego.speed - lead_speed

        if in_lane:
            result.min_gap = min(result.min_gap, gap)
            if closing > 0.1:
                result.min_ttc = min(result.min_ttc, max(gap, 0.0) / closing)
        result.history.append((t, gap, ego.speed, lead_speed, ego.decel))

        if in_lane and gap <= 0:
            result.collided, result.impact_speed = True, closing
            break
        if ego.speed == 0:
            break

        # The request is held until the next sensor cycle.
        if i % every == 0:
            measurement = sensor.measure(t, gap, closing) if in_lane else sensor.lost(t)
            request = controller.step(t, measurement, ego.speed)
            if request > 0 and result.brake_time is None:
                result.brake_time = t

        ego.step(request)
        new_lead = max(lead_speed - scenario.lead_decel_at(t) * DT, 0.0)
        lead_position += (lead_speed + new_lead) / 2 * DT
        lead_speed = new_lead

    return result
