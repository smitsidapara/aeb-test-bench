"""Our car, driving in a straight line, with a brake that reacts like a real one."""
from dataclasses import dataclass


@dataclass(frozen=True)
class Brake:
    """Assumed values for a passenger car on a dry road, not measurements."""
    max_decel: float = 9.0   # m/s^2, limited by tyre grip
    delay: float = 0.2       # s between the request and the first effect
    jerk: float = 30.0       # m/s^3, how fast the braking force changes


class Vehicle:
    def __init__(self, speed, brake=Brake(), dt=0.01):
        self.position = 0.0
        self.speed = speed
        self.decel = 0.0     # actual deceleration, m/s^2, positive when braking
        self.brake = brake
        self.dt = dt
        self._waiting = [0.0] * round(brake.delay / dt)  # requests still in the delay

    def step(self, requested_decel):
        self._waiting.append(min(max(requested_decel, 0.0), self.brake.max_decel))
        target = self._waiting.pop(0)

        change = self.brake.jerk * self.dt
        self.decel += min(max(target - self.decel, -change), change)

        new_speed = max(self.speed - self.decel * self.dt, 0.0)
        self.position += (self.speed + new_speed) / 2 * self.dt
        self.speed = new_speed
