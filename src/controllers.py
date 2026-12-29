"""Decide how hard to brake.

A controller has one method, called once per sensor cycle:

    step(t, measurement, ego_speed) -> requested deceleration in m/s^2 (0 = no braking)

`measurement` is a src.sensors.Measurement, or None if the car ahead was not seen.

The AEB has two parts: a trigger judges how dangerous this moment is, and a state
machine turns that into a steady decision. Reasons for all values: docs/decisions.md
"""
from enum import IntEnum

FULL_BRAKING = 9.0         # m/s^2
MIN_CLOSING_SPEED = 1.0    # m/s, below this the danger is small and mostly noise
RELEASE_OPENING = 1.0      # m/s, the gap must grow this fast before we let go
MAX_LOST = 0.5             # s, keep braking this long without a target


class Danger(IntEnum):
    NONE = 0
    WARN = 1
    BRAKE = 2


class State(IntEnum):
    IDLE = 0
    WARNING = 1
    BRAKING = 2
    RELEASED = 3


class NoBraking:
    """Baseline: what happens without any system."""

    def step(self, t, measurement, ego_speed):
        return 0.0


def clearly_closing(m):
    """Fast enough, and at least two standard deviations away from zero."""
    return m.closing >= MIN_CLOSING_SPEED and m.closing >= 2 * m.closing_std


class TTCTrigger:
    """Danger when the time until contact, at the current speeds, gets short."""

    def __init__(self, brake=1.5, warn_earlier=1.0):
        self.brake = brake                 # s
        self.warn = brake + warn_earlier   # s

    def danger(self, m):
        if not clearly_closing(m):
            return Danger.NONE
        ttc = m.distance / m.closing
        if ttc < self.brake:
            return Danger.BRAKE
        return Danger.WARN if ttc < self.warn else Danger.NONE


class RequiredDecelTrigger:
    """Danger when stopping the approach within the distance left needs hard braking."""

    def __init__(self, brake=5.0, warn_factor=0.6):
        self.brake = brake                # m/s^2
        self.warn = brake * warn_factor   # m/s^2

    def danger(self, m):
        if not clearly_closing(m):
            return Danger.NONE
        required = m.closing**2 / (2 * max(m.distance, 0.01))
        if required > self.brake:
            return Danger.BRAKE
        return Danger.WARN if required > self.warn else Danger.NONE


class BrakeStateMachine:
    """idle -> warning -> braking -> released.

    Once braking, the trigger is ignored: only the end of the danger releases the
    brake. Otherwise braking would lower the danger, release the brake, and start again.
    """

    def __init__(self):
        self.state = State.IDLE
        self.last_seen = 0.0

    def step(self, t, visible, danger, closing, ego_speed):
        if visible:
            self.last_seen = t

        if self.state == State.BRAKING:
            opening = visible and closing <= -RELEASE_OPENING
            lost = t - self.last_seen >= MAX_LOST - 1e-9
            if opening or lost or ego_speed <= 0:
                self.state = State.RELEASED
        elif visible and danger == Danger.BRAKE:
            self.state = State.BRAKING
        elif visible and danger == Danger.WARN:
            self.state = State.WARNING
        else:
            self.state = State.IDLE
        return self.state


class AEB:
    def __init__(self, trigger=None, machine=None):
        self.trigger = trigger or TTCTrigger()
        self.machine = machine or BrakeStateMachine()

    def step(self, t, measurement, ego_speed):
        if measurement is None:
            state = self.machine.step(t, False, Danger.NONE, 0.0, ego_speed)
        else:
            danger = self.trigger.danger(measurement)
            state = self.machine.step(t, True, danger, measurement.closing, ego_speed)
        return FULL_BRAKING if state == State.BRAKING else 0.0
