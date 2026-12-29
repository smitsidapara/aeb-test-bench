"""Check the triggers by hand calculation, and every state change of the state machine."""
import pytest

from src.controllers import (AEB, FULL_BRAKING, BrakeStateMachine, Danger, RequiredDecelTrigger,
                             State, TTCTrigger)
from src.scenarios import braking, lane_change, slower, stationary
from src.sensors import Measurement
from src.simulate import simulate


@pytest.mark.parametrize("distance, danger", [(26, Danger.NONE), (24, Danger.WARN), (14, Danger.BRAKE)])
def test_ttc_trigger(distance, danger):
    assert TTCTrigger(brake=1.5).danger(Measurement(distance, 10)) == danger  # TTC = distance / 10


@pytest.mark.parametrize("distance, danger", [(17, Danger.NONE), (15, Danger.WARN), (9, Danger.BRAKE)])
def test_required_decel_trigger(distance, danger):
    # 10^2 / (2 d): 2.9, 3.3 and 5.6 m/s^2
    assert RequiredDecelTrigger(brake=5).danger(Measurement(distance, 10)) == danger


@pytest.mark.parametrize("trigger", [TTCTrigger(), RequiredDecelTrigger()])
def test_no_danger_unless_clearly_closing(trigger):
    assert trigger.danger(Measurement(0.05, 0.9)) == Danger.NONE              # too slow
    assert trigger.danger(Measurement(5, 10, closing_std=6)) == Danger.NONE   # too uncertain
    assert trigger.danger(Measurement(5, 10, closing_std=4)) == Danger.BRAKE
    assert trigger.danger(Measurement(5, -10)) == Danger.NONE                 # opening


def test_a_scale_error_cancels_in_ttc_but_not_in_required_decel():
    true, too_far = Measurement(12, 10), Measurement(12 * 1.3, 10 * 1.3)
    assert TTCTrigger().danger(true) == TTCTrigger().danger(too_far) == Danger.BRAKE
    # 4.2 m/s^2 becomes 5.4: the car seems further away, but braking starts earlier.
    assert RequiredDecelTrigger().danger(true) == Danger.WARN
    assert RequiredDecelTrigger().danger(too_far) == Danger.BRAKE


def run(steps, machine=None):
    """steps: (visible, danger, closing, ego speed), one every 0.1 s."""
    machine = machine or BrakeStateMachine()
    return [machine.step(i / 10, *step) for i, step in enumerate(steps)]


NONE, WARN, BRAKE = (True, Danger.NONE, 5, 20), (True, Danger.WARN, 5, 20), (True, Danger.BRAKE, 5, 20)
LOST, OPENING = (False, Danger.NONE, 0, 20), (True, Danger.NONE, -1.5, 20)


@pytest.mark.parametrize("before, step, after", [
    ([NONE], NONE, State.IDLE),
    ([NONE], WARN, State.WARNING),
    ([NONE], BRAKE, State.BRAKING),
    ([WARN], BRAKE, State.BRAKING),
    ([WARN], NONE, State.IDLE),
    ([WARN], LOST, State.IDLE),
    ([BRAKE], NONE, State.BRAKING),                                 # the danger fell, but hold
    ([BRAKE], (True, Danger.NONE, -0.5, 20), State.BRAKING),        # opening too slowly
    ([BRAKE], OPENING, State.RELEASED),
    ([BRAKE], (True, Danger.BRAKE, 5, 0), State.RELEASED),          # we stand still
    ([BRAKE], LOST, State.BRAKING),                                 # a short gap
    ([BRAKE] + [LOST] * 4, LOST, State.RELEASED),                   # gone for 0.5 s
    ([BRAKE] + [LOST] * 4 + [NONE], LOST, State.BRAKING),           # seen again: count from zero
    ([BRAKE, OPENING], NONE, State.IDLE),
    ([BRAKE, OPENING], WARN, State.WARNING),
    ([BRAKE, OPENING], BRAKE, State.BRAKING),                       # danger is back
])
def test_state_changes(before, step, after):
    assert run(before + [step])[-1] == after


def test_never_starts_braking_without_a_target():
    assert run([(False, Danger.BRAKE, 5, 20)] * 5) == [State.IDLE] * 5


def test_only_the_braking_state_brakes():
    aeb = AEB()
    assert aeb.step(0.0, None, 20) == 0
    assert aeb.step(0.1, Measurement(40, 20), 20) == 0              # TTC 2 s: warning
    assert aeb.step(0.2, Measurement(20, 20), 20) == FULL_BRAKING   # TTC 1 s


@pytest.mark.parametrize("scenario", [stationary(50), slower(80), braking(50)])
def test_brakes_once_and_does_not_flutter(scenario):
    requests = []

    class Recorder(AEB):
        def step(self, *args):
            requests.append(super().step(*args))
            return requests[-1]

    assert simulate(scenario, Recorder()).passed
    first_stop = [b for a, b in zip(requests, requests[1:]) if a != b]
    assert first_stop.count(FULL_BRAKING) == 1


def test_lane_change_removes_the_car_ahead():
    assert simulate(lane_change(80, 50, ttc=2.5), AEB()).passed
    late = simulate(lane_change(80, 50, ttc=1.0), AEB())
    assert not late.collided and not late.passed
    assert late.history[-1][4] < 9  # the brake is let go again
