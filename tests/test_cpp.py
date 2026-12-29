"""The C++ state machine must make the same decisions as the Python one."""
import random
import sys
from pathlib import Path

import pytest

from src.controllers import AEB, BrakeStateMachine, State, TTCTrigger
from src.scenarios import lane_change_set, standard_set
from src.simulate import simulate

sys.path.insert(0, str(Path(__file__).parents[1] / "cpp"))
aeb_cpp = pytest.importorskip("aeb_cpp", reason="not built, run: python cpp/build.py")


def test_same_states_for_random_inputs():
    rng = random.Random(0)
    visited = set()
    for _ in range(300):
        python, cpp = BrakeStateMachine(), aeb_cpp.BrakeStateMachine()
        for i in range(100):
            step = (i / 10, rng.random() < 0.7, rng.choice([0, 0, 1, 2]),
                    rng.choice([-1.0, rng.uniform(-3, 10)]), rng.choice([0.0, 10.0, 20.0, 30.0]))
            before = python.state
            assert python.step(*step) == cpp.step(*step)
            visited.add((before, python.state))
    # Every allowed state change happened: any state but BRAKING leads to 3 states, BRAKING to 2.
    assert len(visited) == 3 * 3 + 2
    assert (State.BRAKING, State.RELEASED) in visited


def test_same_result_in_every_scenario():
    for scenario in standard_set() + lane_change_set():
        python = simulate(scenario, AEB(TTCTrigger()))
        cpp = simulate(scenario, AEB(TTCTrigger(), aeb_cpp.BrakeStateMachine()))
        assert python.history == cpp.history, scenario.name
