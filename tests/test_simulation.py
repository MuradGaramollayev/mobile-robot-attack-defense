import numpy as np
import pytest

from robot_defense.config import Config
from robot_defense.simulation import simulate

CONFIG = Config()


def test_defence_does_not_disturb_normal_driving():
    run = simulate("none", 0, defended=True)
    assert run.peak_deviation(CONFIG) < 0.2
    assert not run.stopped.any()


@pytest.mark.parametrize("scenario", ["odometry_bias", "command_injection", "command_replay"])
def test_attack_works_without_defence_and_fails_with_it(scenario):
    plain = simulate(scenario, 0, defended=False).peak_deviation(CONFIG)
    safe = simulate(scenario, 0, defended=True).peak_deviation(CONFIG)
    assert plain > 0.4
    assert safe < 0.2


@pytest.mark.parametrize("scenario", ["odometry_and_gyro_bias", "command_blocking"])
def test_robot_stops_when_it_cannot_continue_safely(scenario):
    run = simulate(scenario, 0, defended=True)
    assert run.stopped[-1]
    assert run.distance(CONFIG) < 1.5
    assert run.peak_deviation(CONFIG) < 0.8


def test_medium_bias_ends_in_a_stop_and_not_in_a_runaway():
    # Too small for the odometry gate, large enough to pull the estimate away.
    config = Config(odometry_speed_bias=0.15, odometry_turn_bias=0.0)
    run = simulate("odometry_bias", 0, defended=True, config=config)
    assert run.stopped[-1]
    assert run.peak_deviation(config) < 1.0


def test_runs_are_repeatable():
    first, second = (simulate("gyro_bias", 5, defended=True).truth for _ in range(2))
    assert np.array_equal(first, second)


def test_unknown_scenario():
    with pytest.raises(ValueError, match="unknown"):
        simulate("laser", 0, defended=True)
