import numpy as np
import pytest

from robot_defense.config import Config
from robot_defense.ekf import Ekf
from robot_defense.robot import BEACONS, initial_state, measure_beacon, motion, wrap

CONFIG = Config()


def test_wrap():
    assert wrap(np.pi) == pytest.approx(-np.pi)
    assert wrap(3 * np.pi / 2) == pytest.approx(-np.pi / 2)


def test_straight_motion():
    state = np.array([0.0, 0.0, 0.0, 0.5, 0.0])
    for _ in range(20):
        state = motion(state, np.array([0.5, 0.0]), CONFIG)
    assert state[:3] == pytest.approx([0.5, 0.0, 0.0])


def test_beacon_jacobian_matches_finite_differences():
    ekf = Ekf(np.array([0.5, -0.3, 0.7, 0.2, 0.1]), CONFIG, gated=False)
    captured = {}
    ekf._update = lambda innovation, jacobian, sigma: captured.update(j=jacobian) or True
    ekf.update_beacon(BEACONS[2], measure_beacon(ekf.state, BEACONS[2]))
    numeric = np.empty((2, 5))
    for i in range(5):
        shift = np.eye(5)[i] * 1e-6
        numeric[:, i] = (
            measure_beacon(ekf.state + shift, BEACONS[2])
            - measure_beacon(ekf.state - shift, BEACONS[2])
        ) / 2e-6
    assert captured["j"] == pytest.approx(numeric, abs=1e-6)


def test_gate_rejects_outliers_only():
    ekf = Ekf(initial_state(CONFIG), CONFIG, gated=True)
    ekf.predict(np.zeros(2))
    before = ekf.state.copy()
    assert not ekf.update_gyro(2.0)
    assert np.array_equal(before, ekf.state)
    assert ekf.update_gyro(0.01)


def test_update_reduces_uncertainty():
    ekf = Ekf(initial_state(CONFIG), CONFIG, gated=False)
    for _ in range(50):
        ekf.predict(np.zeros(2))
    before = np.trace(ekf.covariance[:2, :2])
    ekf.update_beacon(BEACONS[0], measure_beacon(ekf.state, BEACONS[0]))
    assert np.trace(ekf.covariance[:2, :2]) < before
