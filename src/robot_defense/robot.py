"""Robot motion, reference path and sensors."""

import numpy as np

from .config import Config

BEACONS = np.array([[-4.0, -3.0], [4.0, -3.0], [4.0, 3.0], [-4.0, 3.0]])


def wrap(angle):
    """Wrap an angle to [-pi, pi)."""
    return (angle + np.pi) % (2 * np.pi) - np.pi


def reference(t: float, config: Config) -> np.ndarray:
    """Point on the figure of eight at time t."""
    phase = 2 * np.pi * t / config.path_period
    return np.array([config.path_width * np.sin(phase), config.path_height * np.sin(2 * phase)])


def initial_state(config: Config) -> np.ndarray:
    """State [x, y, heading, speed, turn rate] on the path, at rest."""
    ahead = reference(0.1, config)
    return np.array([0.0, 0.0, np.arctan2(ahead[1], ahead[0]), 0.0, 0.0])


def motion(state: np.ndarray, command: np.ndarray, config: Config) -> np.ndarray:
    """One step of the unicycle model with first-order motor response."""
    x, y, heading, speed, turn = state
    dt, lag = config.dt, config.dt / config.motor_time_constant
    return np.array(
        [
            x + speed * np.cos(heading) * dt,
            y + speed * np.sin(heading) * dt,
            wrap(heading + turn * dt),
            speed + lag * (command[0] - speed),
            turn + lag * (command[1] - turn),
        ]
    )


def measure_beacon(state: np.ndarray, beacon: np.ndarray) -> np.ndarray:
    """Range and bearing from the robot to a beacon."""
    dx, dy = beacon - state[:2]
    return np.array([np.hypot(dx, dy), wrap(np.arctan2(dy, dx) - state[2])])


def steer(estimate: np.ndarray, t: float, config: Config) -> np.ndarray:
    """Operator-side path tracking: drive towards a point slightly ahead."""
    target = reference(t + 1.0, config)
    dx, dy = target - estimate[:2]
    error = wrap(np.arctan2(dy, dx) - estimate[2])
    speed = min(np.hypot(dx, dy), config.max_speed) * max(np.cos(error), 0.0)
    return np.array([speed, np.clip(2.0 * error, -config.max_turn_rate, config.max_turn_rate)])
