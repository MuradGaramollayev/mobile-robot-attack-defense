"""Extended Kalman filter with a chi-square gate on every sensor.

State: [x, y, heading, speed, turn rate]. The prediction uses the command that
the robot accepted. Odometry, gyro and beacons are separate updates, so each
one can be checked against what the others and the motion model say.
"""

import numpy as np
from scipy.stats import chi2

from .config import Config
from .robot import measure_beacon, motion, wrap


class Ekf:
    """Filter state and gate bookkeeping."""

    def __init__(self, state: np.ndarray, config: Config, *, gated: bool):
        self.config = config
        self.state = state.copy()
        self.covariance = np.diag([0.01, 0.01, 0.01, 0.01, 0.01]) ** 2
        self.gated = gated
        self.limits = {n: chi2.ppf(config.gate_probability, n) for n in (1, 2)}
        self.process = (
            np.diag(
                [
                    config.process_position,
                    config.process_position,
                    config.process_heading,
                    config.process_speed,
                    config.process_turn,
                ]
            )
            ** 2
        )

    def predict(self, command: np.ndarray) -> None:
        """Move the estimate one step forward."""
        c = self.config
        _, _, heading, speed, _ = self.state
        lag = c.dt / c.motor_time_constant
        jacobian = np.eye(5)
        jacobian[0, 2], jacobian[0, 3] = -speed * np.sin(heading) * c.dt, np.cos(heading) * c.dt
        jacobian[1, 2], jacobian[1, 3] = speed * np.cos(heading) * c.dt, np.sin(heading) * c.dt
        jacobian[2, 4] = c.dt
        jacobian[3, 3] = jacobian[4, 4] = 1 - lag
        self.state = motion(self.state, command, c)
        self.covariance = jacobian @ self.covariance @ jacobian.T + self.process

    def _update(self, innovation, jacobian, sigma) -> bool:
        innovation = np.atleast_1d(innovation)
        noise = np.diag(np.square(np.atleast_1d(sigma)))
        spread = jacobian @ self.covariance @ jacobian.T + noise
        distance = innovation @ np.linalg.solve(spread, innovation)
        if self.gated and distance > self.limits[innovation.size]:
            return False
        gain = self.covariance @ jacobian.T @ np.linalg.inv(spread)
        self.state = self.state + gain @ innovation
        self.state[2] = wrap(self.state[2])
        self.covariance = (np.eye(5) - gain @ jacobian) @ self.covariance
        return True

    def update_odometry(self, speed: float, turn: float) -> bool:
        """Wheel speed and turn rate. Returns False when the gate rejects them."""
        innovation = np.array([speed, turn]) - self.state[3:]
        sigma = (self.config.odometry_speed, self.config.odometry_turn)
        return self._update(innovation, np.eye(5)[3:], sigma)

    def update_gyro(self, turn: float) -> bool:
        """Turn rate from the IMU."""
        return self._update(turn - self.state[4], np.eye(5)[4:], self.config.gyro_turn)

    def update_beacon(self, beacon: np.ndarray, measurement: np.ndarray) -> bool:
        """Range and bearing to a beacon with a known position."""
        expected = measure_beacon(self.state, beacon)
        dx, dy = beacon - self.state[:2]
        r = expected[0]
        jacobian = np.zeros((2, 5))
        jacobian[0, :2] = -dx / r, -dy / r
        jacobian[1, :3] = dy / r**2, -dx / r**2, -1
        innovation = measurement - expected
        innovation[1] = wrap(innovation[1])
        return self._update(
            innovation, jacobian, (self.config.beacon_range, self.config.beacon_bearing)
        )
