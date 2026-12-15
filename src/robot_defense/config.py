"""Simulation parameters. All values are assumptions for a small indoor robot."""

from dataclasses import dataclass


@dataclass(frozen=True)
class Config:
    """Units: metres, seconds, radians."""

    dt: float = 0.05
    duration: float = 60.0
    attack_start: float = 20.0

    # Robot
    motor_time_constant: float = 0.3
    max_speed: float = 0.8
    max_turn_rate: float = 1.5

    # Reference path: a figure of eight
    path_width: float = 3.0
    path_height: float = 1.5
    path_period: float = 60.0

    # Sensors (standard deviations)
    odometry_speed: float = 0.02
    odometry_turn: float = 0.04
    gyro_turn: float = 0.02
    beacon_range: float = 0.08
    beacon_bearing: float = 0.04
    beacon_period: float = 0.25

    # Filter
    process_position: float = 0.005
    process_heading: float = 0.005
    process_speed: float = 0.015
    process_turn: float = 0.03
    gate_probability: float = 0.999

    # Defence
    command_timeout: float = 0.5
    command_rate_limit: float = 25.0
    max_speed_step: float = 0.2
    max_turn_step: float = 0.5
    rejection_limit: int = 20
    beacon_rejection_limit: int = 3

    # Attack sizes
    odometry_speed_bias: float = 0.3
    odometry_turn_bias: float = 0.4
    gyro_bias: float = 0.4

    @property
    def steps(self) -> int:
        """Number of simulation steps."""
        return round(self.duration / self.dt)
