"""Runs one scenario with or without the defences."""

from dataclasses import dataclass

import numpy as np

from .config import Config
from .ekf import Ekf
from .link import BODY, Operator, Receiver
from .robot import BEACONS, initial_state, measure_beacon, motion, reference, steer

SCENARIOS = (
    "none",
    "odometry_bias",
    "gyro_bias",
    "odometry_and_gyro_bias",
    "command_injection",
    "command_replay",
    "command_blocking",
)


@dataclass(frozen=True)
class Run:
    """Recorded time series."""

    truth: np.ndarray
    estimate: np.ndarray
    target: np.ndarray
    stopped: np.ndarray
    rejected_frames: int
    rejected_readings: int

    def after(self, config: Config) -> slice:
        """Samples recorded while the attack is active."""
        return slice(round(config.attack_start / config.dt), None)

    def estimation_error(self, config: Config) -> float:
        """RMS distance between estimate and truth during the attack."""
        delta = (self.truth - self.estimate)[self.after(config), :2]
        return float(np.sqrt((delta**2).sum(axis=1).mean()))

    def peak_deviation(self, config: Config) -> float:
        """Largest distance from the planned path while the robot is moving."""
        part = self.after(config)
        delta = np.linalg.norm(self.truth[part, :2] - self.target[part], axis=1)
        return float(delta[~self.stopped[part]].max(initial=0.0))

    def distance(self, config: Config) -> float:
        """Distance driven during the attack."""
        path = self.truth[self.after(config), :2]
        return float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum())


class SafeStop:
    """Stops the robot when it can no longer be steered or localised safely.

    Triggers: no valid command for a while, odometry and gyro both rejected, or
    several beacons in a row rejected (the estimate has left the real pose).
    A lost link clears as soon as a valid command arrives. A sensor failure
    latches, because the robot cannot tell on its own which source to trust.
    """

    def __init__(self, config: Config):
        self._config = config
        self._bad = {"odometry": 0, "gyro": 0, "beacon": 0}
        self._latched = False

    def update(self, now: float, last_command: float, accepted: dict[str, bool]) -> bool:
        """Returns True while the robot must stand still."""
        for name, ok in accepted.items():
            self._bad[name] = 0 if ok else self._bad[name] + 1
        limit = self._config.rejection_limit
        motion_lost = min(self._bad["odometry"], self._bad["gyro"]) >= limit
        if motion_lost or self._bad["beacon"] >= self._config.beacon_rejection_limit:
            self._latched = True
        return self._latched or now - last_command > self._config.command_timeout


def simulate(scenario: str, seed: int, *, defended: bool, config: Config | None = None) -> Run:
    """Simulate one minute of driving. The attack starts at `attack_start`."""
    if scenario not in SCENARIOS:
        raise ValueError(f"unknown scenario: {scenario}")
    c = config or Config()
    rng = np.random.default_rng(seed)
    key = b"simulation key, not a secret"
    operator, receiver = Operator(key), Receiver(key, c, protected=defended)
    truth = initial_state(c)
    ekf = Ekf(truth, c, gated=defended)
    safety = SafeStop(c)
    recorded: list[bytes] = []
    log = {name: [] for name in ("truth", "estimate", "target", "stopped")}
    beacon_every = round(c.beacon_period / c.dt)
    rejected_readings = 0
    stop = False

    for step in range(c.steps):
        now = step * c.dt
        attack = now >= c.attack_start

        # Command link: 20 Hz from the operator, plus whatever the attacker adds
        frame = operator.send(steer(ekf.state, now, c))
        if not (attack and scenario == "command_blocking"):
            receiver.receive(frame, now)
        if not attack:
            recorded.append(frame)
        elif scenario == "command_injection":
            receiver.receive(BODY.pack(2**40 + step, 0.8, 1.2) + bytes(32), now)
        elif scenario == "command_replay":
            receiver.receive(recorded[step % len(recorded)], now)

        command = np.zeros(2) if stop else receiver.command
        truth = motion(truth, command, c)
        truth[3:] += rng.normal(0, (0.01, 0.02))
        ekf.predict(command)

        # Sensors
        odometry = truth[3:] + rng.normal(0, (c.odometry_speed, c.odometry_turn))
        gyro = truth[4] + rng.normal(0, c.gyro_turn)
        if attack and scenario in ("odometry_bias", "odometry_and_gyro_bias"):
            odometry += np.array([c.odometry_speed_bias, c.odometry_turn_bias])
        if attack and scenario in ("gyro_bias", "odometry_and_gyro_bias"):
            gyro += c.gyro_bias
        accepted = {"odometry": ekf.update_odometry(*odometry), "gyro": ekf.update_gyro(gyro)}
        if step % beacon_every == 0:
            beacon = BEACONS[(step // beacon_every) % len(BEACONS)]
            noise = rng.normal(0, (c.beacon_range, c.beacon_bearing))
            measurement = measure_beacon(truth, beacon) + noise
            accepted["beacon"] = ekf.update_beacon(beacon, measurement)

        rejected_readings += sum(not ok for ok in accepted.values())
        stop = defended and safety.update(now, receiver.last_valid, accepted)
        log["truth"].append(truth.copy())
        log["estimate"].append(ekf.state.copy())
        log["target"].append(reference(now, c))
        log["stopped"].append(stop)

    return Run(
        **{name: np.array(values) for name, values in log.items()},
        rejected_frames=sum(receiver.rejected.values()),
        rejected_readings=rejected_readings,
    )
