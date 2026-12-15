import numpy as np

from robot_defense.config import Config
from robot_defense.link import Operator, Receiver

KEY = b"test key"
CONFIG = Config()


def receiver(protected=True):
    return Receiver(KEY, CONFIG, protected=protected)


def test_valid_frame_is_accepted():
    robot = receiver()
    assert robot.receive(Operator(KEY).send(np.array([0.1, 0.2])), 0.0)
    assert np.allclose(robot.command, [0.1, 0.2])


def test_forged_modified_and_replayed_frames_are_rejected():
    robot, operator = receiver(), Operator(KEY)
    frame = operator.send(np.array([0.1, 0.0]))
    assert not robot.receive(Operator(b"other key").send(np.array([0.1, 0.0])), 0.0)
    assert not robot.receive(frame[:10] + bytes([frame[10] ^ 1]) + frame[11:], 0.0)
    assert robot.receive(frame, 0.0)
    assert not robot.receive(frame, 0.1)
    assert robot.rejected == {"tag": 2, "replay": 1, "rate": 0}


def test_flooding_with_forged_frames_does_not_block_the_operator():
    robot, operator = receiver(), Operator(KEY)
    for _ in range(1000):
        robot.receive(bytes(56), 0.0)
    assert robot.receive(operator.send(np.zeros(2)), 0.0)


def test_rate_limit_applies_to_authentic_frames():
    robot, operator = receiver(), Operator(KEY)
    accepted = sum(robot.receive(operator.send(np.zeros(2)), 0.0) for _ in range(100))
    assert accepted == CONFIG.command_rate_limit


def test_speed_steps_are_limited():
    robot = receiver()
    robot.receive(Operator(KEY).send(np.array([50.0, -50.0])), 0.0)
    assert np.allclose(robot.command, [CONFIG.max_speed_step, -CONFIG.max_turn_step])


def test_unprotected_receiver_trusts_everything():
    robot = receiver(protected=False)
    assert robot.receive(Operator(b"other key").send(np.array([0.5, 0.0])), 0.0)
