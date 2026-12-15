"""Command link: plain receiver and authenticated receiver.

Frame: counter (8 bytes) | speed (8) | turn rate (8) | HMAC-SHA-256 tag (32)
"""

import hmac
import struct
from hashlib import sha256

import numpy as np

from .config import Config

BODY = struct.Struct(">Qdd")


class Operator:
    """Sends signed commands. The counter doubles as the nonce."""

    def __init__(self, key: bytes):
        self._key = key
        self._counter = 0

    def send(self, command: np.ndarray) -> bytes:
        """Build the next frame."""
        self._counter += 1
        body = BODY.pack(self._counter, float(command[0]), float(command[1]))
        return body + hmac.new(self._key, body, sha256).digest()


class Receiver:
    """Robot side. With `protected=False` it trusts every frame."""

    def __init__(self, key: bytes, config: Config, *, protected: bool):
        self._key, self._config, self._protected = key, config, protected
        self._last_counter = 0
        self._tokens = config.command_rate_limit
        self._last_refill = 0.0
        self.command = np.zeros(2)
        self.last_valid = 0.0
        self.rejected = {"rate": 0, "tag": 0, "replay": 0}

    def receive(self, frame: bytes, now: float) -> bool:
        """Check one frame and store its command. Returns True when accepted."""
        body, tag = frame[: BODY.size], frame[BODY.size :]
        if self._protected:
            if not hmac.compare_digest(hmac.new(self._key, body, sha256).digest(), tag):
                self.rejected["tag"] += 1
                return False
            counter = BODY.unpack(body)[0]
            if counter <= self._last_counter:
                self.rejected["replay"] += 1
                return False
            # Only authentic frames use up the budget. Otherwise an attacker
            # could lock out the operator by flooding.
            if not self._take_token(now):
                self.rejected["rate"] += 1
                return False
            self._last_counter = counter
        _, speed, turn = BODY.unpack(body)
        self.command = self._limit(np.array([speed, turn]))
        self.last_valid = now
        return True

    def _take_token(self, now: float) -> bool:
        rate = self._config.command_rate_limit
        self._tokens = min(rate, self._tokens + (now - self._last_refill) * rate)
        self._last_refill = now
        if self._tokens < 1:
            return False
        self._tokens -= 1
        return True

    def _limit(self, wanted: np.ndarray) -> np.ndarray:
        c = self._config
        bounds = np.array([c.max_speed, c.max_turn_rate])
        wanted = np.clip(wanted, -bounds, bounds)
        if not self._protected:
            return wanted
        step = np.array([c.max_speed_step, c.max_turn_step])
        return self.command + np.clip(wanted - self.command, -step, step)
