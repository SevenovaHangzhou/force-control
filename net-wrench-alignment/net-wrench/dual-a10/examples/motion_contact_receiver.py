"""Passive ROS 2 contact receiver for the Motion node, independent of the driver."""

import math
import threading
import time
from typing import NamedTuple

from la77_wrench_interfaces.msg import ContactStatus
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


class Observation(NamedTuple):
    left: bool | None
    right: bool | None

    @property
    def both(self):
        return self.left is True and self.right is True


UNKNOWN = Observation(None, None)


class MotionContactReceiver:
    """Call set_running at local gate transitions. read() never waits for ROS."""

    def __init__(self, node, *, timeout_s, topic="/motion/contact/status"):
        if type(timeout_s) not in (float, int) or not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("Provide a positive, finite receive timeout in seconds")
        self._limit = int(timeout_s * 1e9)
        if not self._limit:
            raise ValueError("Receive timeout is below clock resolution")
        self._lock = threading.Lock()
        self._start = None
        self._reset()
        qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE
        )
        self._sub = node.create_subscription(ContactStatus, topic, self._receive, qos)

    def _reset(self):
        self._state = UNKNOWN
        self._last = [0, 0]
        self._received = 0

    def set_running(self, running: bool):
        """Only a local, successful true transition opens a new observation window."""
        with self._lock:
            if running is not True:
                self._start = None
                self._reset()
            elif self._start is None:
                self._reset()
                self._start = time.time_ns()

    def _receive(self, msg):
        with self._lock:
            if self._start is None:
                return
            now = time.time_ns()
            values = [None, None]
            for i, side in enumerate(("left", "right")):
                stamp = getattr(msg, side + "_stamp_ns")
                if (
                    getattr(msg, side + "_valid")
                    and stamp >= self._start
                    and 0 <= now - stamp <= self._limit
                    and stamp > self._last[i]
                ):
                    self._last[i] = stamp
                    values[i] = getattr(msg, side + "_success")
                elif (
                    getattr(msg, side + "_valid")
                    and stamp == self._last[i]
                    and getattr(msg, side + "_success") == self._state[i]
                ):
                    # A repeat may preserve a decision, never revive an invalidated one.
                    values[i] = self._state[i]
            self._state = Observation(*values)
            self._received = time.monotonic_ns()

    def read(self) -> Observation:
        """A single snapshot. None means unknown for that wrist, including timeout."""
        with self._lock:
            if self._start is None or time.monotonic_ns() - self._received > self._limit:
                self._state = UNKNOWN
                return UNKNOWN
            now = time.time_ns()
            self._state = Observation(
                *(
                    value if 0 <= now - stamp <= self._limit else None
                    for value, stamp in zip(self._state, self._last)
                )
            )
            return self._state
