"""Read-only confirmation of active controller, holding state and standstill."""
import math
import threading
import time


class ArmIdleEvidence:
    def __init__(self, feedback_age, controller_age, *, clock=time.monotonic):
        self.clock, self.feedback_age, self.controller_age = clock, feedback_age, controller_age
        self.lock = threading.RLock()
        self.controllers_at = self.rolling_at = -math.inf
        self.confirmed_at = self.confirmed_since = -math.inf
        self.jtc_active = self.rolling_active = False
        self.rolling = None

    def confirm_standstill(self, success, requested_at):
        with self.lock:
            self.confirmed_since = requested_at if success else -math.inf
            self.confirmed_at = self.clock()

    def rolling_state(self, message):
        with self.lock:
            self.rolling, self.rolling_at = message, self.clock()

    def idle(self, expected_joints, since):
        with self.lock:
            now = self.clock()
            return bool(expected_joints and self.rolling_active and not self.jtc_active
                        and now - self.controllers_at <= self.controller_age
                        and self.confirmed_since > since
                        and now - self.confirmed_at <= self.feedback_age
                        and self.rolling is not None and self.rolling.state == self.rolling.HOLDING
                        and now - self.rolling_at <= self.feedback_age and self.rolling_at > since)
