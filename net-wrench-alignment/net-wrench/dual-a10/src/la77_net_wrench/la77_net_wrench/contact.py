"""Force-only contact observation. No pose, valve, or trajectory authority."""
from collections import deque
import math


RUNNING = 'end_Cartesian_motion_is_running'
ARMS = ('left', 'right')
MODES = {'auto': 'auto', 'side': 'side', 'horizontal_side': 'side', 'side_suction': 'side',
         'top': 'top', 'top_suction': 'top'}


def resolve_motion(running, arm, mode):
    """Return a complete state only for explicit true and recognized strings."""
    if running is not True or not isinstance(arm, str) or not isinstance(mode, str):
        return None
    arm, mode = arm.strip().lower(), MODES.get(mode.strip().lower())
    if arm not in (*ARMS, 'both') or mode is None:
        return None
    return arm, mode


def positive(value, label):
    if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
        raise ValueError(label + ' must be finite and positive')
    return value


def duration_ns(value, label):
    if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
        raise ValueError(label + ' must be finite and nonnegative')
    return round(value * 1_000_000)


class Contact:
    """One wrist, one motion interval. Source timestamps use the producer's clock."""
    def __init__(self, arm, max_age_s, flag_timeout_s, invert_force_direction=False, *,
                 direction_check=False, filter_window_ms=0., contact_confirm_ms=0.):
        self.sensor_frame = arm + '_ft_sensor_link'
        self.down_sign = 1 if invert_force_direction else -1
        self.direction_check = direction_check
        self.window_ns = duration_ns(filter_window_ms, 'filter_window_ms')
        self.confirm_ns = duration_ns(contact_confirm_ms, 'contact_confirm_ms')
        self.max_age_ns = round(positive(max_age_s, 'max_age_s') * 1e9)
        self.flag_timeout_s = positive(flag_timeout_s, 'flag_timeout_s')
        self.clear(0)

    def clear(self, start_ns, mode='side'):
        self.auto = mode == 'auto'
        self.frame = 'base_footprint' if self.auto else self.sensor_frame
        self.mode = None if self.auto else mode
        self.last_ns = start_ns
        self.valid_until = 0.
        self.received = 0.
        self.reset()

    def reset(self):
        self.force_n = None
        self.direction_ok = False
        self.since_ns = self.rule = None
        self.pending = {}
        self.window = deque()
        self.total = [0.] * 6
        self.window_start = None

    def validity(self, valid, now):
        if not valid or now >= self.valid_until:
            self.reset()
        self.valid_until = now + self.flag_timeout_s if valid else 0.

    def _mean(self, stamp, vector):
        if not self.window_ns:
            return vector
        if self.window_start is None:
            self.window_start = stamp
        while self.window and self.window[0][0] <= stamp - self.window_ns:
            _, old = self.window.popleft()
            for i, x in enumerate(old):
                self.total[i] -= x
        # Bounded even for a misconfigured window or a malfunctioning source.
        if len(self.window) >= 256:
            self.reset()
            return None
        self.window.append((stamp, vector))
        for i, x in enumerate(vector):
            self.total[i] += x
        if stamp - self.window_start < self.window_ns:
            return None
        return tuple(x / len(self.window) for x in self.total)

    def sample(self, stamp, frame, xyz, wall_ns, now):
        paired = self.auto and self.direction_check
        if (stamp <= self.last_ns or not 0 <= wall_ns-stamp <= self.max_age_ns
                or (frame != self.frame and not (paired and frame == self.sensor_frame))
                or not all(map(math.isfinite, xyz))):
            self.reset()
            return
        wrist = xyz
        if paired:
            # Both topics originate in the same net-wrench update. Never join
            # across timestamps, even if callbacks arrive in reverse order.
            other = self.pending.pop(stamp, None)
            if other is None:
                if len(self.pending) >= 32:
                    self.pending.pop(next(iter(self.pending)))
                self.pending[stamp] = (frame, xyz)
                return
            if other[0] == frame:
                self.reset()
                return
            if frame == self.sensor_frame:
                xyz = other[1]
            else:
                wrist = other[1]
        if self.last_ns and (stamp-self.last_ns > self.max_age_ns or
                             now-self.received > self.max_age_ns / 1e9):
            self.reset()
        self.last_ns = stamp
        self.received = now
        mean = self._mean(stamp, tuple(xyz) + tuple(wrist))
        if mean is None:
            return
        x, y, z, wx, wy, wz = mean
        self.direction_ok = not self.direction_check or -wz > math.hypot(wx, wy)
        norm = math.hypot(wx, wy, wz)
        self.force_n = norm if math.isfinite(norm) else None
        if self.auto and self.force_n is not None:
            # Mode selection in the base frame is separate from wrist compression.
            self.mode = 'top' if self.down_sign*z > math.hypot(x, y) else 'side'

    def above(self, threshold, wall_ns, now):
        """Return None when no valid decision can be made for this wrist."""
        if (self.force_n is None or now >= self.valid_until
                or not 0 <= now-self.received <= self.max_age_ns / 1e9
                or not 0 <= wall_ns-self.last_ns <= self.max_age_ns):
            self.since_ns = None
            return None
        if not self.direction_ok or self.force_n <= threshold:
            self.since_ns = None
            return False
        if self.since_ns is None or self.rule != (self.mode, threshold):
            self.rule = (self.mode, threshold)
            self.since_ns = self.last_ns
        # Timer ticks and repeat publications cannot advance confirmation.
        return self.last_ns - self.since_ns >= self.confirm_ns
