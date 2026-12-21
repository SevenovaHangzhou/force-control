"""Passive, independent wrist observations during a Motion probe."""
from collections import deque
import math
from statistics import median

from .contact import duration_ns, positive


class DeltaContact:
    """One fixed reference per arm per approach. Nothing here commands a valve."""
    def __init__(self, arm, cfg):
        self.sensor_frame = arm + '_ft_sensor_link'
        self.max_age_ns = round(positive(cfg['wrench_timeout_s'], 'wrench_timeout_s') * 1e9)
        self.flag_timeout_s = positive(cfg['valid_timeout_s'], 'valid_timeout_s')
        self.window_ns = duration_ns(cfg['filter_window_ms'], 'filter_window_ms')
        self.reference_ns = duration_ns(cfg['reference_ms'], 'reference_ms')
        self.confirm_ns = duration_ns(cfg['contact_confirm_ms'], 'contact_confirm_ms')
        self.threshold = positive(cfg['delta_threshold_n'], 'delta_threshold_n')
        if not 0 < self.window_ns < self.reference_ns or not self.confirm_ns:
            raise ValueError('Require 0 < filter_window_ms < reference_ms and positive contact_confirm_ms')
        self.clear(0)

    def clear(self, start_ns, mode=None):
        self.valid_until = 0.
        self.start_ns = None
        self.last_ns = start_ns
        self.received = 0.
        self.since_ns = self.ref = self.force_n = None
        self.failed = False
        self.window = deque()
        self.total = [0.] * 3
        self.reference = []
        self.means = []

    def reset(self):
        # Do not learn a new zero under load, even if valid samples resume.
        if self.start_ns is not None:
            self.failed = True
        self.since_ns = self.force_n = None

    def phase(self, active, wall_ns, now):
        if not active:
            self.reset()
            return
        if self.start_ns is None:
            self.start_ns = wall_ns

    def validity(self, valid, now):
        if not valid or (self.valid_until and now >= self.valid_until):
            self.reset()
        self.valid_until = now + self.flag_timeout_s if valid else 0.

    def sample(self, stamp, frame, xyz, wall_ns, now):
        if self.start_ns is None or self.failed or stamp < self.start_ns:
            return
        # The lease can deliver a wrench before its source_valid heartbeat.
        # Wait for validity instead of poisoning this motion interval.
        if not self.valid_until:
            return
        if (frame != self.sensor_frame or not 0 <= wall_ns - stamp <= self.max_age_ns
                or stamp <= self.last_ns or not all(map(math.isfinite, xyz))
                or now >= self.valid_until
                or (self.received and stamp - max(self.last_ns, self.start_ns) > self.max_age_ns)
                or (self.received and not 0 <= now - self.received <= self.max_age_ns / 1e9)):
            self.reset()
            return
        self.last_ns, self.received = stamp, now
        while self.window and self.window[0][0] <= stamp - self.window_ns:
            _, old = self.window.popleft()
            for i, x in enumerate(old):
                self.total[i] -= x
        if len(self.window) >= 256 or len(self.reference) >= 1024:
            self.reset()
            return
        self.window.append((stamp, xyz))
        for i, x in enumerate(xyz):
            self.total[i] += x
        mean = tuple(x / len(self.window) for x in self.total)
        elapsed = stamp - self.start_ns
        if elapsed < self.reference_ns:
            self.reference.append(xyz)
            if elapsed >= self.window_ns:
                self.means.append(mean)
            return
        if self.ref is None:
            if not self.reference or not self.means:
                self.reset()
                return
            self.ref = tuple(map(median, zip(*self.reference)))
            if any(not math.dist(x, self.ref) <= self.threshold for x in self.means):
                self.reset()
                return
            self.reference.clear()
            self.means.clear()
        self.force_n = math.dist(mean, self.ref)
        if not math.isfinite(self.force_n):
            self.reset()
        elif self.force_n <= self.threshold:
            self.since_ns = None
        elif self.since_ns is None:
            self.since_ns = stamp

    def decision(self, wall_ns, now):
        if self.failed or self.start_ns is None:
            return None
        if ((self.valid_until and now >= self.valid_until)
                or (self.received and (not 0 <= now - self.received <= self.max_age_ns / 1e9
                                       or not 0 <= wall_ns - self.last_ns <= self.max_age_ns))):
            self.reset()
            return None
        if self.force_n is None:
            return None
        return self.since_ns is not None and self.last_ns - self.since_ns >= self.confirm_ns
