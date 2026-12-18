"""Exactly one compensation strategy per wrist. No implicit tare or file writes."""
import numpy as np

from .stream import positive


class Profile:
    name = 'profile'
    ready = True
    status = 'PROFILE'
    zero_ns = None

    def __init__(self, model, side):
        self.model, self.side = model, side

    def reset(self):
        pass

    def compute(self, rows, pump):
        net, _, load = self.model.compensate_rows(self.side, rows)
        return net, load, 0


class ShortWindow(Profile):
    """Subtract only the confirmed raw mean. Never call the gravity solver."""
    name = 'short_window'

    def __init__(self, model, side, *, frames, counter_step, max_gap_s, max_speed_rad_s,
                 max_force_std_n, max_torque_std_nm, max_joint_delta_rad):
        super().__init__(model, side)
        self.units = np.asarray(model.bundle['sides'][side]['raw_units_per_N_Nm'])
        if type(frames) is not int or not 2 <= frames <= 65536:
            raise ValueError('Invalid tare window')
        if type(counter_step) is not int or not 0 < counter_step < 2**32:
            raise ValueError('Invalid counter_step')
        self.frames, self.step = frames, counter_step
        self.gap = positive(max_gap_s, 'max_gap_s') * 1e9
        self.speed = positive(max_speed_rad_s, 'max_speed_rad_s')
        self.max_std = self.limits(max_force_std_n, max_torque_std_nm)
        self.radius = positive(max_joint_delta_rad, 'max_joint_delta_rad')
        self.reset()

    @staticmethod
    def limits(force, torque):
        return np.array([positive(force, 'force limit')] * 3 + [positive(torque, 'torque limit')] * 3)

    def reset(self, reason='WAITING_FOR_UNLOADED_CONFIRMATION'):
        self.ready = False
        self.status = reason
        self.zero_ns = self.start = self.previous = self.offset = None
        self.n = 0
        self.anchor = None

    def begin(self, stamp, pump):
        if self.ready or self.start is not None:
            return False
        if pump is not None and pump.at(stamp) is None:
            return False
        self.reset('COLLECTING')
        self.start = stamp
        self.generation = pump.generation if pump is not None else None
        self.mean, self.m2 = np.zeros(6), np.zeros(6)
        return True

    def compute(self, rows, pump):
        stamps = rows['stamp_ns']
        if not self.ready and self.start is None:
            return None, None, len(stamps)
        raw = rows['raw_counts'] / self.units
        original = rows['original_counts'] / self.units
        first = 0 if self.ready else len(stamps)
        for i, (t, c) in enumerate(zip(stamps, rows['counters'])):
            t, c = int(t), int(c)
            if not self.ready and t <= self.start:
                continue
            last = self.previous
            if ((last is None and t-self.start > self.gap)
                    or (last is not None and (c-last[1] != self.step or not 0 < t-last[0] <= self.gap))):
                self.reset('SAMPLE_GAP')
                break
            self.previous = t, c
            q = rows['joints'][i]
            if self.anchor is None:
                self.anchor = q.copy()
            if np.max(np.abs(q-self.anchor)) > self.radius:
                self.reset('OUTSIDE_ZERO_POSE')
                break
            if self.ready:
                continue
            if pump is not None and (pump.generation != self.generation or pump.at(t) is None):
                self.reset('TARE_PUMP_CHANGED')
                break
            if np.max(np.abs(rows['velocities'][i])) > self.speed:
                self.reset('TARE_MOVING')
                break
            self.n += 1
            diff = original[i] - self.mean
            self.mean += diff / self.n
            self.m2 += diff * (original[i] - self.mean)
            if self.n == self.frames:
                if np.any(self.m2 / self.n > self.max_std**2):
                    self.reset('TARE_NOISY')
                    break
                self.offset, self.zero_ns = self.mean.copy(), t
                self.ready, self.status, self.start = True, 'READY', None
                first = i + 1
        if not self.ready:
            return None, None, len(stamps)
        return raw - self.offset, np.broadcast_to(self.offset, raw.shape), first


STRATEGIES = {s.name: s for s in (Profile, ShortWindow)}
