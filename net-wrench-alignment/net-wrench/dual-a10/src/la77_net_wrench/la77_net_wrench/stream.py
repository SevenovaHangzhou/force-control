"""Sample-clock operations for on-demand ROS streams. No ROS or hardware I/O."""
import math

import numpy as np


def positive(value, name):
    if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
        raise ValueError(f'Invalid {name}')
    return value


class PublishClock:
    """Select real samples using a source-clock grid. Never repeat a sample."""
    def __init__(self, hz):
        if hz != 0:
            positive(hz, 'publish_rate_hz')
        self.hz = hz
        self.period = 1e9 / hz if hz else 0
        if not math.isfinite(self.period):
            raise ValueError('Invalid publish_rate_hz')
        self.origin = None
        self.index = -1

    def take(self, stamp):
        if not self.period:
            return True
        if self.origin is None:
            self.origin = stamp
        index = int((stamp - self.origin) / self.period)
        if index <= self.index:
            return False
        self.index = index
        return True


class PumpState:
    """Feedback must be refreshed. Never apply a new state to preceding samples."""
    def __init__(self, timeout_s):
        self.timeout = round(positive(timeout_s, 'pump timeout') * 1e9)
        self.last = self.since = self.on = None
        self.generation = 0

    def update(self, stamp, on):
        if (self.last is None or not 0 <= stamp - self.last <= self.timeout
                or on != self.on):
            self.since = stamp
            self.generation += 1
        self.last, self.on = stamp, on

    def at(self, stamp):
        if self.last is None or stamp < self.since or stamp - self.last > self.timeout:
            return None
        return self.on


class NotchBank:
    """Six independent channels, one cascade per wrist, unity DC gain."""
    def __init__(self, *, frequencies_hz, sample_hz, quality, counter_step, max_jitter_s):
        fs = positive(sample_hz, 'sample_hz')
        self.period = 1e9 / fs
        self.jitter = positive(max_jitter_s, 'max_jitter_s') * 1e9
        if (self.jitter >= self.period or type(counter_step) is not int
                or not 0 < counter_step < 2**32):
            raise ValueError('Invalid wrist clock')
        self.step = counter_step
        if not isinstance(frequencies_hz, list) or not 1 <= len(frequencies_hz) <= 16:
            raise ValueError('Provide 1 to 16 notch frequencies per wrist')
        q = positive(quality, 'quality')
        self.frequencies_hz = tuple(frequencies_hz)
        self.coefficients = []
        for f in frequencies_hz:
            if positive(f, 'frequency') >= fs/2 or f/q >= fs/2:
                raise ValueError('Notch center and bandwidth must be below Nyquist')
            angle = 2 * math.pi * f / fs
            gain = 1 / (1 + math.tan(angle / (2*q)))
            mid = -2 * gain * math.cos(angle)
            if not 0 < gain < 1 or abs(mid) >= 2 * gain:
                raise ValueError('Unstable notch coefficients')
            self.coefficients.append((gain, mid, 2 * gain - 1))
        if len(set(frequencies_hz)) != len(frequencies_hz):
            raise ValueError('Duplicate notch frequency')
        self.state = np.empty((len(self.coefficients), 2, 6))
        self.gaps = 0
        self.reset('WAITING_FOR_PUMP')

    def reset(self, reason):
        self.previous = None
        self.status = reason

    def apply(self, stamp, counter, values, pump):
        enabled = pump.at(stamp)
        if enabled is not True:
            self.reset('PUMP_OFF' if enabled is False else 'PUMP_UNKNOWN')
            return values
        if self.previous is not None:
            last, count, generation = self.previous
            if generation != pump.generation:
                self.reset('PUMP_CHANGE')
            elif counter-count != self.step or abs(stamp-last-self.period) > self.jitter:
                self.gaps += 1
                self.reset('SAMPLE_GAP')
                return values
        # Transposed direct form II, initialized to steady state at current load.
        if self.previous is None:
            for i, (g, _, _) in enumerate(self.coefficients):
                self.state[i, :] = (1-g) * values
            result = values
            self.status = 'PRIMING'
        else:
            result = values
            for i, (g, mid, a2) in enumerate(self.coefficients):
                u, v = self.state[i]
                y = g*result + u
                u[:] = mid*(result-y) + v
                v[:] = g*result - a2*y
                result = y
            self.status = 'ACTIVE'
        self.previous = stamp, counter, pump.generation
        return result
