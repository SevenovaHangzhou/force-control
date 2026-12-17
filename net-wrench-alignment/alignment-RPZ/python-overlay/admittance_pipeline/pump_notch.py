"""Bounded shadow filter for uniformly sampled, qualified net wrench. No command output."""
from collections import deque
from dataclasses import dataclass
import math

import numpy as np
from scipy.signal import iirnotch, lfilter, lfilter_zi

from .core import array, positive


@dataclass(frozen=True)
class PumpSignal:
    raw: tuple
    control: tuple
    frequency_hz: float | None
    reset_reason: str | None = None


class _CounterClock:
    """Filter-only sample grid. Keep arrival/source timestamps intact for all other consumers."""
    def __init__(self, rate, step, window, span_s):
        if type(step) is not int or not 0 < step < 2**32:
            raise ValueError('BAD_COUNTER_STEP')
        self.period = 1e9 / rate
        self.span = round(positive(span_s, 'clock_span') * 1e9)
        if not 0 < self.span < self.period:
            raise ValueError('BAD_CLOCK_SPAN')
        self.step, self.window = step, window
        self.reset()

    def reset(self):
        self.first = self.previous = self.counter = None
        self.minimum, self.maximum = deque(), deque()

    def advance(self, stamp, counter):
        if type(counter) is not int or not 0 <= counter < 2**32:
            return 'INVALID_COUNTER'
        if self.previous is None:
            self.first = stamp, counter
        else:
            if stamp <= self.previous:
                return 'TIME_REGRESSION'
            if counter <= self.counter:
                return 'COUNTER_REPLAY_OR_RESTART'
            if counter - self.counter != self.step:
                return 'COUNTER_GAP'
            if abs(stamp - self.previous - self.period) > self.span:
                return 'TIME_GAP'
        start, initial = self.first
        index = (counter - initial) // self.step
        # Enforce peak-to-peak phase spread over a full FFT window, including
        # during contact. Two monotone queues avoid rescanning history each tick.
        phase = (stamp - start) - round(index * self.period)
        for queue, sign in ((self.minimum, 1), (self.maximum, -1)):
            while queue and queue[0][0] <= index - self.window:
                queue.popleft()
            while queue and sign * queue[-1][1] >= sign * phase:
                queue.pop()
            queue.append((index, phase))
        if self.maximum[0][1] - self.minimum[0][1] > self.span:
            return 'CLOCK_DRIFT'
        self.previous, self.counter = stamp, counter
        return None


class PumpNotch:
    """Learn only from unloaded pump-on data. Never feed the filtered branch to protection."""
    def __init__(self, *, rate_hz, band_hz, quality, window, hop, min_peak_fraction, max_jitter_s,
                 counter_step=None, max_phase_span_s=None):
        self.fs = positive(rate_hz, 'rate')
        self.lo, self.hi = array(band_hz, 2, 'band')
        self.quality = positive(quality, 'quality')
        self.jitter = positive(max_jitter_s, 'jitter')
        if (not 0 < self.lo < self.hi < self.fs/2 or type(window) is not int
                or window < 8 or type(hop) is not int or not 1 <= hop <= window
                or not 0 < min_peak_fraction <= 1 or self.jitter >= 1/self.fs):
            raise ValueError('BAD_NOTCH_PARAMETERS')
        self.freqs = np.fft.rfftfreq(window, 1/self.fs)
        self.bins = np.flatnonzero((self.freqs >= self.lo) & (self.freqs <= self.hi))
        if len(self.bins) < 2:
            raise ValueError('UNRESOLVED_NOTCH_BAND')
        self.minimum, self.window, self.hop = min_peak_fraction, window, hop
        self.taper = np.hanning(window)[:, None]
        self.samples = deque(maxlen=window)
        if (counter_step is None) != (max_phase_span_s is None):
            raise ValueError('INCOMPLETE_COUNTER_CLOCK')
        self.clock = (_CounterClock(self.fs, counter_step, window, max_phase_span_s)
                      if counter_step is not None else None)
        self.reset()

    def reset(self):
        if self.clock is not None:
            self.clock.reset()
        self.samples.clear()
        self.until_update = self.window
        self.stamp = self.frequency = self.state = None

    def _estimate(self):
        data = np.asarray(self.samples)
        # Compare concentration per channel, never add N and N*m.
        fft = np.fft.rfft((data-data.mean(axis=0))*self.taper, axis=0)
        power = abs(fft)**2
        energy = power[1:].sum(axis=0)
        scores = np.divide(power[self.bins], energy, out=np.zeros_like(power[self.bins]), where=energy>0)
        best, channel = np.unravel_index(np.argmax(scores), scores.shape)
        if scores[best,channel] < self.minimum:
            self.frequency = self.state = None
            return
        frequency = float(self.freqs[self.bins[best]])
        if self.frequency == frequency:
            return
        self.frequency = frequency
        self.b, self.a = iirnotch(frequency, self.quality, self.fs)
        # Prime from the bounded history before switching coefficient sets.
        zi = lfilter_zi(self.b, self.a)[:,None]*data[0]
        _, self.state = lfilter(self.b, self.a, data[:-1], axis=0, zi=zi)

    def sample(self, stamp_ns, wrench, *, pump_on, contact, sample_counter=None):
        try:
            raw = array(wrench,6,'wrench')
        except (ValueError, TypeError):
            self.reset()
            raise
        if type(stamp_ns) is not int or stamp_ns <= 0:
            self.reset()
            raise ValueError('BAD_WRENCH_STAMP')
        reason = None
        if pump_on is not True or type(contact) is not bool:
            reason = 'PUMP_OFF' if pump_on is False else 'UNKNOWN_STATE'
        elif self.clock is not None:
            reason = self.clock.advance(stamp_ns, sample_counter)
        elif self.stamp is not None and abs((stamp_ns-self.stamp)*1e-9-1/self.fs)>self.jitter:
            reason = 'STAMP_JITTER'
        if reason is not None:
            self.reset()
            return PumpSignal(tuple(raw),tuple(raw),None,reason)
        self.stamp = stamp_ns
        if contact:
            self.samples.clear()
            self.until_update = self.window
        else:
            self.samples.append(raw.copy())
            self.until_update -= 1
            if not self.until_update:
                self._estimate()
                self.until_update = self.hop
        if self.frequency is None:
            return PumpSignal(tuple(raw),tuple(raw),None)
        out = self.b[0]*raw + self.state[0]
        self.state[0] = self.b[1]*raw - self.a[1]*out + self.state[1]
        self.state[1] = self.b[2]*raw - self.a[2]*out
        return PumpSignal(tuple(raw),tuple(out),self.frequency)
