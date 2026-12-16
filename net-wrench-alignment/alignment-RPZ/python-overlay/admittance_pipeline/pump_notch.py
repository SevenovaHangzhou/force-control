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


class PumpNotch:
    """Learn only from unloaded pump-on data. Never feed the filtered branch to protection."""
    def __init__(self, *, rate_hz, band_hz, quality, window, hop, min_peak_fraction, max_jitter_s):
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
        self.reset()

    def reset(self):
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

    def sample(self, stamp_ns, wrench, *, pump_on, contact):
        try:
            raw = array(wrench,6,'wrench')
        except (ValueError, TypeError):
            self.reset()
            raise
        if type(stamp_ns) is not int or stamp_ns <= 0:
            self.reset()
            raise ValueError('BAD_WRENCH_STAMP')
        if (pump_on is not True or type(contact) is not bool or
                (self.stamp is not None and abs((stamp_ns-self.stamp)*1e-9-1/self.fs)>self.jitter)):
            self.reset()
            return PumpSignal(tuple(raw),tuple(raw),None)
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
