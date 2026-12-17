"""Pump-only tests. No Servo, ROS graph or hardware required."""
import json
import math
from pathlib import Path
import unittest

from admittance_pipeline.pump_notch import PumpNotch

CONFIG = json.loads(Path(__file__).with_name('pump-counter.example.json').read_text())


def sample(f, n, *, phase=0, hz=40, **kw):
    args = dict(stamp_ns=10**18 + n*2_000_000 + phase, sample_counter=n*2,
                wrench=[0., 0., 6*math.sin(2*math.pi*hz*n/500), 0., 0., 0.],
                pump_on=True, contact=False)
    args.update(kw)
    return f.sample(**args)


class ClockTest(unittest.TestCase):
    def test_counter_does_not_change_values_or_add_delay(self):
        f, ref = PumpNotch(**CONFIG), PumpNotch(**CONFIG)
        for n in range(1200):
            hz = 40 if n < 600 else 72
            signal = sample(f, n, hz=hz, phase=n%2*1_000_000)
            self.assertEqual(signal, sample(ref, n, hz=hz))
            if n in (249, 599, 1199):
                self.assertEqual(signal.frequency_hz, hz)

    def test_legacy(self):
        f = PumpNotch(**{k:v for k,v in CONFIG.items() if k not in ('counter_step','max_phase_span_s')})
        sample(f, 0, sample_counter=None)
        self.assertEqual(sample(f, 1, phase=1_000_000).reset_reason, 'STAMP_JITTER')

    def test_gap_replay_restart_invalid_time_and_missing_counter(self):
        for kwargs, reason in [
                (dict(sample_counter=502), 'COUNTER_GAP'),
                (dict(sample_counter=498), 'COUNTER_REPLAY_OR_RESTART'),
                (dict(sample_counter=0), 'COUNTER_REPLAY_OR_RESTART'),
                (dict(sample_counter=True), 'INVALID_COUNTER'),
                (dict(sample_counter=None), 'INVALID_COUNTER'),
                (dict(phase=-2_000_000), 'TIME_REGRESSION'),
                (dict(phase=4_000_000), 'TIME_GAP'),
                (dict(pump_on=False), 'PUMP_OFF'), (dict(contact=None), 'UNKNOWN_STATE')]:
            with self.subTest(reason=reason):
                f = PumpNotch(**CONFIG)
                for i in range(250):
                    before = sample(f, i)
                self.assertEqual(before.frequency_hz, 40)
                signal = sample(f, 250, **kwargs)
                self.assertEqual(signal.reset_reason, reason)
                self.assertEqual(signal.control, signal.raw)
                self.assertIsNone(sample(f, 251, contact=True).frequency_hz)

    def test_small_systematic_drift(self):
        f = PumpNotch(**CONFIG)
        for i in range(112):
            result = sample(f, i, phase=i*10_000)
        self.assertEqual(result.reset_reason, 'CLOCK_DRIFT')

    def test_freeze_and_recovery(self):
        f = PumpNotch(**CONFIG)
        for i in range(600):
            out = sample(f, i, hz=40 if i < 300 else 72, contact=i >= 300)
        self.assertEqual(out.frequency_hz, 40)
        sample(f, 600, pump_on=False)
        for i in range(601, 851):
            out = sample(f, i, hz=72)
        self.assertEqual(out.frequency_hz, 72)

    def test_bad_profiles(self):
        for kw in [dict(counter_step=0),dict(counter_step=None),dict(max_phase_span_s=None),
                   dict(max_phase_span_s=.002),dict(max_phase_span_s=0)]:
            with self.assertRaises(ValueError):
                PumpNotch(**dict(CONFIG, **kw))


if __name__ == '__main__':
    unittest.main()
