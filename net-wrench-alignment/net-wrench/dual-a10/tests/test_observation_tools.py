"""Offline checks for the passive receiver and the independent zero review."""

import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
from la77_wrench_interfaces.msg import ContactStatus

BASE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(BASE / "examples"), str(BASE / "tools")]
from motion_contact_receiver import MotionContactReceiver
from review_session_zero import summarize
from la77_net_wrench.startup_zero import collect, initialize


class ReceiverTest(unittest.TestCase):
    def setUp(self):
        self.node = Mock()
        self.receiver = MotionContactReceiver(self.node, timeout_s=0.1)
        self.receive = self.node.create_subscription.call_args.args[2]
        clock = patch("motion_contact_receiver.time")
        self.addCleanup(clock.stop)
        self.time = clock.start()
        self.now(1_000_000_000)

    def now(self, ns):
        self.time.time_ns.return_value = ns
        self.time.monotonic_ns.return_value = ns

    def sample(self, stamp, **fields):
        msg = ContactStatus(
            left_valid=True,
            right_valid=True,
            left_success=True,
            right_success=True,
            left_stamp_ns=stamp,
            right_stamp_ns=stamp,
        )
        for name, value in fields.items():
            setattr(msg, name, value)
        self.receive(msg)
        return self.receiver.read()

    def test_windows(self):
        start = 1_000_000_000
        self.assertEqual(self.sample(start), (None, None))
        self.receiver.set_running(True)
        self.assertEqual(self.sample(start - 1), (None, None))
        self.assertTrue(self.sample(start).both)
        self.assertEqual(self.sample(start, left_valid=False, left_stamp_ns=0), (None, True))
        self.assertEqual(self.sample(start), (None, True))
        self.now(start + 10)
        self.assertEqual(self.sample(start + 10, right_success=False), (True, False))
        self.assertEqual(self.sample(start + 5), (None, None))
        self.assertEqual(self.sample(start + 11), (None, None))
        self.receiver.set_running(False)
        self.now(start + 50)
        self.receiver.set_running(True)
        self.assertEqual(self.sample(start + 10), (None, None))
        self.assertTrue(self.sample(start + 50).both)
        self.now(start + 101_000_000)
        self.assertEqual(self.sample(start + 50), (None, None))

    def test_timeout(self):
        for timeout in (None, -1, 0, 1e-12, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                MotionContactReceiver(self.node, timeout_s=timeout)
        self.receiver.set_running(True)
        self.assertTrue(self.sample(1_000_000_000).both)
        self.time.monotonic_ns.return_value += 100_000_001
        self.assertEqual(self.receiver.read(), (None, None))
        self.assertEqual(self.sample(1_000_000_000), (None, None))


class ReviewTest(unittest.TestCase):
    def setUp(self):
        self.stamps = np.arange(12002, dtype=np.int64) * 1_000_000
        self.values = np.zeros((len(self.stamps), 14))
        self.values[:, 7] = np.arange(len(self.stamps)) // 2 * 2
        self.values[:, 8] = 32000
        self.values[7000:, 8] += 7250
        self.source = SimpleNamespace(
            age_s=0.2,
            joint_columns={"left": list(range(7))},
            wrist_columns={"left": [7]},
            raw_columns={"left": list(range(8, 14))},
            position_columns={"left": {"q": 0}},
        )
        physical = {"mass": 1.0, "first_moment": [0.0, 0.0, 0.0], "bias": [999.0] * 6}
        binding = {
            "model": {"kind": "physical", "physical": physical},
            "raw_units_per_N_Nm": [10000.0] * 6,
        }
        gravity = SimpleNamespace(gravity=lambda p: np.zeros((len(p["q"]), 3)))
        self.model = SimpleNamespace(bundle={"sides": {"left": binding}}, gravity={"left": gravity})

    def review(self):
        return summarize(self.model, self.source, self.stamps, self.values, "left")

    def test_independent(self):
        result = self.review()
        self.assertAlmostEqual(result["candidate_bias_N_Nm"][0], 3.2)
        self.assertAlmostEqual(result["review_force_rms_N"], 0.725)
        self.assertEqual(result["review_samples"], 2500)

    def test_cancelled_before_first_read(self):
        with self.assertRaisesRegex(ValueError, "cancelled"):
            collect(self.source, lambda: True)

    def test_reject_first_counter_jump(self):
        self.values[2:, 7] += 800
        with self.assertRaisesRegex(ValueError, "counter gap"):
            self.review()

    def test_reject_freeze_in_gap_even_if_total_counts_pass(self):
        self.values[6100:6900, 7] = self.values[6099, 7]
        self.values[6900:, 7] -= 800
        with self.assertRaisesRegex(ValueError, "stale wrist"):
            self.review()

    def test_dual_commit_requires_both_reviews(self):
        from copy import deepcopy
        from pathlib import Path
        self.model.backend = "numpy"
        self.model.models = {"left": {}, "right": {}}
        self.model.bundle["sides"]["right"] = deepcopy(self.model.bundle["sides"]["left"])
        reader = Mock(path=Path(__file__), writer_state="active", writer_pid=1,
                      inode=Path(__file__).stat().st_ino, created_monotonic_ns=2)
        source = Mock(index={}, reader=reader)
        prefix = "la77_net_wrench.startup_zero."
        result = self.review()
        with patch(prefix+"WristSource", return_value=source), \
             patch(prefix+"review_limits", return_value={"force_N": 5., "torque_Nm": 1.}), \
             patch(prefix+"collect", return_value=(self.stamps, self.values)), \
             patch(prefix+"summarize") as summary:
            for key in ("review_force_peak_N", "review_torque_peak_Nm"):
                summary.side_effect = [result, dict(result, **{key: 6.})]
                with self.assertRaisesRegex(ValueError, "right startup zero"):
                    initialize(self.model, "fake.json", {})
                self.assertEqual(self.model.models["left"], {})
                self.assertNotIn("session_zero", self.model.bundle)
            summary.side_effect = [result, result]
            binding = initialize(self.model, "fake.json", {})
            self.assertEqual(binding["writer_pid"], 1)
            self.assertAlmostEqual(self.model.models["left"]["bias"][0], 3.2)
            self.assertEqual(self.model.bundle["session_zero"]["window_last_ns"], 3999000000)
            self.assertEqual(source.close.call_count, 3)

    def test_reject_movement_or_counter_gap(self):
        self.values[8000:, 0] = np.deg2rad(0.201)
        with self.assertRaisesRegex(ValueError, "moved"):
            self.review()
        self.values[:, 0] = 0
        self.values[8000:, 7] += 100
        with self.assertRaisesRegex(ValueError, "counter gap"):
            self.review()


if __name__ == "__main__":
    unittest.main()
