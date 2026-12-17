"""Negative cases for the external M2 memory-only fixture. No ROS or hardware."""

from pathlib import Path
import sys
import unittest
import numpy as np

from m2_loop import MS, NAMES, setup

BINARY = None


class TestM2(unittest.TestCase):
    def test_unreserved_delayed_first_target(self):
        with setup(BINARY, "side") as (_, c):
            start = c.now
            c.tick(5)
            self.assertEqual(c.send(1, start, start + 80 * MS, NAMES[:7], [0.01] * 7, c.start_q), 7)
            self.assertEqual((c.received, c.writes, c.mode), (0, 0, 0))

    def test_replaced_session_permission_rejected(self):
        with setup(BINARY, "side") as (_, c):
            c.reserve()
            self.assertEqual(c.send(2, c.now, c.now + 80 * MS, NAMES[:7], [0.01] * 7, c.start_q, 10), 4)
            self.assertEqual(c.received, 1)

    def test_expired_frame_never_submitted(self):
        with setup(BINARY, "side") as (_, c):
            c.reserve()
            expired = dict(
                event="TARGET", shadow_only=True, permit_id="a", sequence=1, valid_until_ns=c.now
            )
            with self.assertRaisesRegex(RuntimeError, "FRAME_PERMIT"):
                c.submit(expired, dict(permit_id="a", valid=True, sequence=1), c.start_q)
            self.assertEqual(c.received, 1)

    def test_loss_and_gap_prevent_handoff(self):
        for lost in (False, True):
            with self.subTest(suction_lost=lost), setup(BINARY, "side") as (plant, c):
                c.reserve()
                stamp = c.now
                q, _ = plant.feedback()
                c.tick(5)
                self.assertEqual(c.send(2, stamp, stamp + 80 * MS, NAMES[:7], [0.02] * 7, q), 0)
                c.tick(20)
                self.assertEqual(c.adopted, 2)
                if lost:
                    stop = plant.fixture.session.tick(
                        c.now, feedback_ok=True, permit_ok=True, suction_lost=True
                    )
                    self.assertEqual(stop["reason"], "SUCTION_LOST")
                    c.request("revoke")
                    self.assertEqual(c.read(), 0)
                c.tick(300)
                self.assertTrue(c.held and c.settled)
                self.assertEqual(c.reason, 2 if lost else 3)
                self.assertNotEqual(c.send(3, c.now, c.now + 80 * MS, NAMES[:7], [0.02] * 7, c.command), 0)
                c.request("can_handoff")
                self.assertEqual(c.proc.stdout.readline().strip(), "0")
                np.testing.assert_array_equal(c.command[7:], c.start_q[7:])


if __name__ == "__main__":
    BINARY = Path(sys.argv.pop(1)).resolve()
    unittest.main()
