import unittest

from la77_net_wrench.contact_delta import DeltaContact

CFG = dict(wrench_timeout_s=.03, valid_timeout_s=.35, motion_timeout_s=.35,
           reference_ms=200., delta_threshold_n=8., filter_window_ms=40., contact_confirm_ms=50.)


class DeltaTests(unittest.TestCase):
    def setUp(self):
        self.c = DeltaContact('left', CFG)
        self.c.validity(True, 1.)
        self.c.phase(True, 10**9, 1.)

    def feed(self, ms, x=0., y=0., z=0.):
        wall = 10**9 + ms*10**6
        now = wall/1e9
        self.c.sample(wall, self.c.sensor_frame, (x, y, z), wall, now)
        return self.c.decision(wall,now)

    def test_fixed_baseline_and_hold(self):
        for ms in range(0,200,2):
            self.assertIsNone(self.feed(ms,x=25.))
        self.assertFalse(self.feed(200,x=25.))
        self.assertEqual(self.c.ref,(25.,0.,0.))
        for ms in range(202,300,2):
            result=self.feed(ms,25.,6.,8.)
            self.assertEqual(result,ms>=284)
        self.assertTrue(self.c.decision(1_299_000_000,1.299))
        self.c.phase(False,1_300_000_000,1.30)
        self.assertIsNone(self.feed(302,25.,6.,8.))

    def test_strict_equality_and_confirmation(self):
        for ms in range(0,322,2):
            self.assertFalse(self.feed(ms, 8. if ms>=200 else 0.))
        self.assertFalse(self.feed(322,9.))
        self.assertFalse(self.c.decision(1_340_000_000,1.34))

    def test_no_phase_no_data(self):
        self.c.clear(0)
        self.c.validity(True, 1.)
        for ms in range(0,340,2):
            self.assertIsNone(self.feed(ms, 90. if ms>200 else 0.))

    def test_unstable_reference_rejected(self):
        for ms in range(0,330,2):
            self.assertIsNone(self.feed(ms, 30. if ms>=120 else 0.))
        self.assertTrue(self.c.failed)

    def test_invalid_and_gap_reject_until_new_task(self):
        for issue in ('gap','invalid','replayed','nan','stale'):
            self.setUp()
            for ms in range(0,204,2):
                self.feed(ms)
            if issue=='invalid':
                self.c.validity(False,1.203)
                self.c.validity(True,1.204)
            if issue=='gap':
                self.feed(240)
            if issue=='replayed':
                self.feed(202)
            if issue=='nan':
                self.feed(204,float('nan'))
            if issue=='stale':
                self.c.decision(1_234_000_000,1.234)
            self.assertTrue(self.c.failed,issue)
            for ms in range(242,340,2):
                self.assertIsNone(self.feed(ms,30.))

if __name__=='__main__':
    unittest.main()
