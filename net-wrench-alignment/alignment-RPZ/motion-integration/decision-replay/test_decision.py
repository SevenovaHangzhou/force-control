import unittest
from decision import Review, MODES


class Tests(unittest.TestCase):
    def run_one(self, mode="VACUUM_FIRST", profile="trial", baseline=1, end="ENDED_BY_SUCTION", tail=5.5):
        return Review(mode,profile).evaluate([(t,0 if t<200 else 7 if t<=250 else tail)
                                             for t in range(0,301,10)],baseline,300,end)

    def test_priority(self):
        self.assertEqual([self.run_one(m)["marker_ms"] for m in MODES], [300,250,250])

    def test_no_force_forgery(self):
        for m,mark in zip(MODES,[300,None,300]):
            r=self.run_one(m,"original")
            self.assertTrue(r["mismatch"])
            self.assertIsNone(r["first_force_ms"])
            self.assertEqual(r["marker_ms"],mark)

    def test_release(self):
        self.assertFalse(self.run_one(tail=5)["force_at_end"])
        self.assertTrue(self.run_one(tail=5.01)["force_at_end"])

    def test_limit_never_success(self):
        for m in MODES:
            r=self.run_one(m,end="STROKE_LIMIT")
            self.assertFalse(r["vacuum_event"])
            self.assertEqual(r["end_reason"],"STROKE_LIMIT")

    def test_quality(self):
        self.assertIsNone(self.run_one(baseline=8.01)["force_at_end"])
        self.assertFalse(Review().evaluate([(0,0),(200,9)],1,210,"ENDED_BY_SUCTION")["force_valid"])

    def test_reject(self):
        with self.assertRaises(ValueError):
            Review("PRESPIN_AFTER_SEAT")
        for times in ([0,0],[0,301],[0,float("nan")]):
            with self.assertRaises(ValueError):
                Review().evaluate([(t,1) for t in times],1,300,"ENDED_BY_SUCTION")

    def test_not_latched_between_tasks(self):
        r=Review()
        for v,hit in ((9,True),(8,False)):
            self.assertIs(r.evaluate([(t,v) for t in range(0,301,10)],1,300,"ENDED_BY_SUCTION")["force_at_end"],hit)


if __name__ == "__main__":
    unittest.main()
