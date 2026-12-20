import unittest
from dataclasses import asdict
from select_strategy import select


class ObserverTests(unittest.TestCase):
    def test_observer(self):
        self.assertEqual(asdict(select({})), dict(name="OBSERVE_ONLY", label="只读观察", source="default"))
        self.assertEqual(select({}, {"suction_strategy": "OBSERVE_ONLY"}).source, "recipe")

    def test_old_request_and_recipe(self):
        for key in ("PRESPIN_AFTER_SEAT", "PREOPEN", "ON_TOUCH", "AFTER_SEAT",
                    "ON_ALIGNMENT", "A", "B", "C", "D", "E", None, ""):
            with self.subTest(key=key):
                with self.assertRaises(ValueError):
                    select({"suction_strategy": key})
                with self.assertRaises(ValueError):
                    select({"suction_strategy": "OBSERVE_ONLY"}, {"suction_strategy": key})

    def test_controls_and_legacy_config(self):
        for key in ("pump", "valve", "valve_trigger", "pump_policy"):
            with self.assertRaises(ValueError):
                select({key: True})
        with self.assertRaises(ValueError):
            select({}, cfg={"schema": "rpz-suction-v2", "default": "PRESPIN_AFTER_SEAT"})


if __name__ == "__main__":
    unittest.main()
