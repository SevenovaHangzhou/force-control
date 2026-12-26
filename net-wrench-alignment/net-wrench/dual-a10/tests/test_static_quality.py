"""Policy-only checks for the separated static quality and RPZ thresholds."""
import unittest
from pathlib import Path
import re


class StaticQualityPolicyTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        path = Path(__file__).resolve().parents[1] / "static-quality.yaml"
        cls.text = path.read_text(encoding="utf-8")

    def value(self, key):
        match = re.search(rf"^  {re.escape(key)}:\s*([^#\n]+)", self.text, re.MULTILINE)
        self.assertIsNotNone(match, key)
        return match.group(1).strip()

    def test_sensor_creep_reference(self):
        self.assertIn("schema: la77.net.static-quality.v1", self.text)
        self.assertIn("  x: 2000.0", self.text)
        self.assertIn("  y: 2000.0", self.text)
        self.assertIn("  z: 1000.0", self.text)
        self.assertIn("creep_fraction: 0.01", self.text)
        self.assertIn("  x: 20.0", self.text)
        self.assertIn("  y: 20.0", self.text)
        self.assertIn("  z: 10.0", self.text)

    def test_static_quality_gates(self):
        self.assertEqual(self.value("force_stable_lower_N"), "12.0")
        self.assertEqual(self.value("force_warning_xy_N"), "12.0")
        self.assertEqual(self.value("force_warning_z_N"), "10.0")
        self.assertEqual(self.value("force_pause_N"), "16.0")
        self.assertEqual(self.value("torque_warning_Nm"), "null")
        self.assertEqual(self.value("torque_pause_Nm"), "null")

    def test_rpz_boundary_is_separate(self):
        self.assertEqual(self.value("first_touch_N"), "10.0")
        self.assertEqual(self.value("standard_seating_min_N"), "13.0")
        self.assertEqual(self.value("standard_seating_max_N"), "17.0")
        self.assertEqual(self.value("hold_min_N"), "11.0")
        self.assertEqual(self.value("hold_max_N"), "19.0")
        self.assertEqual(self.value("axial_protection_max_N"), "35.0")


if __name__ == "__main__":
    unittest.main()
