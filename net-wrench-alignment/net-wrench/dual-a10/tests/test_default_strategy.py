import json
import unittest
from pathlib import Path


class DefaultStrategyTest(unittest.TestCase):
    def test_repository_default_is_profile(self):
        config = Path(__file__).resolve().parents[1] / "stream.json"
        self.assertEqual(json.loads(config.read_text(encoding="utf-8"))["strategy"], "profile")


if __name__ == "__main__":
    unittest.main()
