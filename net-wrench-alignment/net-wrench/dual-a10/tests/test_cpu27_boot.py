import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "deploy"))
from render_cpu27 import render


class BootTest(unittest.TestCase):
    def test_observation_only(self):
        home = Path("/home/observer")
        unit = render(home / "release", "observer", home)
        for line in ("User=observer", "Slice=la77admittance.slice", "CPUAffinity=27",
                     "AllowedCPUs=27", "NoNewPrivileges=yes", "BindsTo=la77-cpu27.service",
                     "After=la77-cpu27.service", "WantedBy=multi-user.target",
                     "ExecStartPre=/usr/local/libexec/la77-cpu27-partition inside"):
            self.assertIn(line, unit.splitlines())
        self.assertEqual([s for s in unit.splitlines() if s.startswith("ExecStart=")],
                         ["ExecStart=/bin/bash /home/observer/release/start-a10.sh"])
        self.assertNotIn("@", unit)

    def test_reject_shell_and_unit_substitutions(self):
        home = Path("/home/observer")
        for user, path in (("root", "app"), ("observer\nUser=root", "app"),
                           ("observer", "dir%h"), ("observer", "dir\nExecStart=bad"),
                           ("observer", "/tmp"), ("observer", "../app")):
            with self.assertRaises(ValueError):
                render(home / path, user, home)

    def test_second_launch_refused(self):
        import fcntl
        with tempfile.TemporaryDirectory() as workspace:
            root = Path(workspace)
            (root / ".work").mkdir()
            launcher = root / "start-a10.sh"
            # Exercise the actual lock without calling the host partition helper.
            launcher.write_text((ROOT / launcher.name).read_text().replace(
                "source /usr/local/libexec/la77-cpu27-entry.sh", ":"))
            with (root / ".work/a10.lock").open("w") as lock:
                fcntl.flock(lock, fcntl.LOCK_EX)
                result = subprocess.run(["/bin/bash", str(launcher)], capture_output=True, timeout=3)
                self.assertEqual(result.returncode, 73, result.stderr)


if __name__ == "__main__":
    unittest.main()
