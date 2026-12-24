import json
import subprocess
import sys
from pathlib import Path


ROOT = Path(__file__).parent
SCRIPT = ROOT / "match_approach_template.py"
MANIFEST = ROOT / "approach_templates.json"
MODEL = "48a1bf190c9769397878978b736f79aa1c8be0d788787f043fe1d54766b33081c"
Q = ["-0.65466225", "1.28268358", "-0.21126990", "1.61960807",
     "0.23206253", "0.60005175", "-1.57094014"]


def run(q=Q, model=MODEL):
    return subprocess.run([
        sys.executable, str(SCRIPT), "--manifest", str(MANIFEST),
        "--side", "right", "--suction-mode", "top", "--tool-version", "A10",
        "--suction-cups", "10", "--model-sha256", model, "--q", *q,
    ], capture_output=True, text=True)


def test_verified_pose_matches():
    result = run()
    assert result.returncode == 0, result.stderr + result.stdout
    data = json.loads(result.stdout)
    assert data["matched"] is True
    assert data["runtime_scene_check_required"] is True


def test_wrong_model_fails_closed():
    result = run(model="0" * 64)
    assert result.returncode != 0
    assert json.loads(result.stdout)["reason"] == "NO_VERIFIED_TEMPLATE"


def test_pose_outside_template_fails_closed():
    q = Q.copy()
    q[0] = "-0.40"
    result = run(q=q)
    assert result.returncode != 0
    assert json.loads(result.stdout)["action"] == "FULL_ONLINE_COLLISION_CHECK_REQUIRED"
