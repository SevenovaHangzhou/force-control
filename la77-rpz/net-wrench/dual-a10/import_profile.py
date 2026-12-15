"""Validate an operator-supplied local r6 snapshot without publishing it."""
import hashlib
import json
from pathlib import Path
import sys
import shutil
import tempfile
import yaml

root = Path(__file__).resolve().parent
sys.path.insert(0, str(root/'src/la77_net_wrench'))
from la77_net_wrench.compensation import Compensator

if len(sys.argv) != 2:
    raise SystemExit('Usage: python3 import_profile.py /path/to/local/a10')
source = Path(sys.argv[1]).resolve()
out = root/'a10'
if out.exists():
    raise SystemExit('Use a fresh checkout for the new session; a10 already exists')
with tempfile.TemporaryDirectory(dir=root) as tmp:
    p = Path(tmp)
    for name in ['model.urdf','compensation.json','coverage.json','node.yaml',
                 'left-calibration.json','right-calibration.json']:
        shutil.copyfile(source/name, p/name)
    bundle = p/'compensation.json'
    cfg = Compensator(bundle,p/'model.urdf',p/'model.urdf',backend='numpy')
    coverage = json.loads((p/'coverage.json').read_bytes())
    if coverage['bundle_sha256'] != hashlib.sha256(bundle.read_bytes()).hexdigest():
        raise ValueError('Mixed coverage and compensation profiles')
    for side, binding in cfg.bundle['sides'].items():
        if binding['model']['kind'] != 'physical' or binding['tool_version'] != 'A10':
            raise ValueError('Requires dual A10 physical calibration')
    params = yaml.safe_load((p/'node.yaml').read_bytes())['/**']['ros__parameters']
    if Path(params['shm_segment']).name != Path(cfg.bundle['session_zero']['source']).name:
        raise ValueError('Runtime-LOG source mismatch')
    p.rename(out)
print('Local snapshot imported. Check boot, freshness and hardware independently.')
