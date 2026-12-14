from pathlib import Path
import hashlib
import sys
import json
import numpy as np

root = Path(__file__).resolve().parent
sys.path.insert(0, str(root/'src/la77_net_wrench'))
from la77_net_wrench.compensation import Compensator

cfg = root/'a10'
model = cfg/'model.urdf'
bundle = cfg/'compensation.json'
assert json.loads((cfg/'coverage.json').read_bytes())['bundle_sha256'] == hashlib.sha256(bundle.read_bytes()).hexdigest()
c = Compensator(bundle, model, model, backend='numpy')
for side in ('left', 'right'):
    m = c.models[side]
    q = {j:np.zeros(1) for j in c.gravity[side].names}
    gravity = c.gravity[side].gravity(q)[0]
    load = np.r_[gravity*m['mass'],np.cross(m['first'],gravity)] + m['bias']
    external = np.array([3.,-2.,1.,-.25,.45,-.1])
    raw = np.rint((load+external)*10000)[None,:]
    result = c.compensate(side,raw,q)[0][0]
    np.testing.assert_allclose(result,external,atol=.000051,rtol=0)
    print(side,'A10',m['mass'],'kg, synthetic wrench OK')
