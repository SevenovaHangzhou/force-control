from pathlib import Path
import json
import numpy as np
import sys
p=Path(sys.argv[1])
for s in ['left','right']:
    x=np.fromfile(p/(s+'.bin'),dtype=[('source','<i8'),('rx','<i8'),('done','<i8'),('mono','<i8'),('w','<f8',6),('flags','u1',3)])
    n=json.loads((p/'done.json').read_text())[s]
    x=x[:n]
    assert len(x)==n and np.all(x['source']>0) and (np.diff(x['source'])>0).all()
    if not len(x):continue
    print(s,len(x),'seconds',np.ptp(x['mono'])*1e-9,'valid flags',x['flags'].min(axis=0))
    for k,v in [('rx',x['rx']-x['source']),('done',x['done']-x['source']),('source_gap',np.diff(x['source'])),('arrival_gap',np.diff(x['mono']))]:
        print(k,'min p99 max ms',np.round(np.percentile(v,[0,99,100])/1e6,4),'over30',sum(v>30000000))
    print('force peak N',np.linalg.norm(x['w'][:,:3],axis=1).max())
