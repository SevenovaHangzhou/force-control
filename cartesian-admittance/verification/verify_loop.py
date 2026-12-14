"""Independent timing and virtual response audit. Run with Python and NumPy."""
from pathlib import Path
import numpy as np

for side in ['left','right']:
    a=np.load(Path(__file__).parent/(side+'.npy'),allow_pickle=False)
    assert np.all(np.diff(a[:,0])>0)
    active=a[a[:,8]==1]
    assert np.array_equal(active,a[-len(active):])
    print(side,len(active))
    for name,v in [('target',active[:,4]-active[:,0]),
                   ('feedback',active[1:,3]-active[:-1,0])]:
        print(name,np.percentile(v/1e6,[50,99,100]),'over30',np.count_nonzero(v>30e6))
    push=active[:,5]!=0
    starts=np.flatnonzero(np.diff(push.astype(int))==1)+1
    stops=np.flatnonzero(np.diff(push.astype(int))==-1)+1
    assert len(starts)==len(stops)==30
    latencies=[]
    rest=[]
    for i,j in zip(starts,stops):
        k=i+np.flatnonzero(np.abs(active[i:j,7])>=1000000)[0]
        assert np.sign(active[k,7])==np.sign(active[i,5])
        latencies.append((active[k,3]-active[i,3])/1e6)
        r=np.searchsorted(active[:,0],active[j,0]+1_000_000_000)
        rest.append(abs(active[r,7])/1e6)
    print('onset to virtual 1mm (ms)',np.percentile(latencies,[0,50,100]))
    print('max residual 1s after release (mm)',max(rest))
