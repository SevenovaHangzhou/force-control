import json,csv,numpy as np
from pathlib import Path
from decision import Review,MODES,PROFILES
base=Path(__file__).resolve().parent
signals=np.load(base/'signals.npz')
rows=list(csv.DictReader((base/'detail.csv').open(encoding='utf-8-sig')))
out=[]
for r in rows:
 i,s=r['idx'],r['arm']
 t,y=signals[i+s]
 vals=list(zip(t.tolist(),y.tolist()))
 raw=dict(key=i+s,idx=int(i),arm='左' if s=='l' else '右',mode='侧吸' if r['mode']=='1' else '顶吸',box=r['box'],t0=r['t0'],end=float(r['end_ms']),vac=int(r['vac']),base=float(r['baseline']),last=float(r['last']),peak=float(r['peak']),n=int(r['n']))
 raw['stats']={}
 for profile in PROFILES:
  for mode in MODES:
   a=Review(mode,profile).evaluate(vals,raw['base'],raw['end'],'ENDED_BY_SUCTION' if raw['vac'] else 'STROKE_LIMIT')
   raw['stats'].setdefault(profile,dict(hit=a['first_force_ms'],now=a['force_at_end']))
   raw['stats'][profile][mode]=a['marker_ms']
 take=np.unique(np.linspace(0,len(t)-1,300).astype(int))
 raw['points']=[[round(t[k],2),round(y[k],3)] for k in take]
 out.append(raw)
for k in PROFILES:
 for scope in ['全部','顶吸','侧吸']:
  a=[x['stats'][k] for x in out if x['vac'] and scope in ('全部',x['mode'])]
  print(k,scope,len(a),sum(x['hit'] is not None for x in a),sum(x['now']==True for x in a),sum(x['now']==None for x in a))
with open(base/'逐臂判据对照.csv','w',encoding='utf-8-sig',newline='') as f:
 w=csv.writer(f)
 w.writerow(['重排轮次','手臂','方式','箱号','阀回读时间_ns','任务事件_ms','真空达标','基线变化_N','末帧力变化_N','峰值力变化_N','独立样本']+[key+k for key in ['8/8N','8/5N','6/5N','5/5N'] for k in ('首次候选_ms','事件时力判据')])
 for x in out:
  w.writerow([x[k] for k in ('idx','arm','mode','box','t0','end','vac','base','last','peak','n')]+[v for a in x['stats'].values() for v in (round(a['hit'],3) if a['hit'] is not None else '',{True:'满足',False:'未满足',None:'无效'}[a['now']])])
if (base/'template.html').exists():
 (base/'打开三策略回放.html').write_text((base/'template.html').read_text('utf-8-sig').replace('DATA_HERE',json.dumps(out,ensure_ascii=False).replace('<',r'\u003c')),encoding='utf8')
