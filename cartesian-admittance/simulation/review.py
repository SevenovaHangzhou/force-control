from run import *
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
plt.rcParams.update({'font.sans-serif':['Microsoft YaHei'],'axes.unicode_minus':False})
runs=json.loads((P/'results.json').read_text())
regular=[x for x in runs if x['name'].endswith('_normal_75')]
assert len(regular)==24 and all(x['peak']>0 and x['final']=='ACTIVE' for x in regular)
assert all(r['clearance_mm']>0 for r in runs)
for k in (0,3):
    group=[x for x in regular if k<=int(x['name'].split('_')[1])<k+3]
    for item in ['peak','return_error','onset_ms','clearance_mm','updown_mm','other_deg']:
        print(k,item,min(x[item] for x in group),max(x[item] for x in group))
for side in ARMS:
    key=side+'_joint6'
    j=names.index(key)
    d=new()
    print('start',side,check(d))
    for t in np.linspace(0.,1.,81):
        d.qpos[j]=Q[j]+t*(np.sign(Q[j])*1.90-Q[j])
        mj.mj_forward(m,d)
        dist,idx=check(d)
        if dist<=0:
            print('blocked',side,pair(idx),dist,t)
            break
    else:
        print('no negative for joint6, checking folded joint2')
        for t in np.linspace(0.,1.,81):
            d.qpos[:]=Q
            d.qpos[names.index(side+'_joint2')]*=1-t
            mj.mj_forward(m,d)
            dist,idx=check(d)
            if dist<=0:
                print('blocked',side,pair(idx),dist,t)
                break
        else:
            rng=np.random.default_rng(14)
            for trial_id in range(100):
                ids=[names.index(side+'_joint'+str(k)) for k in range(1,8)]
                d.qpos[:]=Q
                d.qpos[ids]=rng.uniform(*m.jnt_range[ids].T)
                mj.mj_forward(m,d)
                dist,idx=check(d)
                if dist<=0:
                    print('intersection',side,pair(idx),dist,trial_id)
                    break
            else:raise AssertionError('no collision')
fig,axes=plt.subplots(2,1,figsize=(9,6.5),layout='constrained')
for ax in axes:
    ax.axvspan(1.2,2.2,color='#eeeeee')
    ax.grid(axis='y',color='#e2e5e9')
    ax.spines[['top','right']].set_visible(False)
    ax.set_xlim(.9,4)
for mode,label,col in [('normal','正常卸力','#18715d'),('loss','断流锁定','#2854a4'),('overload','超力锁定','#ba5513')]:
    a=np.load(P/('left_2_1_'+mode+'_75.npy'))
    if mode=='normal':axes[0].plot(a[:,0],a[:,4]*1000,'--',color='#555555',label='导纳目标')
    axes[0].plot(a[:,0],a[:,10]*1000,color=col,label=label)
    axes[1].plot(a[:,0],np.gradient(a[:,10],.001)*1000,color=col)
axes[0].legend(ncol=2,fontsize=9)
axes[0].set_ylabel('Z 位移 (mm)')
axes[1].set_ylabel('Z 速度 (mm/s)')
axes[1].set_xlabel('仿真时间 (s)')
axes[0].set_title('左臂工具 Z 轴  |  灰色为加载时段，1.65 秒注入异常',loc='left')
fig.savefig(P/'response.png',dpi=140)
