"""Render the sampled force histories from m2_compare.py (optional matplotlib)."""
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
import numpy as np


def render(source, output):
    faces = [f.name for f in fm.fontManager.ttflist if 'Noto Sans CJK' in f.name]
    if faces:
        plt.rcParams['font.family']=faces[0]
    cases=json.loads(source.read_text())['cases']
    fig, axs=plt.subplots(2,1,figsize=(10,6.4),sharex=True)
    colors={'servo':'#00796B','rolling-50':'#3564BA','rolling-160':'#D86630'}
    labels={'servo':'M2 Servo','rolling-50':'Rolling 50 ms','rolling-160':'Rolling 160 ms'}
    for ax,mode,title in zip(axs,['side','top'],['水平侧吸','箱顶顶吸']):
        ax.axhspan(13,17,color='#EAF2F1')
        ax.axhline(15.3,color='#627279',linestyle='--',lw=1)
        for case in cases:
            s=case['summary']
            if s['mode']!=mode or s.get('tilt_deg',0):
                continue
            t,y=np.array(case['history'])[:,:2].T
            backend=s['backend']
            ax.plot(t/1000,y,label=labels[backend],lw=2,color=colors[backend])
            ax.scatter(t[-1]/1000,y[-1],marker='x' if s['outcome']=='CONTACT_LOST' else 'o',
                       color=colors[backend],s=45,zorder=4)
        ax.set_title(title,loc='left',fontsize=12)
        ax.set_ylabel('压紧力 (N)')
        ax.set_yticks([0,5,10,15,20,25])
        ax.set_ylim(-1,25)
        ax.grid(axis='y',alpha=.18)
        ax.spines[['top','right']].set_visible(False)
    axs[0].annotate('失去接触',xy=(2,.14),xytext=(2.1,4),color=colors['rolling-160'],
                    arrowprops={'arrowstyle':'->','color':colors['rolling-160']})
    axs[1].set_xlabel('从首个 RPZ 采样起的仿真时间 (s)')
    axs[1].set_xlim(0,2.5)
    fig.suptitle('右臂接触仿真   /   RPZ + M2',x=.08,y=.984,ha='left',fontsize=15)
    fig.legend(*axs[0].get_legend_handles_labels(),loc='upper right',frameon=False,ncol=3)
    fig.text(.08,.017,'阴影为 13–17 N 压力窗，虚线为 15.3 N 目标。曲线按 20 ms 采样，圆点表示判稳，叉号表示故障。',fontsize=10)
    fig.tight_layout(rect=(.012,.05,.985,.95))
    fig.savefig(output,dpi=150)


if __name__=="__main__":
    render(Path(sys.argv[1]),Path(sys.argv[2]))
