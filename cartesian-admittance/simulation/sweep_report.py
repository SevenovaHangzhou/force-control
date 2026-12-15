"""Build the offline handoff from the simulation artifacts."""
import csv
import hashlib
from pathlib import Path
import shutil
import zipfile
import numpy as np
import matplotlib.pyplot as plt

p = Path(__file__).resolve().parent
data=p/'sweep_results'
out=Path.home()/'Desktop'/'LA77回位导纳_参数对比_20261215'
out.mkdir(exist_ok=True)
plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei'],'axes.unicode_minus':False})
fig,axes=plt.subplots(2,1,figsize=(10,7),layout='constrained')
for name,style,label in [('350_140_18_4','#637688','原参数 350 / 140'),
                          ('350_100_18_4','#037267','候选 350 / 100'),
                          ('200_70_12_3','#c07826','偏软 200 / 70')]:
    a=np.load(data/f'cross_{name}_left_X_1_20_75.npy')
    axes[0].plot(a[:,0]-1.2,a[:,8]*1000,color=style,label=label,lw=2)
axes[0].set(xlim=(-.1,4),title='左臂沿工具 +X 施加 20 N，1 秒后松手   |   平移刚度 / 阻尼',ylabel='位移 (mm)',xlabel='时间 (s)')
axes[0].axvline(1,color='gray',ls=':')
axes[0].legend()
a=np.load(data/'posture_repeat_350_100_18_4_right_X_1_20_75.npy')
axes[1].plot(a[::10,0]-1.2,1000*a[::10,8],color='#037267')
axes[1].set(xlim=(0,120),title='右臂 X 轴连续交替施力 24 次   |   含模拟噪声与固定偏差',ylabel='位移 (mm)',xlabel='时间 (s)')
for ax in axes:
    ax.grid(alpha=.2)
    ax.axhline(0,lw=.7,color='#64748b')
fig.savefig(out/'response.png',dpi=155)
for path in data.glob('*.csv'):
    shutil.copy2(path,out)
for path in [p/'sweep.py',p/'run.py',p/'plant.py',p/'sweep_report.py',p/'plant.xml',
             p.parent/'la77_cartesian_shadow/core.py',p.parent/'la77_cartesian_shadow/__init__.py']:
    target=out/path.relative_to(p.parent)
    target.parent.mkdir(exist_ok=True)
    shutil.copy2(path,target)
with zipfile.ZipFile(out/'samples.zip','w',zipfile.ZIP_DEFLATED,compresslevel=2) as z:
    for path in data.glob('*.npy'):
        z.write(path,path.name)
report="""# 双臂回位导纳 · MuJoCo 参数对比

2026-12-15，离线候选。未接管实机。使用同一初始构型、1 kHz 仿真、500 Hz 输入、每次施力 1 秒后松手 4 秒。测试逐臂进行，另一臂保持。结果取模拟 TCP 实际位姿。

![位移对照](response.png)

## 选型

平移 M/B/K 取 6 kg、100 N·s/m、350 N/m。转动取 0.18 kg·m²、4 N·m·s/rad、18 N·m/rad。保留原 7 N、1.2 N·m 死区和 20 Hz 低通。仅仿真使用候选参数。原导纳源码默认值保持不变。

| 平移 K/B | 转动 K/B | 标称伺服通过 | 观察 |
|---|---|---|---|
|350/140|18/4|24/24|原参数，最慢 1.331 s|
|350/100|18/4|24/24|最慢 0.865 s，回位较快|
|280/90|18/3|24/24|最慢 1.023 s，采样间隙最小 6.04 mm|
|200/70|12/3|21/24|右臂三个方向出现模型干涉|

判据为主轴同向响应超过 1 mm 或 0.1°，卸力后位置与转角同时进入 1 mm 和 0.1° 内并保持到结束，至少 200 ms。反向越过原点不得超过同一误差带。该暂定规则只评价可见回摆，无法排除微振动。几何每 20 ms 抽查，使用原模型的碰撞对与排除项。未作连续碰撞或制动距离验收。

## 对照与边界

伺服模型参数 45、75、120 rad/s 为假设值。慢档右臂 −Y 和 −Rz 出现 right_link3/base_link 网格干涉。仅调高刚度仍有失败。在仿真执行层增加雅可比零空间姿态回归后，两项复测通过。真实执行器未验证此逻辑。建议先在真实执行层核对冗余关节姿态、路径余量和停车回执，再做现场单轴小幅闭环。

最终 72 个单轴工况全部通过，20 N 峰值 36.72–48.32 mm，最慢 0.889 s。3 N·m 峰值 5.74–6.76°，最慢 1.164 s。最小抽样间隙 8.96 mm，不能据此放行运动。四段 120 秒仿真各包含 24 次 X 或 Ry 正反交替，合计 96 次。固定模拟力偏差为 (0.7,−0.3,0.4) N，力和力矩噪声标准差为 0.18 N、0.015 N·m。合成输入没有真实采集与 DDS 延迟、气管牵拉、惯性残余和长期热漂。

## 复核

grid、cross、endurance、margin、posture、final 分别是单轴初筛、全方向复核、原执行层慢快档及往返、右臂对照、零空间对照和最终复测。故障行留空的峰值不参与比较。samples.zip 中每个 npy 依次为时间秒、主轴输入、六维目标、六维模拟 TCP 相对位姿。单位 m、rad，转动目标为 RPY，反馈为旋转向量。使用 Python 3.12、NumPy、SciPy、MuJoCo 4.0.0，运行 python simulation/sweep.py scan cross endurance margin posture final。模型仅本地留档。
"""
(out/'报告.md').write_text(report,encoding='utf8')
with (out/'SHA256.txt').open('w',encoding='utf8') as f:
    for path in sorted(out.rglob('*')):
        if path.is_file() and path.name!='SHA256.txt':
            print(hashlib.sha256(path.read_bytes()).hexdigest(),path.relative_to(out),file=f)
print(out)
