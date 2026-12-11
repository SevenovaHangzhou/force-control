# T37 仿真：用 MuJoCo 复核融合候选

对应融合候选 v0.3.1，2026-11-30。融合候选自带的仿真把手臂当成推不动的位置源，接触也只是手工指定的点；T37 用 MuJoCo 补这两处简化。任务单在[《06》MuJoCo 仿真任务单](../fusion/06_MuJoCo仿真任务单_T37.md)，分 M0 至 M5 几组；这里做完的是 **M0 自检与标定**，十项全部达到判据，结论见[报告](报告_SIM.md)。M2 运动碰撞等后续各组还没有做。

| 文件 | 内容 |
| --- | --- |
| `报告_SIM.md` | M0 十项的结果 |
| `M0/checks.json` | 各项的数值和判定 |
| `run_SIM.py`、`full_SIM.py`、`later_SIM.py`、`mismatch_SIM.py` | 仿真脚本 |
| `inputs_SIM.sha256` | 所用候选代码的逐文件哈希 |
| `M0/*.log` | 运行日志 |

v0.3.0 那一轮发现了块平均力矩和块末位置错开半个块的问题，促成了 v0.3.1 的时间对齐改动；它的脚本和报告见标签 [joint-admittance-candidate-v0.3.1](https://github.com/SevenovaHangzhou/force-control/tree/joint-admittance-candidate-v0.3.1/joint-space-admittance/sim-t37/v0.3.0)。

## 环境、复现和模型假设

代码输入取自桌面关节空间导纳目录中的 v0.3.1 解压目录，逐文件哈希见 inputs_SIM.sha256。使用 MuJoCo 4.0.0、seed 7、重力 9.80665。pytest 包含慢测。输出分开保存，保留旧版证据。

复现顺序：将 PYTHONPATH 指向 candidate，使用含 MuJoCo/numpy/scipy/pyyaml 的 Python 运行 run_SIM.py，再运行 full_SIM.py。结果见 M0/checks.json。后者包含初始随机种子及模型参数；第4项 20 kg 刚性负载质心在腕部传感器 z=0.30 m，惯量对角线假设为 0.3 kg·m²。MuJoCo 台架第4项以同窗的 20 个理想腕力、关节力矩作均值，块末位置输入，观测器平均延迟 9.5 ms。在后续带噪声的通道测试中腕力为 500 Hz、力矩为 1 kHz。

第4项伺服积分步长 0.1 ms，增益按各自带载模型的参考位惯量估算，尚未用真实驱动阶跃标定。第5项用 MuJoCo 静态平衡和候选量化噪声模型。第6、7项用规定运动的 MuJoCo 逆动力学，500 Hz 腕力与 1 kHz 力矩块中心相差 0.5 ms，运动为周期性平滑启停和驻留。第7项验证检测和响应，在离线回放中不发运动批次。第8项用候选 FakeRolling、租约、看门狗和 MuJoCo PD 台架。实际驱动限幅、转子折算惯量、位置环带宽尚未实测，本次未进行实体接触或网格碰撞扫描。参数和结论仅供仿真对照。
