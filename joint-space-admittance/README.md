# 关节空间导纳

三代机左臂关节空间导纳的融合候选、仿真、RT 接入评审和只读测试台。当前能离线运行融合候选，能用 v0.5 测试台查看实机反馈或回放样本。关节响应仍处于候选阶段，S0 的 RT 接入和静止取样待现场验收。

| 内容 | 入口 |
| --- | --- |
| 左臂 J3–J6 力矩残差、逐关节准入、导纳与影子记录 | [融合候选 v0.3.1](fusion-v0.3.1/) · [接口与配置](fusion-v0.3.1/03_接口契约与配置说明.md) |
| 块平均时序、模型失配、检测与响应仿真 | [T37 仿真 v0.3.0](sim-t37/v0.3.0/) · [T37 仿真 v0.3.1](sim-t37/v0.3.1/) |
| 力矩块、1 kHz 原始记录、左臂启动零偏重采和离线分析 | [S0 评审包](s0-rt-review/) · [真实 RT 接入审计](s0-rt-review/docs/07_真实RT源码审计与接入裁决.md) |
| ROS 2 只读桥接、浏览器动力学与六维力回放 | [测试台 v0.5](testbench/) |
| 数据源、两条运行链路和现场验收状态 | [链路与验收记录](docs/INTEGRATION.md) |
| 各版本的改动与 Git 标签 | [版本记录](CHANGELOG.md) |

## 离线运行

融合候选需要 Python 3.10+、NumPy、SciPy、PyYAML 和 pytest。在 `fusion-v0.3.1/candidate` 运行 `python -m pytest -q tests`。可加 `--runslow` 运行闭环慢测。T37 的复现说明和模型假设见各版仿真目录。

S0 在 `s0-rt-review` 运行 `python -m pytest -q tests`。合成 1 kHz 数据、重算工具和验证记录见 [S0 隔离验证](s0-rt-review/docs/01_隔离验证记录.md)。

测试台可在 `testbench` 用 `python bridge/admittance_bridge.py --replay demo_la77.csv` 启动，依赖 aiohttp。浏览器打开 [本机测试台](http://127.0.0.1:18150/)，可回放合成关节与六维力。测试台可视模型使用外包络方盒，保留运动学树和模型计算参数。
