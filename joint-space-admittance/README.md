# 关节空间导纳

让三代机的手臂在连杆被碰到时能察觉并让开。驱动器只接受位置指令，所以做法是：用关节力矩和腕部六维力估计外力，再把退让动作变成位置目标发给现有的 Rolling 通道。先做左臂。

## 现在到哪一步

| 部分 | 状态 |
| --- | --- |
| [左臂融合候选](fusion/) v0.3.1 | 离线可运行，测试通过。未部署；默认配置下每帧输出 `UNKNOWN`，不产生任何动作 |
| [T37 仿真](sim-t37/) | MuJoCo 自检与标定（M0）十项通过。运动碰撞（M2）等后续项未做 |
| [S0 评审包](s0-rt-review/) | 力矩块话题、静止取样、左臂零偏重采的材料已备好，等运控评审和现场采集 |
| [只读测试台](testbench/) v0.5 | 2026-12-11 在工控机上通过只读复验，可看实机反馈、关节重力力矩和六维净力 |

整条链卡在 S0：力矩块话题没有合入实时侧，力矩通道的比例、符号、零点也还没有标定。详细记录见[链路与验收记录](docs/INTEGRATION.md)。

[查看阶段路线与运行时链路并排图](docs/workflow-preview.png)

## 怎么一步步做到

每个阶段只放开一件事，前一阶段的报告填进配置，关节的准入级别才会升一级。绿色的阶段手臂不会因关节链而动，橙色的阶段会。

```mermaid
flowchart TD
    PRE["离线准备<br/>仿真 · 离线测试 · 测试台"]
    S0["<b>S0 取样</b>（现在在这里）<br/>拿到关节力矩数据"]
    S1["<b>S1 标定</b><br/>把读数变成可信的力矩"]
    S2["<b>S2 基线</b><br/>定下无接触时的阈值"]
    S3["<b>S3 影子</b><br/>只判断，不动作"]
    S4["<b>S4 只停不让</b><br/>碰到就停"]
    S5["<b>S5 单关节退让</b><br/>只放开 J4"]
    S6["<b>S6 J3–J6 退让</b><br/>逐个关节放开"]
    S7["<b>S7 让肘</b><br/>肘部摆开，TCP 不动"]
    PRE --> S0 --> S1 --> S2 --> S3 --> S4 --> S5 --> S6 --> S7
    classDef now stroke-width:3px
    classDef safe fill:#eef6ee,stroke:#7a9
    classDef move fill:#fdf1e3,stroke:#c96
    class PRE,S0,S1,S2,S3 safe
    class S4,S5,S6,S7 move
    class S0 now
```

| 阶段 | 进入这一阶段时关节的准入级别 | 手臂会不会因关节链而动 |
| --- | --- | --- |
| S0 取样、S1 标定 | `RAW_ONLY`：只记录原始值 | 不会 |
| S2 基线 | `RESIDUAL`：可以算残差 | 不会 |
| S3 影子 | `SHADOW`：只判断，不动作 | 不会 |
| S4 只停不让 | `PAUSE_STOP`：残差可以触发暂停和停止 | 只会停 |
| S5、S6 退让 | `YIELD`：这个关节可以参与退让 | 会，每个关节最多 5° |
| S7 让肘 | `YIELD`，让肘另需单独准入 | 会，TCP 保持不动 |

每个阶段的进入条件、通过条件、立即停止的情况和回滚办法，见[测试矩阵与放行顺序](fusion/04_测试矩阵与放行顺序.md)。待办任务和需要负责人决定的事，见[任务清单与待定事项](fusion/05_任务清单与待定事项.md)。

## 运行时怎么工作

```mermaid
flowchart TD
    IN["<b>读数据</b>（只读）<br/>关节力矩 · LA77 六维力"]
    EST["<b>估计外力矩</b><br/>实测 − 模型"]
    DET["<b>检测接触</b><br/>超过阈值才算"]
    ACT["<b>响应建议</b><br/>暂停 · 让肘 · 退让 · 停止"]
    SUP["<b>监督器</b><br/>有许可才放行"]
    ENG["<b>导纳引擎</b><br/>算出关节目标"]
    OUT["<b>Rolling 批次</b><br/>唯一的命令出口"]
    DRV["<b>驱动器</b><br/>位置指令"]
    IN --> EST --> DET --> ACT --> SUP --> ENG --> OUT --> DRV
    classDef safe fill:#eef6ee,stroke:#7a9
    classDef move fill:#fdf1e3,stroke:#c96
    class IN,EST,DET,ACT safe
    class SUP,ENG,OUT,DRV move
```

绿色部分只算不动，橙色部分才会产生运动。从估计到响应建议是关节链，每 20 ms 算一次；任何一步检查不过，就不给结论、不动作。三条原则：

1. **只有一个命令出口。** 估计、检测、验收都不产生命令；出口只有 `/rt/arms/rolling/target_batch`，不碰 EtherCAT，不绕过 Rolling 控制器。
2. **没有结论就是 `UNKNOWN`。** 任何一步检查不过，都不用旧值或默认值凑一个结论。
3. **动作的上限取三者中最小的**：关节的准入级别、配置里的上限、当前租约的许可。

这一版只用左臂 J3–J6 的输出侧力矩（`0x3B69`）。J1、J2、J7 只有电机电流，里面混着减速器摩擦，要先标出每轴的电流系数和摩擦才能用，目前只记录。测试台正在为这件事做准备：它已经能按整机模型算出各关节的重力力矩，用来和电流对照。

设计细节见[运行时架构与融合方案](fusion/02_运行时架构与融合方案.md)，接口和配置字段见[接口契约与配置说明](fusion/03_接口契约与配置说明.md)。

## 目录

| 目录 | 内容 |
| --- | --- |
| [`fusion/`](fusion/) | 左臂融合候选：设计文档、代码（`candidate/`）、自带的闭环仿真和输出 |
| [`sim-t37/`](sim-t37/) | 用 MuJoCo 复核融合候选的脚本和结果 |
| [`s0-rt-review/`](s0-rt-review/) | S0 三步的评审材料：力矩块消息与实时累加器、左臂零偏补丁、静止数据分析工具 |
| [`testbench/`](testbench/) | 只读测试台：ROS 2 桥接、浏览器页面、模型计算 |
| [`docs/`](docs/) | [链路与验收记录](docs/INTEGRATION.md) |
| [`CHANGELOG.md`](CHANGELOG.md) | 各版本的改动和对应的 Git 标签 |

版本用 Git 标签区分（`joint-admittance-*`），目录名里不带版本号。主线只保留当前版本；旧版本和已移除的过程文档都能从标签取回，对照表在[版本记录](CHANGELOG.md)末尾。

## 运行

都不需要 ROS，不连机器人。

```bash
# 融合候选：Python 3.10+，numpy、scipy、pyyaml、pytest
cd fusion/candidate
python -m pytest -q tests              # 约 50 秒；加 --runslow 含闭环仿真，约 6 分钟

# S0 离线工具
cd s0-rt-review
python -m pytest -q tests

# 测试台：aiohttp；浏览器打开 http://127.0.0.1:18150/
cd testbench
python bridge/admittance_bridge.py --replay demo_la77.csv
```

T37 的复现方法和模型假设见 [`sim-t37/`](sim-t37/)。

## 公开库里没有的

实机采集的 CSV、实机回归夹具、旧零偏记录和整机网格保存在内部资料中。测试台的显示模型用外包络方盒代替，回放用 50 Hz 合成样本；关节树和模型计算用的质量参数是原样的。
