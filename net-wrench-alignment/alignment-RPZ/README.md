# RPZ 导纳贴合

[共享净力接口](../README.md#compatibility) · [运控接入](运控接入接口.md) · [双臂回执](双臂联调.md)

## 应用记录 · RPZ 箱面贴合

当前开发版统一订阅独立双 A10 净力节点。RPZ 用 Roll、Pitch 和轴向进给调整贴合。运行时保留历史模块名和业务话题。旧版运控补丁与历史回放文件仅供回溯，不能随新版同步部署。

```mermaid
flowchart TD
 A["预接触到位与交权"] --> B{"r6 净力与姿态合格？"}
 B -->|否| X["拒绝开始"]
 B -->|是| C["检查 200 ms 稳定窗，不再扣均值"]
 C -->|通过| D["前探，连续两周期达到 10 N"]
 C -->|超时| X
 D -->|首触| E["目标 15.3 N，修正 Roll 和 Pitch"]
 D -->|搜索耗尽| L["本侧无箱"]
 E --> F["连续两个 200 ms 窗各自均值 13 至 17 N，峰峰值不超过 5 N"]
 F --> G["已完成侧保持，核对另一侧和停稳回执"]
 L --> G
 E -->|本轮已确认吸附| G
 G --> H["交权并逐侧核对结果和真空"]
```

## 历史版本与验收边界

**RPZ 2.0 r2.4** 记录单臂与双臂联调流程。双臂使用 0.2 s 标准差滑窗，最多等待 2 s。每次去皮落盘六轴统计及超限轴。工控机隔离验证通过 72 项，r2.4 实机复测待完成。 [r2.4 发布与代码包](https://github.com/SevenovaHangzhou/force-control/releases/tag/rpz-2.0-r2.4)

| 版本 | 优化方向 |
| --- | --- |
| [r2.4](docs/versions/r2.4.md) | 双臂滑动去皮，每次保存六轴统计和判定结果 |
| [r2.3](docs/versions/r2.3.md) | 分开贴稳与保持判据，新增 PARTIAL、按侧吸附确认和分段数据 |
| [r2.2](docs/versions/r2.2.md) | 接入双臂联合执行器和联合停稳回执 |
| [r2.1](docs/versions/r2.1.md) | 停用 15 Hz 低通并完成工控机验证 |
| [r2.0](docs/versions/r2.0.md) | 固化分臂连续前探和贴合基线 |
| [1.0](docs/versions/1.0.md) | 右臂实机基线，验证首触制动、RPZ 贴合和停稳保持 |

各版本的改动动机、验证结果和源码差异见 [版本记录](CHANGELOG.md)。

[双臂按侧启动（备选功能）](双臂联调.md#optional-per-arm-start)

## 分臂流程

运控到预接触位 P 后，RPZ 根据净力和实测吸盘位姿执行前探、首触、恒压和 Roll/Pitch 贴合，通过本目录的 `python-overlay/admittance_pipeline` 连接笛卡尔执行器。独立的 [cartesian-admittance](../../cartesian-admittance/) 手推预测包不参与。回撤由运控负责。

开发版已接入[侧吸和顶吸模式检查](运控接入接口.md#箱面模式)，尚未部署。r2.4 原始基线与新版检查策略分别验证。

轴向恒压和 Roll/Pitch 直接使用当前去皮样本。首触为 **10 N 连续两个更新周期**。前探搜索预算为 **60 mm**，首触后贴合行程预算为 **30 mm**。贴合目标 **15.3 N**，标准 20 mm/s 模板要求相邻两个 200 ms 窗口的轴向力均值均在 13–17 N，且各窗峰峰值 ≤ 5 N。贴稳或本轮吸附确认后停发修正，再核对 Rolling 停稳与交权。泵阀、真空和起吊由运控负责。

[查看主链路](../README.md)。单臂与双臂共用上游净力，双臂使用联合执行器。

## 分臂脚本速查

下表的短文件名以 `runtime/la77-rpz-direct.GPHEwAB5/` 为基准。

| 环节 | 代码 | 输入、处理和输出 |
| --- | --- | --- |
| 选臂和启动 | `prepare-right-rpz-r2.sh`、`prepare-left-rpz-r2.sh`、`run-right-rpz-r2.sh`、`run-left-rpz-r2.sh` | 校验侧别、速度档、执行桥配置和运行锁。左右臂共享一段式控制代码 |
| 节点与生命周期 | `start-right-rpz-15p3.sh`、`left-a10.launch.py`、`check-left-net.py`、`check-right-net.py` | 复用或发现净力节点，启动录制和贴合节点。双侧统一使用 A10 吸盘位姿 |
| 业务编排 | `right-rpz-r2.py` | 共用分臂编排。接收预接触、吸附成功和停止 Topic，连接执行桥并回报会话状态 |
| 去皮、首触和贴合 | `alignment-src/integ_surface_alignment/src/node.cpp`、`core.cpp`、`config.cpp` | 对齐净力和位姿，计算吸盘轴向力、预接触滑窗检查、首触、恒压及 Roll/Pitch，状态和事件经 ROS 2 发布 |
| 速度到轨迹 | `rpz_stream_bridge.py`、`rpz_stream_math.py` | 按力样本时间戳匹配实际关节反馈，计算轴向修正及吸盘姿态修正对应的关节建议 |
| Rolling 连续执行 | `python-overlay/admittance_pipeline/` 与 `python-overlay/robot_cartesian_motion/` | 保留单写入方。处理建议时效、预测窗口、制动尾段和停稳 |
| 录包 | `record-rpz-r2.sh` | 保存力、位姿、建议、目标批次、回执、电控状态和真空压力话题 |
| 逐侧配置 | 本目录的 `left-r2-*.yaml`、`right-r2-*.yaml`，以及 `active-model/` | 管理 20/30 mm/s、两侧输入话题和吸盘坐标，提供在途补偿、斜面及提前量候选 |

## 对接和验证

- [双臂运控接口](双臂联调.md)和[分步指令](docs/双臂分步指令.md)记录状态、结果与开阀顺序。
- [从开机到结束的逐步命令](01_从开机到结束_逐步命令.md)按终端说明上电、准备执行桥、启动会话、确认停稳和保存录包。
- [隔离验证记录](验证记录.md)包含分臂时长、适用配置和数据出处。
- [运控 ROS 2 接口](运控接入接口.md)列出预接触入口、两个开阀时机、吸附成功 Topic、状态及回执字段。
- 停用低通后，工控机以 20 mm/s 合成反馈验证分臂流程。右臂从启动到停发 3.397 s，左臂 3.380 s。实机停稳和吸附耗时待现场记录。
- 工控机读取回来的配置已对左右臂 20 份 r2 YAML 核验。执行桥下游依赖工控机已有的 Robot_sev、ROS 2 接口包、LA77 净力节点、标定档案和 URDF。版本化配置模板中的 `@ROBOT_HOME@` 由现场按部署位置替换。`active-model/current-model.urdf` 及实机档案由现场部署侧维护。
- 后续由 Codex 修改本项目时，同步更新工控机验证记录、桌面交付和本仓库。
