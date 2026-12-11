# RPZ执行流

> 2026-12-11 新增 r2.4-field 现场滑动去皮候选。双臂使用 0.2 s 标准差滑窗，最多等待 2 s。 [r2.4.1-field 去皮统计](docs/versions/r2.4.1-field.md) · [r2.4-field 版本说明](docs/versions/r2.4-field.md)

## 当前版本

**RPZ 2.0 r2.3** 支持双臂各贴一个箱子。先贴好、已吸附或无箱的一侧减速保持，对侧继续。双臂区分贴稳进入窗 13–17 N 与保持窗 11–19 N，合并结果带双侧结局和分段数据。分臂使用 20 或 30 mm/s，双臂联调用 20 mm/s。工控机隔离验证通过，双臂实机贴合与吸附待验收。 [r2.3 发布与代码包](https://github.com/SevenovaHangzhou/force-control/releases/tag/rpz-2.0-r2.3)

| 版本 | 优化方向 |
| --- | --- |
| [r2.4.1-field（候选）](docs/versions/r2.4.1-field.md) | 每次去皮记录六轴统计并标记超限轴 |
| [r2.4-field（候选）](docs/versions/r2.4-field.md) | 双臂采用 0.2 s 标准差滑窗，最多等待 2 s |
| [r2.3](docs/versions/r2.3.md) | 分开贴稳与保持判据，新增 PARTIAL、按侧吸附确认和分段数据 |
| [r2.2](docs/versions/r2.2.md) | 接入双臂联合执行器和联合停稳回执 |
| [r2.1](docs/versions/r2.1.md) | 停用 15 Hz 低通并完成工控机验证 |
| [r2.0](docs/versions/r2.0.md) | 固化分臂连续前探和贴合基线 |
| [1.0](docs/versions/1.0.md) | 右臂实机基线，验证首触制动、RPZ 贴合和停稳保持 |

各版本的改动动机、验证结果和源码差异见 [版本记录](CHANGELOG.md)。

[双臂按侧启动（备选功能）](双臂联调.md#optional-per-arm-start)

## 分臂流程

轴向恒压和 Roll/Pitch 直接使用当前去皮样本。首触为 **10 N 连续两个更新周期**。前探搜索预算为 **60 mm**，首触后贴合行程预算为 **30 mm**。贴合目标 **15.3 N**，以 **200 ms** 均值进入 **13–17 N** 作为停发条件。Rolling 保持确认预算为 **3 s**。测试时现场操作泵阀，正式接入时由运控负责泵阀、真空及起吊。

```mermaid
flowchart TD
  A["运控预接触到位并交出写入权"] --> B["按侧启动会话并去皮"]
  B --> C["连续前探并监测六维净力"]
  C -->|"10 N 连续两周期"| D["继续前进并启用 Roll/Pitch"]
  C -->|"搜索预算耗尽"| X["停发并报告 BOX_NOT_FOUND"]
  D -->|"200 ms 均值进入 13–17 N"| E["SEATED，停发修正"]
  D -->|"运控确认本轮吸附成功"| F["ENDED_BY_SUCTION，提前停发"]
  E --> H["Rolling 制动、HOLDING、交还写入权"]
  F --> H
  H --> R["运控核对任务回执和真空"]
```

## 全程源码地图

下表的短文件名以 `runtime/la77-rpz-direct.GPHEwAB5/` 为基准。

| 环节 | 代码 | 输入、处理和输出 |
| --- | --- | --- |
| 选臂和启动 | `prepare-right-rpz-r2.sh`、`prepare-left-rpz-r2.sh`、`run-right-rpz-r2.sh`、`run-left-rpz-r2.sh` | 校验侧别、速度档、执行桥配置和运行锁。左右臂共享一段式控制代码 |
| 节点与生命周期 | `start-right-rpz-15p3.sh`、`left-a10.launch.py`、`check-left-net.py`、`check-right-net.py` | 复用或发现净力节点，启动录制和贴合节点。左臂加载 A10 吸盘位姿 |
| 业务编排 | `right-rpz-r2.py` | 共用分臂编排。接收预接触、吸附成功和停止 Topic，连接执行桥并回报会话状态 |
| 去皮、首触和贴合 | `alignment-src/integ_surface_alignment/src/node.cpp`、`core.cpp`、`config.cpp` | 对齐净力和位姿，计算吸盘轴向力、滑动去皮、首触、恒压及 Roll/Pitch，状态和事件经 ROS 2 发布 |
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
