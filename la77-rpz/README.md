# LA77 双臂净力与 RPZ 导纳贴合

[净力 r6](la77-dual-net-wrench/r6/) · [贴合 r2.4](rpz/) · [全程源码地图](#source-map) · [单臂运控接口](rpz/运控接入接口.md) · [双臂任务回执](rpz/双臂联调.md)

**2026-12-15 目录合并。** r6 负责回答“吸盘受了多大的外力和力矩”，RPZ 负责依据轴向力和弯矩调整进给与倾角。两者共用一个维护目录，仍有各自的进程、版本和测试记录。净力可独立订阅。通用六维拖动和关节柔顺不参与这条贴合流程。

> **接入状态**　下图虚线表示待适配的接口。当前仓库里的 r6 与 RPZ 模板不能直接拼接上机。右臂仍有旧 B8 模板，现场双臂均为 A10。

## 数据与控制流程

```mermaid
flowchart TD
  A["Runtime-LOG 同步快照<br/>关节位置和双腕六轴计数"] --> B["r6 按侧校验、去重、换算"]
  C["双 A10 质量、质心、URDF<br/>本次会话零偏"] --> D["扣除静态工具重力、重力矩和零偏"]
  B --> D
  D --> E["按侧发布传感器原点的净力和净力矩<br/>带源时间戳、另发有效性和覆盖标志"]
  E -. "待统一话题、节点发现与有效性检查" .-> F["RPZ 对齐净力和实际吸盘位姿<br/>转到吸盘参考点"]
  P["关节反馈、工具变换与实际吸盘位姿"] --> F
  F --> G["按臂计算轴向进给及 Roll / Pitch 修正"]
  M["运控预接触到位、任务授权与停止请求"] --> G
  G --> H["执行桥按时间戳配对反馈<br/>生成运动建议"]
  H --> I["单臂执行或双臂联合执行<br/>Rolling 唯一写入方"]
  I --> J["实际运动、制动和停稳回执"]
  J --> A
  J --> P
  J --> K["运控核对侧别结果与真空反馈<br/>负责泵阀和起吊决策"]
```

## 一轮贴合如何结束

以下以 [左臂标准档](rpz/runtime/la77-rpz-direct.GPHEwAB5/left-r2-20.yaml) 和 [右臂历史标准档](rpz/runtime/la77-rpz-direct.GPHEwAB5/right-r2-20.yaml) 的 20 mm/s 参数为例。轴向力指吸盘坐标系下按配置确定正负号的压紧力。直接比较传感器原始 Fz 会遗漏坐标转换和会话处理。

```mermaid
flowchart TD
  A["运控到预接触位并交权"] --> B{"所选侧净力、姿态、去皮合格？"}
  B -->|否| X["拒绝启动并记录原因"]
  B -->|是| C["连续前探，搜索预算 60 mm"]
  C -->|未触及且耗尽预算| D["本侧 BOX_NOT_FOUND"]
  C -->|连续两周期达到 10 N| E["首触后保持连续进给<br/>目标 15.3 N，调整 Roll 和 Pitch"]
  E -->|贴稳判据满足| F["本侧停止修正并保持"]
  E -->|收到本轮有效吸附确认| G["本侧提前停发并保持"]
  D --> H{"参与侧都已结束？"}
  F --> H
  G --> H
  H -->|否| I["已完成侧保持，另一侧继续<br/>检查保持窗及阀门通知状态"]
  I -->|另一侧结束| H
  H -->|是| J["核对最后一批轨迹与 HOLDING<br/>交还写入权，回报各侧结果"]
  L["运行中保护故障或停稳超时"] --> Y["中止并记录故障，双臂模式联停"]
```

- **贴稳**　标准 YAML 的贴合行程预算为 30 mm。进入稳力候选要求相邻两个 200 ms 窗口各自均值在 13–17 N 内，且各窗峰峰值 ≤ 5 N。详见 [core.cpp](rpz/runtime/la77-rpz-direct.GPHEwAB5/alignment-src/integ_surface_alignment/src/core.cpp) 的 `seat_valid_windows`。进入候选、控制器停稳、真空确认是三个不同事件。
- **双臂**　先贴稳侧保持窗为 11–19 N。运控通知开阀后，按当前会话等待该侧吸附确认。单侧无箱可能产生 `PARTIAL`，必须逐侧核对 `outcome` 和真空。详见 [双臂联调](rpz/双臂联调.md)。

<a id="source-map"></a>

## 全程源码地图

| 环节 | 从这里读源码 | 重点核对 |
| --- | --- | --- |
| 01 现场配置 | [导入 A10](la77-dual-net-wrench/r6/import_profile.py) · [启动入口](la77-dual-net-wrench/r6/start-a10.sh) | 侧别、模型、共享内存来源、启动标识与本次零偏 |
| 02 同步读取 | [source.py](la77-dual-net-wrench/r6/src/la77_net_wrench/la77_net_wrench/source.py) | 快照时序、传感器计数去重、左右侧数据有效性 |
| 03 净力计算 | [Python](la77-dual-net-wrench/r6/src/la77_net_wrench/la77_net_wrench/compensation.py) · [C++](la77-dual-net-wrench/r6/src/la77_net_wrench/native/compensation.cpp) | 原始计数除以 10000，再扣除本侧零偏、工具重力及它对传感器原点的力矩。保留方向，尚未补偿惯性 |
| 04 发布与诊断 | [node.py](la77-dual-net-wrench/r6/src/la77_net_wrench/la77_net_wrench/node.py) · [coverage.py](la77-dual-net-wrench/r6/src/la77_net_wrench/la77_net_wrench/coverage.py) | `WrenchStamped`、源时间戳、`source_valid`、`coverage_supported` 与诊断 |
| 05 任务入口 | [分臂编排](rpz/runtime/la77-rpz-direct.GPHEwAB5/right-rpz-r2.py) · [双臂入口](rpz/runtime/la77-rpz-direct.GPHEwAB5/run-dual-rpz-r2.sh) · [左侧发现](rpz/runtime/la77-rpz-direct.GPHEwAB5/check-left-net.py) · [右侧发现](rpz/runtime/la77-rpz-direct.GPHEwAB5/check-right-net.py) | 预接触、净力发布者、生命周期、Rolling 写入权和任务编号 |
| 06 同步与参考点 | [吸盘位姿](rpz/motion-integration/motion_cup_pose.launch.py) · [输入与去皮](rpz/runtime/la77-rpz-direct.GPHEwAB5/alignment-src/integ_surface_alignment/src/node.cpp) · [参数](rpz/runtime/la77-rpz-direct.GPHEwAB5/alignment-src/integ_surface_alignment/src/config.cpp) | 对齐实际位姿，核对传感器到吸盘的平移和旋转。力矩换参考点需计入力臂 |
| 07 贴合控制 | [状态与姿态](rpz/runtime/la77-rpz-direct.GPHEwAB5/alignment-src/integ_surface_alignment/src/core.cpp) · [轴向进给](rpz/runtime/la77-rpz-direct.GPHEwAB5/alignment-src/integ_surface_alignment/src/forward.cpp) | 前探、首触、力误差、倾角修正、贴稳与保护 |
| 08 运动建议 | [执行桥](rpz/runtime/la77-rpz-direct.GPHEwAB5/rpz_stream_bridge.py) · [运动计算](rpz/runtime/la77-rpz-direct.GPHEwAB5/rpz_stream_math.py) | 按力样本时间戳配对反馈，输出受约束的运动建议 |
| 09 单写入与停稳 | [单臂](rpz/python-overlay/admittance_pipeline/stream_runner.py) · [双臂](rpz/python-overlay/admittance_pipeline/dual_execution.py) · [联合跟踪](rpz/python-overlay/admittance_pipeline/dual_stream_runner.py) | 目标配对、单侧先停、双侧保持、制动及回执 |
| 10 回溯 | [录制](rpz/runtime/la77-rpz-direct.GPHEwAB5/record-rpz-r2.sh) · [净力验证](la77-dual-net-wrench/r6/verify.py) · [贴合验证](rpz/verification/r2/) | 按任务、侧别、源时间对照力、姿态、建议、执行结果与真空 |

<a id="compatibility"></a>

## r6 接入 RPZ 前要核对什么

| 接口 | 仓库现状 | 接入要求 |
| --- | --- | --- |
| 净力入口 | r6 发布 `/la77_net_wrench/{side}/external_wrench`，BEST_EFFORT、深度 8。RPZ 当前监听 `/la77_rpz_direct/{side}/channels/{side}/external_wrench` | 统一逐侧订阅配置及录制清单，并对照实际消息类型、时钟、频率、坐标系和新鲜度 |
| 发布者发现 | 旧检查脚本查找 `wrench_compensation_node` 和生命周期服务。双臂入口发现两侧都缺失时会调用现场 `start-net.sh` | 新增 r6 识别和状态检查，确保净力只有一个来源。仅重映射话题仍可能触发旧节点启动 |
| 工具与执行 | r6 为双 A10。右侧模板引用 `rpz_right_b8_cup`，旧双臂文档记录 14 轴 | 使用右 A10 实测标定和工具变换，核对实际运行域轴序及保持策略。不能只改坐标系名称 |
| 零偏与去皮 | r6 按会话扣除零偏。r2.4 另有预接触 0.2 s 残差滑窗，最多等待 2 s | 明确下游是否保留本轮相对基线。不得重复扣工具重力或把接触力写回传感器零偏。消费端核对 90 分钟有效期、覆盖与诊断 |
| 放行证据 | [r6 记录](la77-dual-net-wrench/CHANGELOG.md) 与 [r2.4 记录](rpz/docs/versions/r2.4.md) 各自独立 | 先隔离回放正常、过期、断流和重复发布场景，再验证单臂和双臂。历史模块测试不能代替联合验收 |

后续统一在 `codex/la77-rpz` 开发。稳定的联调组合应同时记录净力和贴合的提交号、工具版本、接口配置与验证结果。现场标定、会话零偏和录包保留在现场。
