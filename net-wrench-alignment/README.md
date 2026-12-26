# 净力节点与 RPZ 导纳贴合

[双 A10 净力准入更新](alignment-RPZ/docs/versions/d-a10-contract.md) · 原生 D 和 physical 共用输入质量检查，支持启动复核后常驻发布。RPZ 预接触窗口只核验，不重复扣零。

## 对接与设计文档

| 读者 | 文档 | 主要内容 |
|---|---|---|
| 运控、任务调度 | [运控与 RPZ 导纳 ROS 2 接口](运控与RPZ导纳_ROS2接口对接说明.md) | fixed-p/2 业务话题、吸附确认、带箱校验、搬运预规划和交权 |
| Servo 执行器开发 | [RPZ 导纳与 Servo 接口](RPZ导纳与Servo_接口对接说明.md) | 离线接口提案、速度候选、有效期、分臂保持、停车和已写轨迹 |
| 力控开发与联调 | [RPZ 导纳设计与实现](RPZ导纳_设计与实现.md) | 计算原理、控制判据、单臂与双臂分箱、回 P、源码及验证入口 |

## 运行入口

[可选 C++ 共进程入口](native/README.md)：双腕共享采集，同帧净力、位姿和 RPZ 建议在同进程生成。当前为隔离验证版本。

[独立净力节点](net-wrench/dual-a10/) · [静态质量门限](net-wrench/dual-a10/static-quality.yaml) · [RPZ 导纳贴合](alignment-RPZ/) · [源码地图](#source-map) · [接口与验收](#compatibility)

一套仓库维护同一条感知链。r6 只发布净力和诊断，不接管运动。各业务独立订阅，无需为每个应用另启补偿进程。

```mermaid
flowchart TD
  A["Runtime-LOG 同步快照"] --> B["独立净力节点 r6"]
  C["双 A10 模型和各自会话零偏"] --> B
  B --> D["左右腕净力、有效性、覆盖和诊断"]
  D --> E["导纳贴合 · 本轮接口适配"]
  D --> F["自由拖动 · 影子预测"]
  D -.-> G["碰撞检测 · 待接入"]
  D -.-> H["关节柔顺 · 待接入"]
  E --> I["预接触检查 → 姿态与进给建议"]
  I --> J["执行桥 · 单一运动写入方"]
  J --> K["吸附确认后由 RPZ 校验并执行 Q→R→P，运控并行预规划"]
  K --> L["实测位姿与停稳确认后交还运控"]
```

实线表示已有代码路径，虚线表示后续用途。本轮未做真机联动。运动中净力仍含惯性影响，不能直接当作碰撞判据。

<a id="source-map"></a>

## 全程源码地图

| 环节 | 从这里读源码 | 重点核对 |
| --- | --- | --- |
| 01 现场配置 | [导入 A10](net-wrench/dual-a10/import_profile.py) · [启动入口](net-wrench/dual-a10/start-a10.sh) | 侧别、模型、共享内存来源、启动标识与本次零偏 |
| 02 同步读取 | [source.py](net-wrench/dual-a10/src/la77_net_wrench/la77_net_wrench/source.py) | 快照时序、传感器计数去重、左右侧数据有效性 |
| 03 净力计算 | [Python](net-wrench/dual-a10/src/la77_net_wrench/la77_net_wrench/compensation.py) · [C++](net-wrench/dual-a10/src/la77_net_wrench/native/compensation.cpp) | 原始计数除以 10000，再扣除本侧零偏、工具重力及它对传感器原点的力矩。保留方向，尚未补偿惯性 |
| 04 发布与诊断 | [node.py](net-wrench/dual-a10/src/la77_net_wrench/la77_net_wrench/node.py) · [coverage.py](net-wrench/dual-a10/src/la77_net_wrench/la77_net_wrench/coverage.py) | `WrenchStamped`、源时间戳、`source_valid`、`coverage_supported` 与诊断 |
| 05 输入契约 | [按侧校验](alignment-RPZ/python-overlay/admittance_pipeline/net_input.py) · [运行中检查](alignment-RPZ/python-overlay/admittance_pipeline/node.py) | 唯一来源、序列号、时效、模型、零偏与覆盖 |
| 06 业务节点 | [贴合源码与控制流程](alignment-RPZ/) · [自由拖动预测](../cartesian-admittance/) | 各自计算修正，不回写净力 |
| 07 接入与验收 | [生成配置](alignment-RPZ/render_a10.py) · [离线测试](alignment-RPZ/test_net_input.py) | 现场文件仅本地使用 |

<a id="compatibility"></a>

## 接口与验收

- `/la77_net_wrench/{side}/external_wrench` 为 WrenchStamped，BEST_EFFORT，深度 8。按侧使用 `left_ft_sensor_link` 或 `right_ft_sensor_link`，保留源时间，单位 N 和 N·m。伴随同侧 `source_valid` 和 `coverage_supported`。共享 `/la77_net_wrench/diagnostics` 按侧名和序列号区分。
- r6 独占重力与零偏扣除。预热后空载静止、无接触时取得本次零偏，整轮固定，90 分钟过期。贴合只检查预接触 0.2 s 滑窗，首触观察门限为 10 N，保持窗为 11–19 N，轴向保护上限为 35 N。原始均值用于统计，不再减一次。旧 C++ 节点缺少 `bias_owner=r6` 时执行桥拒绝建议。
- 静态质量门限单独登记为 X/Y 预警 12 N、Z 预警 10 N、暂停 16 N，见 [static-quality.yaml](net-wrench/dual-a10/static-quality.yaml)。这些值不替代 RPZ 首触、贴合或吸附判据。
- 双侧十吸嘴。传感器原点到 tool0 为 117.2 mm。贴合参考点暂沿用原模板 142.7 mm，距 tool0 为 25.5 mm。此处为几何假设，须按实物核实，不能代替压缩量测量。
- 2026-12-15 开发版已做离线配置与接口校验。上机前按 [应用接入说明](alignment-RPZ/运控接入接口.md) 重建节点，并验证诊断、反馈同时间戳配对、重复发布与断流处理、当前轴序及停稳交权。历史 r2.4 的现场结果独立保留。
