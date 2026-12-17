# RPZ 导纳设计与实现

**2026-12-17 · 代码基线 `870a61e` · 双 A10 · 适用于力控开发、调试和验收**

[文档索引](README.md) · [运控与 RPZ 的 ROS 2 接口](运控与RPZ导纳_ROS2接口对接说明.md) · [RPZ 与 Servo 的接口提案](RPZ导纳与Servo_接口对接说明.md)

RPZ 管理从预接触位 P 到箱面、再带箱回到固定 P 的动作。它根据吸盘中心的净力与弯矩调整进给、Roll 和 Pitch。运控提供吸附状态和带箱校验，在 P 之后接手运输。独立的六自由度手推预测节点不参与抓箱。

## 1. 三条代码路径

| 路径 | 组成 | 当前用途 |
|---|---|---|
| 默认执行 | r6 净力 → C++ RPZ → Python 建议桥 → Mink 跟踪 → Rolling | 常驻单臂或双臂，回程使用 fixed-p/2 |
| C++ 共进程 | 净力、同帧 FK、RPZ 和建议桥在一个进程内运行，保留下游执行器 | 可选 `--native`，已做隔离验证，适用条件见 [native](native/README.md) |
| Mink + Servo 影子 | 直接从 RPZ 法向速度和局部角速度生成关节速度候选 | 可离线验证左、右单臂和双臂分箱，未连接硬件写入 |

默认链路和共进程路径生成 `CartesianSuggestion` 时使用阻尼最小二乘法 DLS。影子路径直接调用 Mink 做一次约束求解。三者的计算耗时和执行能力需分别评价。

```mermaid
flowchart TD
    A[运控将所选手臂送至 P] --> B[检查 A10 净力资格、位姿、基线与执行权]
    B --> C[沿配置的箱面法向前探]
    C --> D{检测到首触}
    D -->|未触及且预算耗尽| X[保持或停车，报告无箱]
    D -->|是| E[法向调压和局部 Roll、Pitch 修正]
    E --> F[逐侧贴稳或提前吸附确认]
    F --> G{全部参与侧吸附确认且 Q 停稳}
    G -->|失败或失吸| Y[中断并保留结果]
    G -->|通过| H[RPZ 生成 Q 到 R 到 P 的带箱回程]
    G -->|通过| J[运控从固定 P 并行预规划运输]
    H --> K[带箱校验通过后由 Rolling 执行回程]
    K --> L[P 点实测位置、姿态和停稳复核]
    L --> M{回程与搬运计划均有效}
    J --> M
    M -->|是| N[结束贴合会话并通知运控接管]
    M -->|否| Y
```

## 2. 输入、参考点和单位

- r6 从 Runtime-LOG 读取同步关节和腕力，按独立计数去重。两侧各自换算六维力，扣除工具静态重力、重力矩和本会话零偏。运动惯性、软管外力及泵振动仍可能进入结果。
- RPZ 用 `/la77_net_wrench/{side}/external_wrench` 的采样时间和 `/rpz/{side}/actual_cup_pose` 的实测时间配对。校验本侧传感器、模型、标定、会话、采集资格和覆盖。零偏有效期从本次零偏采样窗口的末帧时间起算 90 分钟。
- 原点 S 为传感器，C 为吸盘计算中心，T 为运动 TCP，B 为规划参考系。力用 N，力矩用 N·m，长度用 m，局部角度用 rad，时间用 s。旋转矩阵 `R_C_S` 把 S 系分量转到 C 系，`r_SC` 是在 S 系表示的 S 到 C 向量。
- 双 A10 当前记录中，传感器到 tool0 为 117.2 mm。贴合模板使用 142.7 mm 的计算中心，二者相差 25.5 mm。该中心需随实物核对，不能从名称推断工具压缩量。

```text
F_C = R_C_S · F_S
M_C = R_C_S · (M_S − r_SC × F_S)
F_axial = policy.axial_force_sign × F_C.z
F_axis  = forward.force_sign × dot(n, R_B_C · F_C)
```

`F_axial` 是吸盘局部压紧力，`F_axis` 是固定接近方向的投影。当前标准 20 档开启 `stop_on_stable_force`，压力调节和贴稳使用局部轴向压紧力，固定方向投影仍参与保护。吸盘倾斜时二者可能不同。

## 3. 贴合控制

**方向选择。** `surface_mode` 在配置时确定。水平侧吸 `horizontal_side` 的进给方向 n 与物理向上正交。箱顶顶吸 `top_suction` 按配置的向下方向，沿用与竖直向下夹角不超过 15° 的几何检查。物理向上由 `forward.up_reference` 给出。顶吸刚度估计由 `forward.estimate_top_stiffness` 独立启用。业务名称 RPZ 中的 Z 表示单轴进给自由度，实际位置增量为 `n × Δs`。

**前探与修正。** 只有接收本轮任务并通过基线检查才前探。搜索阶段不做 Roll/Pitch 修正。连续首触后在同一执行流中调节姿态与压紧力。基础阻尼导纳关系如下，实际实现还会应用限幅、状态门控、可选在途补偿和保护。

```text
deadzone(x,d) = sign(x) × max(|x| − d, 0)
v          = k_f × deadzone(F_target − F_measured, d_f)
omega_roll = k_r × deadzone(M_C.x, d_r)
omega_pitch= k_p × deadzone(M_C.y, d_p)
omega_B    = R_B_C · [omega_roll, omega_pitch, 0]
v_TCP      = v · n − omega_B × (p_C − p_T)
```

式中 `v · n` 表示标量速度乘以单位方向向量，`omega_B × (p_C − p_T)` 表示向量叉乘。使用实际处理周期积分。局部 Yaw 修正为零，完整姿态按局部旋转合成。执行侧只消费一次组合建议，不叠加预览量。

### 标准 20 档的判据

以下数值来自 [左臂模板](alignment-RPZ/runtime/la77-rpz-direct.GPHEwAB5/left-r2-20.yaml) 与 [右臂模板](alignment-RPZ/runtime/la77-rpz-direct.GPHEwAB5/right-r2-20.yaml)，其他档位和现场配置要单独核对。

| 阶段 | 条件 | 结果 |
|---|---|---|
| P 点基线 | 0.2 s 滑窗，最长等 2 s，各力轴标准差 ≤2 N、力矩轴 ≤0.2 N·m，空载合力 ≤5 N，并检查位姿稳定 | `validate_only=true`，记录统计，不重复扣零偏 |
| 搜索 | 进给上限 20 mm/s，搜索预算 60 mm | 无箱时停止继续压入，按任务模式处理 |
| 首触 | 轴向压紧力连续两次更新达到 10 N | CONTACT，进入贴合 |
| 调压 | 目标 15.3 N，误差死区 0.2 N，Roll/Pitch 弯矩死区各 0.45 N·m | 调整进给及姿态，贴合行程预算 30 mm |
| 贴稳 | 相邻两个不重叠的 200 ms 窗分别满足均值 13–17 N、峰峰值 ≤5 N | SEATED，停止修正。压力达标仍需与姿态和吸附效果分别核对 |
| 保持 | 200 ms 均值在 11–19 N，逐侧监测开阀等待与吸附状态 | 失去保持或超时按状态机处理 |
| 保护 | 轴向上限 35 N、侧向上限 35 N、合力矩上限 12 N·m，另有各阶段位姿、速度、行程和时效检查 | 异常停止建议并进入相应故障处理 |

首触、贴稳、真空吸牢和机械臂停稳是四个不同事件。现场无有效压力传感器时，须另行约定可靠的吸附成功和失吸来源。不能从开阀回执或合力台阶直接推出吸附成功。

## 4. 执行、回 P 和交权

- **单臂**按任务选择 left 或 right，非参与轴保持。双臂各抓一箱时，先完成侧保持，另一侧继续。任一侧保护故障导致联停。双臂共抓同一箱需要相对位姿和内力约束，未按分箱策略开放。
- **P** 是本轮前探前冻结的起始构型和实测 TCP 位姿。**Q** 是吸附后确认的停车点。**R** 是从 Q 按任务给出的每侧脱离向量、保持吸盘姿态到达的中间点。R→P 恢复原关节构型，避免冗余机械臂在终点换解。
- 所有参与侧确认吸附并在 Q 停稳后，RPZ 发 `carry_plan_request`，运控从 P 预规划后续搬运。同时 RPZ 生成回程并发 `return_plan`。预规划成功与带载路径许可相互独立，前者不能代替后者。
- 回程许可必须覆盖执行预算。RPZ 返回 P 后复核关节、实际 TCP、控制器保持及搬运计划有效性，关闭本轮输入和贴合会话。运控核对任务、P、场景、路径和搬运计划标识及期限，且成功码为 `RETURNED_TO_P_AND_HOLDING`、`returned_to_p=true`、`handoff_ready=true` 时才接管。不得重复回撤。
- 独立 Servo 影子的 `Q_VERIFIED` 仅用于检查停车记录。真实执行业务仍以 [fixed-p/2 契约](alignment-RPZ/docs/return-to-p.md) 为准。

## 5. 周期、优化与验证

| 环节 | 现有方式 | 排查重点 |
|---|---|---|
| 净力 | 双腕各约 500 Hz，原始环按采集计数去重 | 源时间、计数回退、环丢帧、标定和覆盖 |
| RPZ | 标准周期 20 ms，输入、同步及建议时限各按配置检查 | 区分实际周期抖动与力值振动，按原始样本保护 |
| Rolling | 标准规划周期 30 ms，初始提前量 180 ms，替换提前量与窗口长度各 160 ms，点间隔 20 ms | 提前量和窗口长度有不同作用，不能相加当作实际延迟 |
| Mink 影子 | 一次求解单臂或双臂，检查逐帧许可及单步碰撞 | 模型未覆盖的环境和制动全过程需要额外校验 |
| 泵振动 | 自适应陷波目前仅离线回放 | 需要可靠泵状态、同时间轴净力和无接触片段，接触后冻结估计。原始保护通道独立 |

`policy.step_budget_dt_s` 用于为周期抖动预留单步位移和转角余量，默认 0 保持原行为。启用后用 `max(实际周期, 设计周期)` 计算单步对应的速度上限，积分和加速度仍使用实际周期。现场选值需依据真实周期分布。不能用滤波或延长 TTL 掩盖超时。

截至该基线，26 项影子测试和 13 项固定 P 隔离回归通过。15 轴合成模型双臂分箱每组 1,000 帧，适配段 P99 约 1.31 ms。该值不含真实采集等待、网络、Servo 写入及机械响应。CPU27、实际工具几何、带箱全链和共箱协作仍需独立验收。

## 6. 代码与复核入口

| 要查的问题 | 入口 |
|---|---|
| 净力如何计算，如何提供会话档案 | [双 A10 净力](net-wrench/dual-a10/README.md) |
| 首触、贴稳和压力控制 | [C++ 核心](alignment-RPZ/runtime/la77-rpz-direct.GPHEwAB5/alignment-src/integ_surface_alignment/src/core.cpp) · [ROS 生命周期](alignment-RPZ/runtime/la77-rpz-direct.GPHEwAB5/alignment-src/integ_surface_alignment/src/node.cpp) |
| 任务接收、选臂及收尾 | [常驻执行器](alignment-RPZ/python-overlay/admittance_pipeline/dual_execution.py) · [回程与审批](alignment-RPZ/python-overlay/admittance_pipeline/return_session.py) |
| 附着载荷、回 P 和搬运预规划 | [回程生成](alignment-RPZ/python-overlay/admittance_pipeline/return_path.py) · [运控交接](alignment-RPZ/python-overlay/admittance_pipeline/motion_handoff.py) |
| 共进程构建和切换 | [C++ 入口](native/README.md) |
| 时序数据、离线回放和故障注入 | [时序说明](alignment-RPZ/docs/timing.md) · [Mink 影子用例](alignment-RPZ/verification/servo/README.md) |
