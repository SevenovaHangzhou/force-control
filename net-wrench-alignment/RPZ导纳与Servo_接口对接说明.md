# RPZ 导纳与 Servo 接口对接说明

**2026-12-17 联调补充。** 右臂已通过 [M2 内存执行器与 MuJoCo 合成接触试验](alignment-RPZ/verification/servo/M2联调记录.md)。M2 当前在首次提交时建立会话，直接提交较早采样的首帧会收到 Stale，同会话更换许可会收到 WrongOwner。模拟适配器以独立 P 点零速请求接管，保留后续采样时间，分别验证逐帧许可和会话许可。此处理只在验证目录生效。正式接入需冻结接管接口、反馈帧绑定、许可及换代规则。

**2026-12-17 · RPZ 侧代码基线 `870a61e` · 15 轴 · 离线联调提案**

[三份文档索引](README.md) · [RPZ 设计与实现](RPZ导纳_设计与实现.md) · [运控任务接口](运控与RPZ导纳_ROS2接口对接说明.md)

供 Servo 执行器和 RPZ 适配开发者核对。在当前力控仓库中，`TARGET`、`SIDE_HOLD`、`STOP` 等是离线记录，带 `shadow_only=true`。**正式跨域消息、端点、QoS 和执行时限尚待双方冻结。** 下文的事件名不能当作 ROS 话题或下发指令。当前实际执行基线走 Rolling。

## 1. 双方各交付什么

| 阶段 | RPZ → Servo | Servo → RPZ |
|---|---|---|
| 接管 | 任务与场景、参与侧、模型和标定、固定起点 P、保持轴与许可要求 | 接管结果、执行代次、执行会话、轴序、静止指令、实测反馈时间 |
| 跟踪 | Mink 单次求解后的关节速度候选，带源序号、源时刻、截止时间和许可标识 | 提议分别反馈接收、采纳、首次写入序号，另报限制原因、跟踪偏差、当前指令及实测 |
| 一侧保持 | 分箱先完成侧发 SIDE_HOLD，暂停产生新的联合候选 | 同侧 HOLD_ACK，含首个保持写入序号、静止指令及实测停稳 |
| 整组停车 | STOP，附唯一请求号、停因和本轮身份 | STOP_ACK，独立确认指令保持、实测停稳，提供完整已写轨迹和末次写入序号 |
| 回程交接 | RPZ 核对吸附、P 和 Q，组织固定 P 回程 | 执行器交出可追溯的 Q 保持锚点，停稳后换代，旧命令不能影响 Rolling |

**异步事件的边界。** 授权和吸附由业务侧提供。Servo 负责唯一硬件写入、约束和制动。RPZ 负责贴合计算和回程组织。运行中不叠加 Servo 与 Rolling，故障时不自动用旧 Rolling 窗口恢复运动。

## 2. 轴组、单位与参考系

| 任务 | 单次求解 | 速度数组 | 保持要求 |
|---|---|---|---|
| 左单臂或右单臂 | 选定侧 1 个 TCP 任务 | 对应关节链 7 项 | 另一臂与升降共 8 轴保持 |
| 双臂各抓一箱 | 同一实测快照、一次联合 QP | 按运行模型轴序剔除升降后的 14 项 | 升降保持。已确认保持的一侧在联合帧中保留 7 个零速项 |
| 双臂共抓一箱 | 待耦合约束和载荷验收 | 未开放 | 分箱入口拒绝，原因 `COUPLED_LOAD_POLICY_REQUIRED` |

绑定、保持指令和写入轨迹均使用完整 15 轴名称与顺序。**不能假定升降在首位或末位**。关节角度 rad、角速度 rad/s，升降位置 m、速度 m/s。RPZ 的局部 Roll/Pitch 和轴向进给已经变换到 TCP 并完成约束求解，Servo 按关节名读取速度，不再求 IK、叠加位姿误差或乘一次周期后当速度使用。

`q0` 是建议对应的实测关节锚点，`q1 = q0 + velocity_rad_s × prediction_horizon_s` 仅作单步预测核对。后续轨迹生成使用实时侧上一拍成功写出的指令状态，并检查反馈偏差。上游新目标节拍与实时写入节拍分别计时。

## 3. 会话与输入

一次接管创建一个会话。单侧绑定由下表字段和完整 `joint_names` 构成。双臂有各自的源信息和统一的执行身份。

| 字段 | 离线类型与含义 |
|---|---|
| `task_id`、`origin_id` | 非空字符串。任务号和 P 起点标识。运控协议中的 `p_id` 在 Q 生成，与这两个 ID 分开 |
| `epoch`、`session_id` | 正整数代次、非空执行会话 ID。由实时侧签发。模式切换后更新 |
| `source_session_id` | 该侧 RPZ 会话号的字符串表示，关联 alignment/status 中的 session |
| `model_id`、`scene_id` | 模型规范化文本摘要及场景版本，两侧必须一致 |
| `calibration_id`、`payload_id` | 逐侧标定和载荷标识，不能用另一侧替代 |
| `joint_names` | 绑定后的完整 15 轴。输出 TARGET 中该字段改为本帧速度的列名 |

每侧 FRAME 输入含 `snapshot` 与 `permit`。双侧使用 `snapshots.left/right`、`permits.left/right`。旧工具的 `CartesianSuggestion.qdot1` 只用于旧链路对照。RPZ 影子适配器从原始状态字典取得法向速度和局部角速度。

- snapshot 记录本侧身份、arm、valid、feedback_ok、全轴 positions、右或左 7 轴 anchor、joint_stamp_ns、sample_counter 和 status。status 提供相同源时刻、姿态同步状态、工艺阶段、输出有效性、模式及速度。采样计数来自独立腕力样本，死区内仍可更新。
- permit 记录相同身份、valid、permit_id、对应腕力 sequence、from_ns、until_ns、brake_ns 和七轴 lower_rad_s / upper_rad_s。许可颁发方应核实实际场景、起始状态范围、负载及完整停车包络。在用的影子许可只验证字段与速度边界，不能替代环境或制动校验。
- 所有绝对时间字段使用一致的纳秒时间域。事件年龄与定时器截止分开计算。真实接收端需把剩余有效时间换算到单调时钟，不允许复制旧帧刷新期限。输入过期、身份变化、许可撤销与时钟回退分别测试。

## 4. 从速度候选到保持

```mermaid
sequenceDiagram
    participant R as RPZ
    participant S as Servo 执行器
    participant M as 运控
    M->>R: P 点就绪和任务上下文
    R->>S: 请求绑定本轮任务和 15 轴保持状态
    S-->>R: epoch、session_id、指令和实测快照
    loop 每个有效新样本
        R->>S: TARGET，单臂 7 轴或双臂联合 14 轴
        S-->>R: 接收、采纳、写入与限制状态
    end
    opt 双臂分箱一侧先完成
        R->>S: SIDE_HOLD
        S-->>R: HOLD_ACK，保持指令和停稳证据
        R->>S: 联合候选，保持侧冻结
    end
    R->>S: STOP，锁存同一请求号
    S-->>R: STOP_ACK 和完整已写记录
    M-->>R: 各参与侧吸附确认，可早于停稳
    R->>R: 核对 Q 和各侧吸附
    R->>M: fixed-p/2 预规划及带箱校验
```

此图是双方目标时序。已实现的离线部分不创建通信端点。有效零速可继续跟踪，显式停止优先且锁存。贴稳与吸附可以先后到达。操作取消、失吸、撤权、资格失效或超时必须进入对应的停止流程。停止期间继续监测反馈，禁止迟到目标复活。

### TARGET

| 字段 | 单臂 | 双臂分箱 |
|---|---|---|
| `sequence` | 对应独立样本计数 | 一个联合递增序号。每侧源序号保存在 sources 内 |
| `source_ns`、`permit_id` | 单条目标直接携带 | `sources.left/right` 分别记录 source_ns、sequence、source_session_id、permit_id |
| `joint_names`、`velocity_rad_s` | 同序 7 项 | 同序 14 项，整帧接收或拒绝 |
| `valid_until_ns` | 源、指令、许可的最早截止 | 取所有参与侧的最早截止，包括保持侧 |
| `held_sides`、`arms` | 单臂直接提供 q0、q1、requested_tcp、achieved_tcp、achieved_cup | held_sides 列明保持侧，arms 包含仍在求解的逐侧预测 |

每帧计算 `截止 = min(源时间 + 指令 TTL, 指令自身截止, 许可截止 − 制动预留)`。有效期左闭右开，恰好到期也拒绝。求解后再次检查。允许跳号，重复或乱序不得续期。双侧时间差不得超过明确设置的 `max_skew_ns`。同一时刻全轴反馈必须相同，不同时刻使用较新快照复核锚点。任一侧保护失效都不能只采纳另一侧。

### SIDE_HOLD 与 HOLD_ACK

先贴稳或提前吸附的手臂请求保持。RPZ 用请求中的 arm、request_id 匹配保持回执。回执带本侧全部身份、`command_held=true`、`measured_stopped=true`、本侧 7 轴 q / measured_q 和 `first_held_write_sequence`。最后一项指该臂开始保持的首个实际写入序号，回放缺失时无法通过最终轨迹核对。等待期间不能延长旧目标的有效期。

### STOP、STOP_ACK 与 ExecutedTrace

STOP 绑定本轮身份和 request_id，重复停止不产生新会话。双臂 STOP 还包含 `arm_bindings`，保存左右各自的 source_session_id、calibration_id、payload_id。单臂回执沿用该侧全部身份，双臂回执和轨迹均须带同一组 arm_bindings。

| 记录 | 必要字段及检查 |
|---|---|
| STOP_ACK | request_id、trace_id、last_write_sequence、command_held、measured_stopped、measured_q[15]。两个停稳标志均须为真 |
| 轨迹头 | trace_id、joint_names[15]、complete=true、final=true、samples。回放另传容量 capacity 及按轴名索引的终止保持指令 held |
| 每拍样本 | write_sequence 连续，relative_ns 从 0 严格递增，written=true，q[15]、v[15] 有限且在边界内。包含实际写入的制动段 |
| P 与 Q | 首拍为 P 且静止，末拍为 Q 且静止，末序号与回执一致。Q 的实际反馈须满足各轴偏差门槛。升降全程不动，先停侧自指定写入序号起保持不动 |

**交接边界**。核验通过、各侧都已确认吸附时，CHECK_Q 才输出 `Q_VERIFIED`，其中 `handoff_ready=false`。RPZ 再按 fixed-p/2 组织 Q→R→P。运控以业务结果及搬运计划、带箱校验有效期判断接管。不得把 Q 核验、零速度或 Servo HOLD 用作搬运启动条件。

## 5. 联调检查与待冻结项

| 输入场景 | 预期结果 |
|---|---|
| 重复、乱序、错会话、未来时间 | 拒绝且不续期。独立计时仍运行 |
| 低于制动时间预算、求解后过期 | 停止，不给出可用目标 |
| 一侧先停，另一侧继续 | 收到匹配的 HOLD_ACK 后冻结该侧。旧样本不续期 |
| 轨迹缺行、保持漂移、实际 Q 不符、停车后失吸 | 禁止生成可供回程核验的 Q |
| 共抓一箱、缺少耦合约束 | 拒绝独立双臂策略 |

联调前需冻结正式接口版本、端点、类型、QoS、时间同步方式、反馈时效、许可颁发方、制动预算、跨侧时间差、撤销和停机重试规则、轨迹容量与导出失败语义。当前仓库只提供离线候选和测试，尚未验证真实 Servo 写入与切换。

[单臂快照和停车核对](alignment-RPZ/python-overlay/admittance_pipeline/servo_shadow.py) · [双臂联合判定](alignment-RPZ/python-overlay/admittance_pipeline/paired_rpz.py) · [约束求解](alignment-RPZ/python-overlay/admittance_pipeline/mink_servo.py) · [回放格式、测试与测时](alignment-RPZ/verification/servo/README.md)
