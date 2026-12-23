# 运控与 RPZ 导纳贴合：ROS 2 接口对接说明

[双 A10 净力准入更新](alignment-RPZ/docs/versions/d-a10-contract.md) · 原生 D 和 physical 共用输入质量检查，支持启动复核后常驻发布。RPZ 预接触窗口只核验，不重复扣零。

**fixed-p/2 交接约定**　同一任务只处理首个终态。FAILED、ENDED、PARTIAL 或独立复核失败均结束本次交接，迟到的成功结果不能恢复授权。REJECTED、STOP_PENDING 不触发领取。复核期间可撤销，返回轨迹前再次检查结果新鲜度、计划和路径许可期限。

[方案 A 接入候选](alignment-RPZ/motion-integration/preseat/README.md) 当前停用，不允许自主启泵或新增泵阀权限。独立于下述 fixed-p/2 入口，未更改回程。

[三份文档索引](README.md) · [RPZ 导纳设计与实现](RPZ导纳_设计与实现.md) · [RPZ 与 Servo 的接口提案](RPZ导纳与Servo_接口对接说明.md)

本页描述常驻执行器的运控业务接口。Servo 侧的 TARGET、STOP_ACK、Q_VERIFIED 等目前是离线回放记录，运控接管只认第 6 节规定的本轮结果和有效计划。

**联调候选 2.0 · 2026-12-16 · `fixed-p/2` · 双 A10 · ROS 2 Humble**

适用范围：常驻执行器启用 `--return-to-p`，支持左臂、右臂或双臂。本文描述现有代码，不把待接入的运控逻辑写成已完成。本文可单独转发，所有业务话题均给出绝对名称。

快速查阅：第 2 节列出全部业务话题；第 3 节给出时序和发送示例；第 5 节定义带箱校验；第 6 节给出接管判据；第 8 节只供排查内部链路。

## 1. 运控端需要做什么

**运控把机械臂送到预接触位 P；RPZ 负责从 P 前探、贴合、带箱经脱离点 R 返回固定 P，运控同时预规划 P 后的轨迹；运控收到本轮成功交权结果后，再从 P 开始抽离、运输。** P 是本轮起始 TCP 位置和姿态，不是 Home，也不是贴稳点。运控不得重复执行原来的接触点到 P 回撤段（如 `contact_retreat`、`contact_return`）。

| 环节 | 运控 / 业务侧 | RPZ 力控侧 |
|---|---|---|
| 任务前 | 选臂、匹配侧吸或顶吸配置，建立订阅；将所选臂移到 P，确认静止、空载、无接触并完成写入权协调 | 检查净力来源、实测位姿、服务和执行器；等待就绪消息 |
| 前探与贴合 | 发一次本轮就绪，监听各臂状态；禁止另一条轨迹同时下发 | 记录 P，检查基线，前探、判首触、调压及 Roll/Pitch 贴合，冻结实测 P，跟踪 Rolling 回执 |
| 吸附 | 逐侧发送阀门通知，由既有运控或电控链控制泵阀；提供可靠的吸附成功、失吸事件 | 每侧贴稳或确认吸附后保持；等全部参与侧确认后停稳 |
| 带箱回程 | 并行预规划搬运并接收 Q→R→P 轨迹，按真实箱体、场景和载荷做校验，回传同一条轨迹的允许或拒绝结果 | 保留执行权，生成并执行分段带载轨迹，检查 P 点位置、姿态和停稳 |
| 交权 | 只按第 6 节判据接管，继续抽离、运输 | 关闭建议输入和贴合会话，发布任务结果，正常回到 IDLE |

**上机前需双方落实三件事：**

1. **吸附判据**：现场反馈真空压力传感器已拆除。请运控明确成功和失吸信号的来源、责任方、时限。开阀回读、贴稳、六维力突变都不直接等于吸牢。没有可靠确认时不得伪造成功。
2. **带箱校验**：需有一个运控或约定的校验节点订阅 `return_plan` 并回复 `return_clearance`。RPZ 已实现请求和等待；没有有效回执就不会开始回程。校验方不下发回程轨迹。
3. **执行权切换**：常驻执行器启动脚本检查 Rolling 目标发布者为 0，任务准入检查恰好为 1（RPZ 执行器）。运控如果常驻持有另一个发布者，即使不发包也可能被拒。需约定如何释放及重新取得写入权。业务结果没有替运控创建发布器或切换 JTC 的功能。

> **模式选择**：`side` 只选手臂。水平侧吸 `horizontal_side`、箱顶顶吸 `top_suction` 由分臂 YAML 的 `surface_mode` 及法向决定，configure 后冻结。当前 `precontact_reached` 不解析接触类型、`grasp_mode`、目标压力或 P 坐标。若按任务动态切换接触类型，需要另行约定协议；不要仅在 JSON 加字段。

## 2. 业务接口速查

运控实现 **7 类发布、4 个订阅**。双臂的开阀通知按两条独立话题创建。回 P 模式即便只用右臂，也使用下表的公共任务话题。

**统一编码**：`std_msgs/msg/String`，`data` 放一个 UTF-8 JSON 对象的序列化文本。QoS 为 **RELIABLE、VOLATILE、KEEP_LAST**；表中深度为 RPZ 端配置。先建立订阅并等待发现，尤其是只发送一次的计划和结果。下表的时限是 RPZ 收到消息时检查的消息年龄，不是双方等待响应的超时。

| 方向（从运控看） | 完整 Topic | 深度 | 必填业务字段（另加公共字段） | 触发条件 / 消息年龄 |
|---|---|---:|---|---|
| 发布 | `/motion/rpz/precontact_reached` | 10 | `side`、`return_to_p:true`、第 3 节任务上下文、所选侧的 `left_ready:true` / `right_ready:true` | P 点就绪，< 1 s |
| 发布 | `/motion/rpz/left/notify_valve_open` 或 `/motion/rpz/right/notify_valve_open` | 10 | 无；由话题确定侧别 | 该侧贴稳且仍在保持窗，开阀前，< 1 s |
| 发布 | `/motion/rpz/suction_confirmed` | 10 | `side` 为 `left` 或 `right` | 外部确认该侧吸牢，< 0.5 s，且时间不早于本轮受理 |
| 发布 | `/motion/rpz/suction_lost` | 10 | `side` 为参与侧之一 | 该侧失吸立即发，< 1 s，整轮中断 |
| 订阅 | `/motion/rpz/carry_plan_request` | 1 | 第 5 节 Q 实测、固定 P 和任务上下文 | 仅预规划，禁写 Rolling |
| 发布 | `/motion/rpz/carry_plan_status` | 10 | 第 5 节关联键、计划状态及期限 | 消息年龄 < 1 s |
| 发布 | `/motion/rpz/return_clearance` | 10 | 第 5 节关联键、`path_id`、`accepted`、`clear_until_ns` | 校验完成，< 1 s，且时间不早于计划请求 |
| 发布 | `/motion/rpz/end` | 10 | 无 | 取消当前任务，< 1 s；不是急停或松阀命令 |
| 订阅 | `/motion/rpz/status` | 10 | 见第 4 节 | 周期状态，标准配置 20 ms；可能跳过短暂状态 |
| 订阅 | `/motion/rpz/return_plan` | **1** | 见第 5 节 | 原轨迹停稳并通过本地检查后发一次；需回复 |
| 订阅 | `/motion/rpz/result` | 10 | 见第 6 节 | 拒绝、停止处理中或终态；按任务关联并去重 |

**封装示例（Python，运控端）**

```python
import json
from std_msgs.msg import String

def encode(node, task_id, **fields):
    payload = {**fields, "task_id": task_id, "stamp_ns": node.get_clock().now().nanoseconds}
    return String(data=json.dumps(payload, allow_nan=False, separators=(",", ":")))

# 收到消息后：data = json.loads(msg.data)
# 预接触字段见第 3 节。
```

**公共字段与去重规则**

- `task_id`：非空字符串，长度 1 至 128；建议全局唯一。一次抓取从 P 到交权始终用同一 ID，两臂共享。当前任务及最近 128 个已结束 ID 的重复启动会被忽略；进程重启后去重历史不保留。
- `stamp_ns`：发出该条消息时的 **ROS 时钟整数纳秒**，非浮点秒、非字符串、非单调时钟；`0 ≤ now_ns - stamp_ns < 上表限值`，未来时间无效。所有发送方需对时。JSON 使用完整 64 位整数，避免经过浮点数或 JavaScript Number 丢精度。
- `side`：任务级为 `left`、`right`、`both`，必须匹配启动组选臂。吸附成功与失吸是逐侧事件，不能发 `both`。布尔值使用 JSON 的 `true` / `false`，不写成字符串或数字。
- 无效 JSON、错误类型、过期、错任务和不符合时机的事件可能被静默忽略。没有单独的启动 ACK 服务；用匹配 `task_id` 的状态或结果确认。超时先查本轮状态，不能换新 ID 盲目重启。

## 3. 正常时序与报文

```mermaid
sequenceDiagram
    participant M as 运控
    participant R as RPZ 常驻执行器
    participant V as 带箱路径校验方
    M->>R: precontact_reached（P 已停稳、选臂、return_to_p）
    R-->>M: status：TARE → PAIRING → TRACKING
    Note over R: 前探、首触、调压与姿态贴合
    loop 每个参与侧独立完成
        R-->>M: status：该侧 SEATED 且在保持窗
        M->>R: 该侧 notify_valve_open
        R-->>M: status：该侧 valve_pending=true
        Note over M: 既有运控或电控链按现场顺序操作泵阀，确认真实吸附
        M->>R: suction_confirmed（单侧）
        R-->>M: status：该侧 SUCTION_CONFIRMED
    end
    Note over R: 全部参与侧吸附确认，接触处停稳，保留写入权
    par 固定 P 后的搬运规划
        R->>M: carry_plan_request（只算，禁止执行）
        M-->>R: carry_plan_status（READY 或失败）
    and 带箱退离
        R->>V: return_plan（Q 到 R 到 P）
        V->>R: return_clearance（同轮、同曲线、有效期）
        R->>R: 通过后执行回程并停稳
    end
    alt 校验通过且回程监测就绪
        R-->>M: status：RETURNING_TO_P → P_HOLDING
        R-->>M: result：RETURNED_TO_P_AND_HOLDING，handoff_ready=true
        Note over M: 核实交接后从 P 开始抽离和运输
    else 拒绝、失吸、超时或其他故障
        R-->>M: result：FAILED 或 ENDED，不按成功交接
    end
```

以下示例都是 `String.data` **内部**的 JSON。示例时间戳仅说明格式，实际发送需现场取时；示例 ID 不能跨任务复用。

**P 点就绪**。下例用双臂；单臂须同时删掉未选侧的 extraction。单右臂改为 `"side":"right"` 且只需 `right_ready:true`，左臂同理。运控按当前场景提供每侧在链基座系表达的脱离向量。示例方向及距离仅供解析，实际必须按箱体支撑和障碍物确定。RPZ 在首批运动前记录当前反馈和已保持位置，不需要运控再发 P 坐标。

```json
{"task_id":"pick-042","stamp_ns":1797382800000000000,"side":"both","return_to_p":true,"left_ready":true,"right_ready":true,
 "protocol":"fixed-p/2","scene_id":"scene-7","payload_id":"box-A","destination_id":"drop-2",
 "extraction":{"left":{"frame":"arm_carriage","delta_m":[0,0,0.03]},
               "right":{"frame":"arm_carriage","delta_m":[0,0,0.03]}}}
```

**逐侧开阀与确认**。以左臂为例，左臂达到 `outcome="SEATED"` 且 `in_hold_window="true"` 后，向 `/motion/rpz/left/notify_valve_open` 发送：

```json
{"task_id":"pick-042","stamp_ns":1797382802150000000}
```

等待本轮 `status.left.valve_pending == true`，由既有运控或电控链操作阀门。这个标志只表示 RPZ 已登记等待，**不是物理开阀成功，也不是开泵授权**。收到通知后该侧暂停保持窗复核，等待吸附确认的固定预算为 **3 s**；重复通知不会延长它。外部确认吸牢后再发：

```json
{"task_id":"pick-042","stamp_ns":1797382802550000000,"side":"left"}
```

右臂同样单独发送，不要求左右同时开阀。常规路径建议先贴稳再通知开阀；代码也允许在本侧已首触但尚未贴稳时接受真实吸附确认，**不会强制要求先收到开阀通知**。RPZ 还需等内部保持服务确认，预算 0.5 s。收到 `outcome="SUCTION_CONFIRMED"` 才表示该侧的吸附确认已被处理。不能仅凭 `hold_requested=true` 判断。

**失吸或主动取消**。失吸优先发具体侧别到 `/motion/rpz/suction_lost`；主动结束发 `/motion/rpz/end`。两者不是必须连续发送的命令。

```json
{"task_id":"pick-042","stamp_ns":1797382802900000000,"side":"left"}
```

```json
{"task_id":"pick-042","stamp_ns":1797382802900000000}
```

收到 `STOP_PENDING` 只是已请求停止。仍需等最终结果及实际停稳确认。运控要继续监视吸附；RPZ 不代替泵阀控制，也不会在失败时自动松箱。

## 4. 如何读 `/motion/rpz/status`

外层 `state` 是整轮任务状态，臂内 `phase` 是该侧贴合状态。**不要把 `status.state`、`status.left.phase`、`result.status` 当成同一个字段。**

| 任务状态 | 含义及运控动作 |
|---|---|
| `IDLE` | 无活动任务，`task_id` 为 null。可准备新任务，但不能据此推断上一轮成功。 |
| `TARE` | 检查 P 点基线，r6 扣重力和会话零偏；RPZ 不会再扣一次。 |
| `PAIRING` | 等所选侧合格的建议，双侧标准配置要求源时间差 ≤25 ms。 |
| `TRACKING` | 前探、首触、姿态贴合或逐侧等待。按各侧字段判断开阀时机。 |
| `WAIT_SUCTION` | 全部参与侧进入保持，正在等吸附。它是对外显示状态，不保证每轮都能看到；不要等它才处理先贴稳的一侧。 |
| `RETURN_CHECK` | 接触处停稳，等待带箱校验及回程监测就绪。以收到的 `return_plan` 触发校验，不要等另一条状态消息。 |
| `RETURNING_TO_P` | RPZ 执行回程，继续监测失吸、结束指令和执行异常。 |
| `P_HOLDING` | P 点核对已完成，正在收尾。尚不能仅据此接管。 |
| `BLOCKED` | 执行器阻塞，例如停稳或输入关闭未确认。查明原因再恢复，不自动重发。 |

**状态示例（仅展示关键字段，双臂任务中左侧先贴稳）：**

```json
{
  "task_id": "pick-042", "side": "both", "state": "TRACKING",
  "stamp_ns": 1797382802100000000, "both_in_window": false,
  "returned_to_p": false, "handoff_ready": false,
  "left": {
    "phase": "ALIGNED_CANDIDATE", "reason": "STABLE_FORCE_OUTPUT_STOPPED",
    "session": 7, "source_stamp_ns": 1797382802090000000,
    "in_entry_window": "true", "in_hold_window": "true",
    "seat_mean_force_n": "15.3", "hold_requested": true,
    "valve_pending": false, "outcome": "SEATED"
  },
  "right": {"phase": "ALIGNING", "session": 8, "outcome": "INCOMPLETE"}
}
```

| 字段 | 实际类型及含义 |
|---|---|
| `task_id`、`side`、`stamp_ns` | 任务号、启动组选臂、发布时刻。只处理匹配当前任务且新鲜的消息。空闲状态可能仍保留上轮逐侧统计。 |
| `left`、`right` | 只出现参与侧。每侧 `session` 是整数，`source_stamp_ns` 是力样本时间，单位 ns；未取得时可为 null。不可用另一侧 session 代替。 |
| `phase`、`reason` | 字符串。常见阶段有 IDLE、TARE、SEARCHING、ALIGNING、ALIGNED_CANDIDATE、FAULT；保持或回程时原因可能为 SUCTION_HOLD、RETURN_MONITOR。 |
| `in_window`、`in_entry_window`、`in_hold_window`、`search_limit_held` | 从 DiagnosticStatus 透传的 **字符串** `"true"` / `"false"` 或 null。不要对非空字符串直接做布尔转换。 |
| `seat_mean_force_n`、`seat_peak_to_peak_n`、`seat_valid_windows`、`cumulative_forward_m`、`cumulative_angle_rad` 等 | 状态中是数字文本或缺失值；要校验后转换。结果中的同名测量项已转换为数值或 null。 |
| `hold_requested`、`valve_pending`、`both_in_window` | JSON 布尔。分别表示该侧已请求保持、正在等吸附确认、全部参与侧保持窗有效。单臂时 `both_in_window` 只检查所选侧。 |
| `outcome` | `INCOMPLETE`、`SEATED`、`SUCTION_CONFIRMED`、`BOX_NOT_FOUND`；结果还可能是 `FAILED`。逐侧状态不替代整轮终态。 |
| `rolling_sequence`、`planning_ms`、`timing` | 执行观测项，可能为空。timing 按 approach / return 给出周期、超期数、跳过周期、最大耗时及最小发送余量。 |
| `path_id`、`return_points`、`returned_to_p`、`return_errors`、`p_holding_stamp_ns`、`handoff_ready` | 回程阶段按进度出现。状态话题中的 handoff_ready 不作为交权信号，成功值以 result 为准。 |

公共状态未直接转发 `contact_reported`、`seated_reported` 或 `surface_mode`。若业务需要首触时刻，可只读订阅第 8 节的逐侧事件和诊断，并将事件的 session 与本轮该侧匹配。不要把第一次出现 ALIGNING 当作阀门回执。

## 5. 带箱回程：运控需要校验什么

详见[固定 P 架构与配置](alignment-RPZ/docs/return-to-p.md)。前探开始时冻结 P，全部参与侧吸附确认且 Q 停稳后，RPZ 先发搬运预规划请求，再独立生成 Q→R→P 并请求带箱校验。预规划结果与带箱校验互不替代。

两个请求与两个响应必须匹配 `protocol="fixed-p/2"`、`task_id`、`p_id`、`scene_id`、`payload_id`、`destination_id`、`model_id`。每条消息有独立的 ROS 纳秒 `stamp_ns`。p_id 每轮随机生成。运控按版本化 ID 解析真实场景、箱体质量和外形、实际吸附变换及目的地，缺项拒绝。同箱双臂刚性约束未实现，禁止直接使用。

**预规划请求** `/motion/rpz/carry_plan_request` 含关联键、`plan_only:true`、`extraction`、`joint_names`、`loaded_sides`、`sessions`、逐侧确认时间 `suction_ns`、按轴序的 `p_position` 和 `q_measured`，以及逐侧 `p_tcp`、`q_tcp`（frame、tip、xyz 米、xyzw）。从静止的固定 P 起算，保留冗余关节分支。Q 用于确认实际抓取关系。两类请求可跨话题乱序到达。

**预规划回执** `/motion/rpz/carry_plan_status` 回传关联键、发送时间、`state`。成功时为 `READY`，须含非空 `plan_id`、`start_checked:true`、未来的 `valid_until_ns`。失败发 `FAILED`，场景或负载变更发 `INVALIDATED` 并通知 end，旧计划作废。仅第一条有效 READY 建立缓存。先到 P 时仅等待 carry_timeout_s。先算完时只缓存，严禁抢写。失效后本轮不得接管，重新评估并重新规划。

### 5.1 入参：`/motion/rpz/return_plan`

| 字段 | 类型 | 校验侧用法 |
|---|---|---|
| `task_id`、`stamp_ns` | string、int64 | 匹配活动任务，记录请求时间。 |
| `request_id`、`path_id` | string | 请求随机标识、64 个十六进制字符的 SHA-256 路径标识。以 `task_id + path_id` 作为审批键；回传原串，不由另一语言重新序列化后计算。 |
| `model_id` | string | 运行模型摘要，须和本轮实际校验模型匹配；不是箱体模型。 |
| `joint_names` | string[M] | 精确轴序。不要写死 7、14 或 15 轴；单臂任务也可能包含保持轴。 |
| `loaded_sides` | string[] | 已确认持箱的手臂列表。回 P 模式应与参与侧集合一致。 |
| `sessions` | object | 例如 `{"left":7,"right":8}`。与本轮逐侧状态核对。 |
| `spacing_ns` | int64 | 相邻点的均匀间隔，单位 ns；不是绝对执行时间。 |
| `position`、`velocity` | number[N][M] | N 行轨迹点，列与 joint_names 一一对应。旋转轴用 rad、rad/s；如含直线轴，按相应轴契约使用 m、m/s。无独立加速度数组。 |

回程请求继承预规划请求的全部上下文，刷新 stamp_ns，新增 request_id、path_id、r_index、spacing_ns、position 和 velocity。r_index 为从零开始的 R 行号。Q 用最后确认的停稳锚点，可能与 q_measured 存在允许的跟踪差。


**校验方建议实现顺序：**

1. 按 `task_id` 查到本轮箱体、持箱侧、吸附变换、载荷和场景。消息不包含箱体几何、质量、障碍物或完整现场模型，不能只凭 `model_id` 判通过。
2. 核对模型、侧别、session、轴序、有限数值、N ≥ 2、每行 M 列、数组同形及 `spacing_ns > 0`。首行对应停点，末行对应 P。轨迹可能较大，应按现场 `max_points` 验证 DDS 消息容量及传输耗时。
3. 第 i 行相对时间为 `i × spacing_ns × 1e-9` 秒，从 0 开始。按相邻点的位置和速度做三次 Hermite 插值；检查整段带箱扫掠、关节和动力学约束、另一侧机械臂及场景碰撞。速度是每秒物理量，计算 Hermite 的切向量需乘段时长。不要只检查首尾点。
4. 校验结果只对这条曲线有效。不得改变位置、速度、时间或关节顺序后仍放行原计划。缺数据、校验失败、模型或任务不符时不得给出肯定回执。校验工作不要阻塞失吸及取消回调。

### 5.2 出参：`/motion/rpz/return_clearance`

以下为**拒绝示例**，实际 path_id 须原样回填。通过时只在实际校验通过后将 `accepted` 设为 JSON 布尔 `true`。

```json
{"protocol":"fixed-p/2","task_id":"pick-042","p_id":"p42","model_id":"demo","scene_id":"scene-7","payload_id":"box-A","destination_id":"drop-2","path_id":"0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef","stamp_ns":1797382803600000000,"accepted":false}
```

接收条件：任务处于 `RETURN_CHECK`、任务号和路径号相符、`stamp_ns ≥ 计划请求时间` 且消息年龄 < 1 s。**第一条匹配回执生效**；`accepted` 缺失、不是布尔 true 或明确为 false，均按拒绝处理。错误任务号或路径号被忽略。无需回传整条轨迹、request_id 或 side。未实现校验服务时，禁止用固定 true 替代。

准许回执另含 `clear_until_ns`，收到时剩余时长须大于 return_timeout_s，直至交权都须有效。校验等待与回程监测各使用一次 clearance_timeout_s。通过后，若保持点已变、反馈失效或回程监测未就绪，RPZ 仍会中止。回程期间出现失吸发 `suction_lost`；不能用第二条 clearance 撤销此前许可。

## 6. 交权判断与异常处理

### 6.1 唯一的正常接管条件

订阅 `/motion/rpz/result`。下例为**单右臂任务的精简成功结果**；可选统计字段已省略。

```json
{
  "task_id":"pick-043","side":"right","stamp_ns":1797382815000000000,
  "status":"SUCCEEDED","reason":"RETURNED_TO_P_AND_HOLDING",
  "returned_to_p":true,"handoff_ready":true,
  "path_id":"abcdef0123456789abcdef0123456789abcdef0123456789abcdef0123456789",
  "p_id":"p43","scene_id":"scene-7","carry_plan_id":"carry43","carry_state":"READY",
  "valid_until_ns":1797382820000000000,"clear_until_ns":1797382820000000000,
  "return_points":121,"p_holding_stamp_ns":1797382814980000000,
  "return_errors":{"right":{"position_error_m":0.0003,"orientation_error_deg":0.1}},
  "right":{"outcome":"SUCTION_CONFIRMED","reason":null}
}
```

运控使用 [MotionHandoff.claim](alignment-RPZ/python-overlay/admittance_pipeline/motion_handoff.py)，核对 path_id、p_id、scene_id、carry_plan_id、有效期及逐侧吸附结果。调用方需在接管时重新检查实际负载、场景、P 全轴位置与速度、TCP 和执行权，并确保唯一写入者。每个成功事件仅消费一次。

成功意味着：回程最后一批轨迹已确认，执行器已经检查停稳，实际关节反馈的 FK 与 P 位置及姿态误差合格，建议入口与 RPZ 会话关闭成功。**即使 `returned_to_p=true`，若随后清理失败，也可能 `handoff_ready=false`。** 不得仅看 `SUCCEEDED`、`IDLE`、某一侧结果或某一次控制器 HOLDING。

### 6.2 结果字段

| 字段 | 用途 |
|---|---|
| `status`、`reason` | 整轮状态和原因。临时、拒绝结果可能只有公共字段和这两项。 |
| `accepted_stamp_ns`、`first_seated`、`seat_gap_s`、`first_seated_wait_s` | 受理时刻、先贴稳侧、两侧贴稳时间差、首侧贴稳到记录的保持时刻间隔。无对应事件可为 null。 |
| `<side>.outcome`、`<side>.reason` | 逐臂结局与原因。某一侧已吸附不代表整轮成功。 |
| `<side>.timestamps_ns`、`seconds_from_accept` | tare_ready、contact、seated、suction_confirmed、holding 等事件，分别给出时间戳及相对受理秒数。suction_confirmed 是内部保持请求的记录时刻，不是外部压力采样时间。 |
| `<side>.search_peak_force_n`、`axial_peak_force_n`、`seated_mean_force_n`、`held_mean_min_n`、`held_mean_max_n` 等 | 力、运动量及稳定窗统计。基线质量与失败原因见 `tare_quality`、`tare_failure`，另有六轴标准差、等待时间、统计文件名等。 |
| `returned_to_p`、`handoff_ready` | 是否确认回 P、是否可正常交权。缺失一律按未确认处理。 |
| `path_id`、`return_points`、`p_holding_stamp_ns` | 计划标识、轨迹点数、P 点最终保持时间；可能在失败时缺失。区分接触点停稳与 P 点停稳应看 p_holding_stamp_ns。 |
| `return_errors.<side>.position_error_m`、`orientation_error_deg` | 各侧实测 TCP 位置误差（m）和旋转夹角（°），不是三个欧拉角的逐轴差。 |
| `timing.approach`、`timing.return` | 各段 `period_ms`、`cycles`、`overruns`、`skipped`、`max_work_ms`、`max_wake_late_ms`、`min_send_margin_ms`。没有执行的段可能缺失。 |

### 6.3 开发时至少覆盖这些分支

| 状态 / 原因示例 | 运控处理 |
|---|---|
| `REJECTED`：RETURN_MODE_MISMATCH、RETURN_ARM_MISMATCH、BOTH_ARMS_AT_PRECONTACT_REQUIRED | 核对实例配置、任务 side 和 ready 布尔值。单臂缺 ready 时也可能收到带 BOTH_ARMS 的原因码。 |
| `REJECTED`：DUAL_EXECUTION_BUSY_OR_BLOCKED、DUAL_EXECUTION_NOT_READY | 检查当前任务、RPZ 诊断、服务、发布者数量；拒绝不表示其他任务已停。 |
| `STOP_PENDING` | 中间状态，继续等待终态；不能发起下段运动。 |
| `ENDED` / OPERATOR_ENDED | 任务已结束，不代表回 P。核对实际位置、停稳与持箱状态后处理。 |
| `FAILED`：DUAL_TARE_NOT_READY、NO_FRESH_TARGET_PAIR、侧别:SEAT_LOST | 检查 P 点接触、净力资格、时间配对或贴合丢失。不要默认已退回。 |
| RETURN_INCOMPLETE_GRASP、RETURN_SUCTION_TIMEOUT、侧别:VALVE_HOLD_TIMEOUT、SUCTION_LOST:侧别 | 回 P 模式不自动处理部分持箱；保留真实持箱侧和实际位置，转异常处理。 |
| RETURN_CLEARANCE_REJECTED、RETURN_CLEARANCE_TIMEOUT、RETURN_MONITOR_TIMEOUT、RETURN_HOLD_LOST | 不执行未获确认的回程。核对路径号、响应时间、监测握手与保持反馈。 |
| RETURN_EXTRACTION_IK、RETURN_EXTRACTION_DEVIATION、RETURN_PATH_CAPACITY、RETURN_ANCHOR_CHANGED、RETURN_TRAVEL_LIMIT、RETURN_INPUT_INVALID:侧别 | 轨迹不完整、停点变化、回程超限或反馈失效。保留记录，不能直接直线补回 P。 |
| RETURN_TIMEOUT、RETURN_POSE_MISMATCH:侧别、RETURN_JOINT_MISMATCH:侧别、ROLLING_HOLD_TIMEOUT | 位置、姿态或停稳未确认，不交权继续运输。 |
| 长时间无状态、结果丢失、进程重启、未知原因码 | 不推断成功。按运控故障流程核对实际停稳和持箱；结果为 VOLATILE，当前无历史结果查询或接管 ACK 服务。 |

上表列典型错误，不是封闭枚举。旧双臂模式可能返回 `PARTIAL` 或 `BOTH_ARMS_SEATED_AND_HOLDING`，旧单臂模式可能返回 `SEATED_AND_HOLDING` 或 `ENDED_BY_SUCTION`。**这些均不能代替回 P 成功。**

## 7. 运行参数与联调选择

| 项目 | 当前实现 |
|---|---|
| 通信环境 | ROS 2 Humble，现场约定域 77；双方确认实际 ROS_DOMAIN_ID、RMW、网络可达性、QoS 和时钟一致。 |
| 选臂 | 常驻入口 `run-dual-rpz-r2.sh --return-to-p <left或right或both> <策略文件>`；执行组由启动参数固定。Python 分进程和可选 C++ 共进程共用业务接口。 |
| 首触 / 贴稳 | 标准 20 档：轴向压紧力连续两周期达到 10 N 判首触，目标 15.3 N。相邻两个不重叠的 200 ms 窗均值均在 13–17 N，且各窗峰峰值 ≤5 N，才判贴稳；保持窗 11–19 N。不是吸附成功判据。 |
| 方向 | 侧吸沿水平箱面法向进退，顶吸沿配置的向下法向调压，Roll/Pitch 绕吸盘局部轴调整。不要把业务 Z 当成固定坐标系的 -Z。 |
| 采集与执行 | 标准配置：净力每腕约 500 Hz，RPZ 约 50 Hz；Rolling 规划周期 30 ms、点间隔 20 ms，控制器回执按本轮序列核对。这些是配置，不是实测保证。 |
| 主要等待预算 | 预接触基线窗口 0.2 s，最多等待 2 s；执行器等待进入 SEARCHING、获得首对建议分别默认 4 s。阀门通知后 3 s，确认保持服务 0.5 s；标准 Rolling 停稳预算 3 s。 |
| 回程现场策略 | `position_tolerance_m`、`orientation_tolerance_deg`、`suction_timeout_s`、`clearance_timeout_s`、`return_timeout_s` 为正数；`extraction_s`、`recovery_s`、`max_extraction_m`、`held_tolerance`、`carry_timeout_s` 均为正，`max_points` 为 ≥7 的整数。模板值为空，须现场填写。吸附等待与逐侧阀门计时属于不同判据，外层超时需覆盖本轮全部阶段。 |

## 8. 诊断和底层接口（联调查阅）

以下接口由力控、执行桥和运行环境内部使用。运控任务节点完成第 2 节的消息交互即可，不应另外逐帧累加 RPZ 增量、调用每个内部服务，或向同一 Rolling 入口重复发轨迹。

| 接口 | 类型 / 说明 |
|---|---|
| `/la77_net_wrench/{side}/external_wrench` | `geometry_msgs/msg/WrenchStamped`，BEST_EFFORT、深度 8，原采样时间。左/右 `{side}_ft_sensor_link`，传感器原点，N、N·m。已扣工具静态重力和会话零偏，运动惯性仍可能存在。 |
| `/la77_net_wrench/{side}/source_valid`、`coverage_supported` | 同前缀，`std_msgs/msg/Bool`。来源有效与标定覆盖独立判断，覆盖不代表误差保证。 |
| `/la77_net_wrench/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray`；看侧别、源进程、标定 ID、模型、零偏时间和 `bias_owner=r6`。零偏会话有效期 90 min。 |
| `/rpz/{side}/actual_cup_pose` | `geometry_msgs/msg/PoseStamped`，当前模板参考系 `arm_carriage`，吸盘中心实测位姿，m、四元数 xyzw。TCP 与吸盘中心可能不同，不能只改 frame 名。 |
| `/rpz_direct/{side}/alignment/status`、`event` | 同前缀，`diagnostic_msgs/msg/DiagnosticArray`；RELIABLE，深度分别为 1、10。读取 `status[0].message` 和 `values` 的键值；事件含 CONTACT、SEATED、SEAT_LOST 或故障。可观测 `surface_mode`、`pressure_axis_reference_x/y/z` 和 `session`。 |
| `/rpz_direct/{side}/alignment/delta_rpy`、`delta_translation_preview`、`target_pose_preview` | 前两项为 `geometry_msgs/msg/Vector3Stamped`，分别为局部角增量 rad 和参考系位移 m；第三项为 `geometry_msgs/msg/PoseStamped`。仅观测，BEST_EFFORT、深度 1。 |
| `/rpz_direct/{side}/alignment/{start,stop,reset,confirm_suction_hold,monitor_return,notify_valve_open,confirm_contact_stop}` | 内部 `std_srvs/srv/Trigger`，部分按配置创建。这里的 notify_valve_open **服务**与第 2 节的业务同名**话题**不同。常驻执行器自行编排，运控不要重复调用。 |
| `/rpz_dual_{side}_adapter/set_input_enabled` | 内部 `std_srvs/srv/SetBool`。关闭建议流不能证明机械臂停稳。 |
| `/rpz_dual_{side}_adapter/{side}/suggestion` | `admittance_trial_interfaces/msg/CartesianSuggestion`，含源时间、期限、模型/标定身份和运动学建议，供执行器消费。不是运控业务命令。 |
| `/robot_description`、`/joint_states`、`/la77_dual/retest/rt_feedback_1khz` | 模型 `std_msgs/msg/String`、关节反馈 `sensor_msgs/msg/JointState`；最后一项是当前 Python 分进程模板用于同时间戳配对的 `control_msgs/msg/DynamicJointState`，C++ 共进程直接复用同帧关节快照。 |
| `/rt/arms/rolling/target_batch`、`/rt/arms/rolling/state` | 执行器下发 `robot_rt_control_interfaces/msg/RollingJointTargetBatch`，读取 `RollingJointControlState`。核对 epoch、序列、接受结果、停止原因和实际反馈。单独看到 HOLDING 不能证明回 P。 |

`{side}` 需替换为 left 或 right。**旧单臂脚本**使用 `/motion/rpz/{side}/precontact_reached`、`.../end`、`.../status`、`.../result`，没有本版回程协议；即便仅做单右臂回 P 也不要混用旧接口。独立 `cartesian-admittance` 手推预测节点不参与箱面贴合。当前业务层没有需要运控逐点调用的 MoveCartesian Action。

## 9. 首次联调验收

1. **连通性**：先在隔离环境确认 11 类接口的名称、类型、QoS、时钟和发布者数量。可用 `ros2 topic info -v /motion/rpz/return_plan`、`ros2 topic echo /motion/rpz/status --once` 只读检查；没有 return_plan 发布端时先检查是否启用回 P 模式。
2. **单臂正常链**：发唯一 task_id，核对基线、前探、逐侧贴稳、开阀登记、吸附确认、校验请求、P 点误差及唯一终态。确认运控接手后不会再退一遍。
3. **双臂不同时到达**：先贴稳侧先处理，另一侧继续；未全部确认不得回 P。单侧无箱或失吸不能走成功接管分支。
4. **错误注入**：在隔离域验证旧时间戳、重复任务、错误 side、旧 path_id、校验拒绝与超时、回程中取消、停稳未确认。检查失败时没有成功交权。
5. **记录**：按 task_id 关联全部业务话题、两侧净力和位姿、alignment 事件、执行桥建议、Rolling 状态、关节反馈、现场泵阀及吸附判据。区分已跑通的离线/隔离测试和仍待现场验证的带箱全链路。

**实现依据（仓库内路径，fixed-p/2）**：以 `net-wrench-alignment/alignment-RPZ/` 为根，业务消息见 `python-overlay/admittance_pipeline/dual_execution.py`，路径与回执见同目录 `motion_handoff.py`、`return_path.py`、`return_session.py`、`dual_stream_runner.py`，配置见 `return-to-p.template.json`、`runtime/la77-rpz-direct.GPHEwAB5/*-r2-20.yaml` 及 `active-model/pipeline-r2-20.json.template`。本文件为联调说明，尚无实机带箱端到端验收结论。
