# 末端笛卡尔运动中的接触判断

`la77_net_wrench` 包提供独立节点 `/la77_contact_detector`。运控只需提供布尔参数 `end_Cartesian_motion_is_running`。默认同时申请双臂净力，左右臂各自判向、比较阈值、发布贴合指示。节点不下发运动、吸附或去皮命令。

## 运控订阅

订阅 `/motion/contact/status`（[la77_wrench_interfaces/msg/ContactStatus](src/la77_wrench_interfaces/msg/ContactStatus.msg)），一条消息同时给出两臂当前结果。运动开关为 true 时默认 50 Hz 发布，Reliable、Volatile、深度 1。运控端需加载更新后的 `la77_wrench_interfaces`。

| 左臂字段 | 右臂字段 | 含义 |
|---|---|---|
| `left_valid` | `right_valid` | 该侧有新鲜且有效的判定。未启用、等待数据、过期或失联时为 false |
| `left_success` | `right_success` | 该侧有效且持续满足合力和压向条件时为 true。只表示当前力符合贴合判据 |
| `left_stamp_ns` | `right_stamp_ns` | 各侧独立的净力采样时间，Unix 纳秒。无效时为 0 |

先看对应侧的 `valid`。有效时 `success=false` 表示尚未贴合。无效时 `success` 清为 false，运控应将该侧视为未知。左腕数据过期时，右腕仍可独立报告成功。运动停止或运控失联时发送一次双侧无效消息，随后静默。运控应在本轮运动内使用新鲜结果，停止或接收超时时清除缓存。

```bash
ros2 topic echo /motion/contact/status
```

## 运行流程

```mermaid
flowchart TD
    A[运控参数与变更事件] --> B{end_Cartesian_motion_is_running}
    B -->|false 或失联| C[撤销已有指示、退订并释放本客户端租约]
    B -->|true| D[向净力服务申请双臂数据并续约]
    D --> E[逐臂核对来源和有效性 配对同一时间戳的基座与腕部净力]
    E --> F[取最近 40 ms 矢量均值 基座反力主要向上选顶吸 其余选侧吸]
    F --> G{腕部压向占主导且合力超过阈值持续 50 ms}
    G -->|是| H[该臂 success 为 true]
    G -->|否| I[该臂 success 为 false]
    H --> J[同一条消息发布左右臂有效性与贴合结果]
    I --> J
```

- 开机时主动读取参数，监听 `/parameter_events`，默认每 100 ms 向运控 `get_parameters` 复核。运动停止时仅保留运控状态监听和必要的释放收尾。掉线后租约由服务端超时回收。
- 自动模式默认订阅同侧 `/la77_net_wrench/{side}/force_base`、`external_wrench` 和 `source_valid`。前两路须有相同的采样时间戳。逐臂对最近 40 ms 的各分量分别取均值，再判断方向和大小。窗口未满时该侧无效。
- **选模式**。净力服务用同帧关节角将净力转到 `base_footprint`。基座反力满足 `Fz > hypot(Fx,Fy)` 时选顶吸，其余选侧吸。方向变化无需重新申请租约。
- **判贴合**。在 `{side}_ft_sensor_link` 下同时满足 `hypot(Fx,Fy,Fz) > 10 N` 和 `-Fz > hypot(Fx,Fy)`，即腕部受压方向与负 Z 轴夹角小于 45°。左右臂独立计算，力矩不参与。等于边界、反向拉力或横向分量占主导均不通过。这个观察门限对应 RPZ 首触，不是静态质量预警或暂停门限。
- 按采样时间连续满足 50 ms 才报成功。重复发布不累计时间。条件不满足、模式或所用阈值变化时重新计时。失效或超时后需要新鲜数据。连续采集时从冷启动首帧到首次成功至少约 90 ms，另计租约和通信延迟。
- 默认源样本最长 30 ms，布尔状态 350 ms，运控参数 350 ms。重放、非有限力值、错误坐标系、失效、重复发布源、无数据均不保持正向指示。低频净力流需按实际周期核对时限。
- 保留 `/motion/contact/left/seated` 和 `/motion/contact/right/seated` 两个 `std_msgs/msg/Bool` 话题。确认贴合后首次发 true，持续满足时默认 50 Hz 重发。条件不再满足、运动结束或数据失效时，若曾发 true，补发一次 false，随后静默。
- 同向碰撞和持续惯性力仍可能触发。吸附成功、箱面姿态对齐、停稳以及运动许可由对应环节单独确认。判断节点不替代 RPZ 的独立资格检查。
- 使用 `short_window` 或 D 时，需要在空载静止阶段由其他授权客户端采好参考，并维持同侧租约至交接完成。最后一份租约结束会清除参考。判断节点从不把运动开始视为空载确认。D 仍按观测用途对待。

## 运控接入

运控节点全名已设为 `/alfa_curobo_motion`。[contact.yaml](contact.yaml) 为双 A10 试验配置，需在现场复核净力方向和触发时刻。

| 配置 | 约定 |
|---|---|
| `motion_node` | 默认 `/alfa_curobo_motion`，判断节点通过 `/alfa_curobo_motion/get_parameters` 读取运行开关 |
| `side_threshold_n`、`top_threshold_n` | 侧吸、顶吸均为 10.0 N，支持分别热调，必须为正数 |
| `direction_check` | 默认 true。关闭后跳过腕部压向检查，自动模式仅用基座净力，固定模式仍用腕部净力 |
| `invert_force_direction` | 默认 true，顶吸看基座 +Z。设 false 改为看基座 −Z。仅影响模式选择，不改变腕部压向 |
| `filter_window_ms`、`contact_confirm_ms` | 均值窗口 40 ms、持续确认 50 ms。分别设 0.0 可关闭对应处理。均值窗口最多容纳 256 帧，超出会重置 |
| `arm` | 默认 `both`，也可固定 `left` 或 `right` |
| `mode` | 默认 `auto`。固定 `side` 或 `top` 时只需腕部 `external_wrench` 和有效标志，仍检查压向 |
| `arm_parameter`、`mode_parameter` | 默认留空。仅在运控另提供相应字符串参数时填写参数名，分别覆盖 `arm`、`mode` |
| `status_topic` | 双臂结果话题，默认 `/motion/contact/status` |
| `output_topic` | 兼容单臂 Bool 话题，默认 `/motion/contact/{side}/seated`。单臂固定配置可直接指定完整话题名 |
| `publish_hz` | 持续通知频率。与净力采样和发布频率分别设置 |

自动判向需重新构建并配套更新净力服务和判断节点。启动前可用 `ros2 param get /alfa_curobo_motion end_Cartesian_motion_is_running` 核对运行开关。使用双 A10 独立净力服务，先加载 ROS 2 和本机已编译的安装环境。在本目录按现场 CPU27 启动方式执行以下命令。

```bash
bash start-contact.sh
```

也可使用 `bash start-contact.sh /绝对路径/现场配置.yaml`。两个阈值支持运行中修改，重启后重新读取文件。下列变量应设为经过确认的牛顿数，使用小数格式。

```bash
ros2 param set /la77_contact_detector side_threshold_n "$SIDE_N"
ros2 param set /la77_contact_detector top_threshold_n "$TOP_N"
```

## 本地验证

沿用 [净力服务复测环境](STREAMING.md#本地复测)，在本目录执行。后三项只允许回环测试域 199，使用模拟运控参数和合成共享内存。`test_contact_backends.py` 分别验证 C++ 和 NumPy 服务在两腕不同姿态下的判向。

```bash
python3 tests/test_contact.py
python3 tests/test_ros_contact.py
python3 tests/test_contact_backends.py
python3 tests/contact_smoke.py
```
