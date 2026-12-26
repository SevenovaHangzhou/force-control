# LA77 双臂贴合判断节点 · ROS 2 运控通信接口

**运控节点 `/alfa_curobo_motion` 负责维护一个布尔参数，订阅一个双臂状态话题。** 判断节点 `/la77_contact_detector` 独立判断左右臂，运控无需指定侧吸或顶吸，也无需直接调用净力服务。

| 方向 | 接口 | 类型与约定 |
|---|---|---|
| 运控 → 判断节点 | `end_Cartesian_motion_is_running` | 运控节点持有的 ROS 2 `bool` 参数。建议初值为 `false`，运动期间保持 `true` |
| 判断节点 → 运控 | `/motion/contact/status` | `la77_wrench_interfaces/msg/ContactStatus`，默认 50 Hz，Reliable、Volatile、Keep Last 1 |

## 1. 一次运动的通信时序

```text
/alfa_curobo_motion        /la77_contact_detector                 /la77_net_wrench
  │ 设置运行参数为 true ──────────→   │                                     │
  │                                   │ ── acquire (both) ──────────────→   │
  │                                   │ ←─ 双腕净力与各侧有效标志 ───────── │
  │ ←─ /motion/contact/status ────    │ ── 定期 renew ─────────────────→    │
  │    每条消息包含左右臂各自结果     │                                     │
  │ 设置运行参数为 false ─────────→   │                                     │
  │ ←─ 双侧无效，随后停止发布 ──────  │ ── 退订并 release ──────────────→   │
```

1. **开始**　运控先订阅状态并清除上轮缓存，再将运行参数设为 `true`。判断节点启动时通过 `/alfa_curobo_motion/get_parameters` 读取参数，运行期间监听 `/parameter_events` 并每 100 ms 复核。请保留标准 ROS 2 参数服务。
2. **运行**　判断节点申请并续约双臂净力流。等待首帧或租约尚未就绪时，状态可为无效。50 Hz 是结果发布频率，首个有效结果可能晚于 20 ms。
3. **结束、取消或异常退出运动**　运控将参数恢复为 `false`，立即清除本轮结果。判断节点检测到停止或运控失联后，发布一次双侧无效状态，释放自己的租约并停止周期发布。

## 2. 运控如何读取左右臂结果

运控工作空间需引入包含以下消息的 `la77_wrench_interfaces` 包。消息文件为 `msg/ContactStatus.msg`。

```text
bool left_success
bool right_success
bool left_valid
bool right_valid
int64 left_stamp_ns
int64 right_stamp_ns
```

**每侧先读 `valid`，再读 `success`。** 以下规则对左右臂分别生效。

| 同侧 `valid` | 同侧 `success` | 运控应如何解释 |
|---|---|---|
| `true` | `true` | 合力和压向持续满足条件，判为贴合 |
| `true` | `false` | 数据有效，当前尚未达到贴合条件 |
| `false` | `false` | 当前结果未知，清除该侧先前的成功状态。另一侧独立判读 |

例如，以下消息表示**左臂已贴合，右臂尚未贴合，两侧数据都有效**。

```yaml
left_success: true
right_success: false
left_valid: true
right_valid: true
left_stamp_ns: 1797598530123000000
right_stamp_ns: 1797598530125000000
```

- `*_stamp_ns` 为对应手腕的净力采样时间，单位为 Unix 纳秒。两侧可不同，无效时为 0。相同采样时间重复出现时，不应累计为多个独立样本。
- 若任务要求双臂同时贴合，应在同一条新鲜消息中检查 `left_valid && left_success && right_valid && right_success`。结果随当前力变化，不锁存成功，不能拼接两臂不同时刻的历史成功值。
- 消息没有任务 ID。运控应仅在本轮参数为 `true` 时采信本轮新鲜结果。超时未收到消息时，两侧均按未知处理。进程退出或通信中断时，最后一条清除消息可能无法送达。

## 3. 判定依据与数据失效

判断节点通过 `/la77_net_wrench/acquire`、`/la77_net_wrench/renew`、`/la77_net_wrench/release` 管理双臂数据流。默认订阅 `/la77_net_wrench/{side}/` 下的 `force_base`（`geometry_msgs/msg/Vector3Stamped`）、`external_wrench`（`geometry_msgs/msg/WrenchStamped`）和 `source_valid`（`std_msgs/msg/Bool`）。`{side}` 为 `left` 或 `right`。

- 同侧基座和腕部净力按相同采样时间配对，各分量取最近 40 ms 均值。在 `base_footprint` 下，反作用力满足 `Fz > hypot(Fx,Fy)` 时选顶吸，其余选侧吸。
- **侧吸和顶吸均设为 10 N**。在 `{side}_ft_sensor_link` 下，`hypot(Fx,Fy,Fz) > 10 N` 且 `-Fz > hypot(Fx,Fy)` 连续满足 50 ms，该臂才报告成功。等于边界不通过。力矩不参与。
- 窗口未满时该侧无效，等待持续确认时有效但未成功。重复时间戳不能延长确认时间。从首个有效配对样本到首次成功至少约 90 ms，另计参数读取、租约及发布延迟。
- 判断节点默认拒绝超过 30 ms 的净力样本。同侧有效标志超时为 350 ms，运控参数超时为 350 ms。这些是判断节点的输入时限。运控侧的状态接收超时需单独约定。
- **同向碰撞也可能满足贴合条件。** 该判据不能确认吸盘完全贴平或真空吸附已建立。运控结合任务状态决定后续动作。判断节点不下发运动或吸附命令。

## 4. 联调前确认

| 责任方 | 待确认项 |
|---|---|
| 运控 | 核对 `/alfa_curobo_motion` 已声明布尔参数 `end_Cartesian_motion_is_running`，确认状态接收超时及失联处理 |
| 力控 | 核对 `contact.yaml` 中两项阈值均为 10.0 N，`direction_check: true`，受压时腕部净力以负 Z 为主 |
| 双方 | 复核顶压时基座反力朝上，默认 `invert_force_direction: true` 仅影响模式选择。确认使用同一 ROS 域及更新后的消息包。当前判断节点启动脚本使用 `ROS_DOMAIN_ID=77` |

在已加载 ROS 2 和接口包的同域终端中，可用以下命令只读核对。状态话题在空闲时静默。

```bash
ros2 param get /alfa_curobo_motion end_Cartesian_motion_is_running
ros2 interface show la77_wrench_interfaces/msg/ContactStatus
ros2 topic info /motion/contact/status --verbose
ros2 topic echo /motion/contact/status
```

## 5. 运控接收示例与排查

交接包的 `src/la77_wrench_interfaces` 是本次使用的消息包。在独立工作空间解压后，加载 ROS 2，再构建并加载接口。运控进程也需要在加载该接口的环境下启动。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select la77_wrench_interfaces
source install/setup.bash
ros2 interface show la77_wrench_interfaces/msg/ContactStatus
```

将 [motion_contact_receiver.py](examples/motion_contact_receiver.py) 放入运控 Python 包。下面三个片段分别放在 ROS 节点初始化、运控自身成功更新参数后和任务读取状态处。接收超时由运控配置，单位为秒。订阅回调需要由执行器持续调度。

```python
from .motion_contact_receiver import MotionContactReceiver

# 初始化时常驻订阅，contact_timeout_s 来自运控配置
self.contact_rx = MotionContactReceiver(self, timeout_s=contact_timeout_s)

# mark_force_capture(running) 成功更新本地参数后
self.contact_rx.set_running(running)

# 在任务侧读取同一条观测
obs = self.contact_rx.read()
left, right = obs.left, obs.right  # True 贴合，False 未贴合，None 未知
both_contact = obs.both
```

任务结束、取消、异常或参数更新失败时，立即调用 `self.contact_rx.set_running(False)` 清除本地状态，并由运控保证参数恢复为 `false`。示例只缓存观测，不调用运动或阀门服务。运控和力控需使用一致的 Unix 时钟。若执行逻辑在独立进程内，主节点上的 Python 对象不会自动跨进程共享，需在实际消费端接入或沿运控既有内部通信传递本轮状态。

在已加载同域配置的终端运行以下命令。检查工具只读参数和 ROS 图，不订阅贴合话题，因此不会把自身计入订阅者。

```bash
python3 tools/check_contact_graph.py --samples 2
```

- 空闲且判断节点尚未启动时，常驻订阅应显示 `publishers 0` 且 `subscribers` 至少为 1。核对 `sub` 后的真实消费者节点名、类型和 QoS，单独运行 `topic echo` 也会增加订阅者。
- 运控发布版 `d0bebcf1` 和 `b45964b6` 在 `deployment/node.py` 的 `mark_force_capture` 内部维护参数，外部写入会被拒绝。已查到的置真点在带预接触阶段的抓取流程中，普通末端点动需另核对。这两版 `deployment/executor_process.py` 订阅的 `/motion/force/{side}/wrench` 是六维力输入，无法通过话题重映射接收 `ContactStatus`。
- 工控机隔离域已用模拟运控和合成传感器验证四种组合、单腕断流恢复、停发释放与再次开启。现场接收、接触方向及阈值仍需验证。
