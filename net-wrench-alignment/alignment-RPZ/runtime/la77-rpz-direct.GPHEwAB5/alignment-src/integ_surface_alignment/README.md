# RPZ 箱面贴合节点

`integ_surface_alignment` 是 ROS 2 Humble / C++17 生命周期节点。接收同事提供的净六维力，
在接触并确认接近动作停稳后，同时输出吸盘局部 Roll/Pitch 修正和机器人朝向轴的进退修正，
减小接触弯矩并维持目标压紧力。这里的 Z 是业务名称；实际位移沿配置的机体水平朝向轴，
不固定写入坐标向量的 z 分量。每个实例处理一个吸盘。

2026-12-05 已实现轴向阻尼导纳、压力恢复调节、组合目标、生命周期和本地测试。
净力补偿由上游负责；IK、碰撞检查、轨迹生成和 Rolling 由末端运动节点负责。
本包输出计算结果预览，尚未接入真实运动消费者，不能据此认定实机闭环已跑通。

## 链路与职责

```text
同事净力节点 ── WrenchStamped ──┐
实际关节反馈 → TF → actual_cup_pose ── PoseStamped ── RPZ
                                                      ↓
                            局部 ΔRoll/ΔPitch + 朝向 Δs + 组合目标 Pose
                                                      ↓ 待适配既有消费契约
                                          末端笛卡尔节点 → IK → Rolling
```

`rpz.launch.py` 启动一个 RPZ 节点，以及可选的 TF 实际位姿桥接节点。
若已有实际吸盘位姿话题，使用 `pose_from_tf:=false`，仅启动 RPZ。
TF 必须来自实际关节反馈；桥接保留 TF 源时间戳，缺失、过期、重复或未来 TF 不发布新位姿。
本入口不启动净力节点，也不改变控制器模式。

## 输入与输出

| 接口 | 消息类型 | 含义 |
|---|---|---|
| `wrench_topic` | `geometry_msgs/msg/WrenchStamped` | 净力/力矩，N、N·m；源时间戳；原点和轴向由 `input_frame` 定义 |
| `pose_topic` | `geometry_msgs/msg/PoseStamped` | `cup_frame` 刚体在 `reference_frame` 中的**实际**位姿，m、单位四元数 |
| `~/delta_rpy` | `geometry_msgs/msg/Vector3Stamped` | x=ΔRoll、y=ΔPitch、z=0；吸盘局部轴，rad |
| `~/delta_translation_preview` | `geometry_msgs/msg/Vector3Stamped` | 机体参考系中的位移向量，m；`axis_reference * Δs` |
| `~/target_pose_preview` | `geometry_msgs/msg/PoseStamped` | 同一步平移与姿态合成后的绝对目标预览 |
| `~/status` | `diagnostic_msgs/msg/DiagnosticArray` | 状态/原因、压力/误差、角速度/前进速度、累计路程、源时间、会话、序号、期限 |

输入使用 SensorDataQoS；目标与增量使用 best-effort / volatile / depth 1；状态使用 reliable / volatile / depth 1。
最多按 `update_period_ms` 的节拍计算，每个新力样本最多生成一份建议；不能把同一增量按下游控制周期重复积分。
状态中的 `forward_force_n` 是滤波后的朝向轴压缩力，`forward_error_n` 为目标减实际，
`forward_velocity_mps` 为建议速度；`angular_velocity_roll/pitch` 单位 rad/s。

2026-12-05 更新：净力输入使用 `/la77_home_20261205/{side}/channels/{side}/external_wrench`，
`side` 为 `left` 或 `right`；对应节点为 `/la77_home_20261205/{side}`，左臂 10 吸嘴、右臂 8 吸嘴。
两路均为 `geometry_msgs/msg/WrenchStamped`、BEST_EFFORT，运行在 ROS 域 77，
与本包 SensorDataQoS 订阅兼容。输入 frame 必须与实际消息头一致，不从 topic 名推导。
用户提供的 07:48 状态为两侧本会话零偏验证通过；该记录不代替运行时的新鲜度检查。
本包不重新去皮、扣重力或缩放原始计数。
上游必须保留采样时间，仅发布合格净力；输入失效时应停止发布，不能不断刷新旧数据的时间戳。
WrenchStamped 本身没有标定资格字段，资格失效的原子联锁需由最终接线补齐。

## 坐标与算法

输入先变换到吸盘中心：`F_C=R_C_S F_S`，`M_C=R_C_S(M_S-r_SC×F_S)`。
`r_sc_m` 是输入原点指向吸盘中心、在输入轴向表示的向量；`q_c_s_xyzw` 将输入轴分量旋转到吸盘轴。
若同事已输出吸盘中心坐标下的净力，则显式填写恒等变换；不能重复移矩。
`cup_frame` 必须对应真实计算中心，不能未经几何核对便把 tool0 当吸盘中心。

设固定机体朝向单位轴为 a，实际吸盘姿态为 R，则：

RPZ r2 的 `policy.wrench_lowpass_hz=0.0`，公式中的 `lowpass(x)` 直接返回当前样本 `x`。

```text
F_forward = forward.force_sign * dot(a, R * F_C)
e = target_force_n - lowpass(F_forward)
v_desired = gain_m_per_n_s * deadzone(e, force_deadband_n)
omega_roll  = gain_roll  * deadzone(lowpass(M_C.x), moment_deadband_roll)
omega_pitch = gain_pitch * deadzone(lowpass(M_C.y), moment_deadband_pitch)
```

`deadzone(x,d)=sign(x)*max(abs(x)-d,0)`。经速度、加速度和单步约束，再乘实际处理间隔，
得到 Δs、ΔRoll、ΔPitch。另检查累计输出路程、实际位置偏移、建议目标偏移和姿态范围。
这是阻尼导纳，不含虚拟质量积分或额外重力补偿。增益正负必须与实物反馈方向相符。

```text
p_target = p_actual + a * Δs
R_target = R_actual * Ry(ΔPitch) * Rx(ΔRoll)
```

吸盘转动不会改变 a。局部 ΔYaw=0 不意味着绝对目标欧拉角的 yaw 数值永远不变；
不能将局部角直接加到全局 RPY。底盘静止是当前前提。

之前手推实验的“合力小于 5 N 不响应”不直接搬到恒压控制中。
这里使用**目标压力误差死区**；把全部小力置零可能导致持续增压。
目标压力、误差死区、滤波截止频率、轴向及转动增益均由本轮参数指定。

## 状态和开关

```text
IDLE --start--> WAIT_CONTACT --首触--> WAIT_SETTLED
WAIT_SETTLED --confirm_contact_stop--> ALIGNING
ALIGNING --压力/弯矩/建议速度持续达标--> ALIGNED_CANDIDATE
ALIGNED_CANDIDATE --压力或弯矩偏离--> ALIGNING（RPZ 模式恢复调节）
活动态 --超限/输入失效/超时--> FAULT
```

- 无接触时不主动找箱面；首触后等待执行方确认实际停稳。
- 接触丢失时抑制全部修正，持续丢失后锁存故障；超限直接锁存。
- `ALIGNED_CANDIDATE` 是受力稳定候选，不是吸嘴密封确认，不触发真空。
- `~/start` 开启本节点计算会话；`~/stop` 关闭输出，`~/reset` 清除故障后等待新输入。
  停发建议不表示机械臂已经停车，已排入运动队列的目标仍由执行方处理。
- `forward.enabled=false` 保持原两轴模式：朝向压力由外部管理，候选失标仍锁存 `ALIGNMENT_LOST`。

原始净力/矩先保护再低通。朝向力峰值按每个收到的独立样本检查，使用时间差在
`pose_sync_tolerance_ms` 内的实际姿态；未配对样本进入有界队列，无法配对或队列溢出则故障。
这不是硬实时安全通道，DDS 未收到的样本无法检测；现场保护仍由控制栈和硬件承担。

## 参数与运行

`config/unconfigured.yaml` 是完整参数模板，物理参数故意留为无效占位值。
RPZ 启动入口强制启用 `forward`；必须先填齐几何、时间约束、`policy.*` 和 `forward.*`。
参数 configure 后冻结，修改需 deactivate → cleanup → configure → activate。
`forward.aligned_force_error_n` 为稳定判定容差，必须覆盖误差死区，并使目标±容差处于保护范围内。
`policy.axial_force_min/max` 仍是吸盘局部法向完成范围，须与朝向压力目标及姿态范围相容。
字段说明见 [朝向恒压接口](docs/forward-axis-contract.md)。

```bash
source /opt/ros/humble/setup.bash
source <工作空间>/install/setup.bash
ros2 launch integ_surface_alignment rpz.launch.py \
  params_file:=<已填齐的绝对参数路径> namespace:=rpz/right
```

另一个终端加载相同环境；配置、观察和开关：

```bash
ros2 lifecycle set /rpz/right/alignment configure
ros2 lifecycle set /rpz/right/alignment activate
ros2 topic echo /rpz/right/alignment/status
# 收到新净力和实际位姿后开始计算会话
ros2 service call /rpz/right/alignment/start std_srvs/srv/Trigger '{}'
# WAIT_SETTLED 且执行方确认接近运动实际停稳后，才执行此确认
ros2 service call /rpz/right/alignment/confirm_contact_stop std_srvs/srv/Trigger '{}'
ros2 topic echo /rpz/right/alignment/target_pose_preview --qos-reliability best_effort
# 关闭本节点输出
ros2 service call /rpz/right/alignment/stop std_srvs/srv/Trigger '{}'
```

与现有末端笛卡尔接口的映射和剩余接线见 [运控接线说明](docs/motion-handoff.md)。
输出仍为私有计算预览；PoseStamped 没有原子绑定的会话、序号、有效期及回执，
独立 status 不能消除跨话题竞态。正式运动接入需采用既有完整流式契约或在 robot_interfaces 冻结契约。

## 构建与验证

仓库根目录执行；独立源码包将 `--base-paths` 改为 `src/integ_surface_alignment`：

```bash
source /opt/ros/humble/setup.bash
colcon --log-base /tmp/surface-alignment/log build \
  --base-paths src/rt_control/integ_surface_alignment \
  --build-base /tmp/surface-alignment/build --install-base /tmp/surface-alignment/install \
  --packages-select integ_surface_alignment
ROS_LOCALHOST_ONLY=1 colcon --log-base /tmp/surface-alignment/test-log test \
  --base-paths src/rt_control/integ_surface_alignment \
  --build-base /tmp/surface-alignment/build --install-base /tmp/surface-alignment/install \
  --packages-select integ_surface_alignment --event-handlers console_direct+
colcon test-result --test-result-base /tmp/surface-alignment/build --verbose
```

测试使用本机隔离 DDS 域及合成数据，覆盖数值约束、简化弹性箱面压力恢复、ROS 生命周期、
力峰值、超时、TF 源时间和信号退出。它们是 T0 包级验证，不是整机仿真或实机效果验收。
`test/fixtures/synthetic.yaml` 只用于软件测试，不可作为现场参数。

源码入口：`src/core.cpp` 为算法与状态机，`src/forward.cpp` 为朝向投影/组合几何，
`src/node.cpp` 为消息与生命周期，`src/config.cpp` 为配置校验，`scripts/actual_cup_pose` 为 TF 适配。
[2026-12-04 框架记录](docs/forward-framework-validation-20261204.md) 是算法补齐前的历史状态。
