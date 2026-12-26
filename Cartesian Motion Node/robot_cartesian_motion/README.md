# 独立末端笛卡尔 ROS 2 节点

本包提供独立的 robot_cartesian_motion 节点和 MoveCartesian Action。它不依赖 18110，
不启动网页，也不自动切换 JTC/Rolling、使能、复位或发送目标。

## 链路

    Web Gateway / ROS Action
      -> MoveCartesian
      -> 当前 Robot Model、实测关节、15 轴 Rolling 包络
      -> Mink 全路径求解、双臂碰撞与自碰撞约束
      -> 20 ms 连续 C2 窗口，受 Rolling buffer_capacity 限制
      -> 官方 RollingSender
      -> /rt/arms/rolling/target_batch

当前 Rolling 固定为 15 轴，轴序是右臂 7 轴、左臂 7 轴、updown。升降轴每个窗口都会带
保持位置和零速度。节点发现到 JTC 激活、Rolling 未激活、反馈过期、使能状态未知、模型或
Rolling 参数改变、发布者数量不为 1 时会拒绝新目标。

## ROS 接口

Action /cartesian_motion/move 类型 robot_cartesian_interfaces/action/MoveCartesian。

- arm 使用 left 或 right
- frame_id 必须是配置中的规划基座
- xyz 是目标 TCP 的绝对坐标，单位米
- rpy 是目标 roll、pitch、yaw，单位度
- v 默认 0.01 m/s
- angular_velocity 默认 3 deg/s

停车接口是 /cartesian_motion/stop，类型 std_srvs/srv/Trigger。最近一次结果发布在
/cartesian_motion/status。Action 一次只接受一个目标，不排队，不抢占。

## TCP 加速度和重定时

单臂 `/cartesian_motion/move` 和双臂 `/cartesian_motion/move_dual` 共用以下节点参数。
它们来自 RPZ 加速度讨论中的工艺值，仅作为本工具的离线起点。现场使用前需要按载荷、工具和工况验证。

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `max_linear_acceleration_mps2` | 0.1 | 规划基座中 TCP 线加速度向量的模，单位 m/s² |
| `max_angular_acceleration_deg_s2` | 50.0 | 空间角加速度向量的模，单位 °/s² |

五次进度曲线同时考虑位移、最短旋转、速度和加速度。Mink 求解后，在 20 ms 三次样条的
端点与中点计算实际拟合路径的 TCP 加速度，包括向心项和科里奥利项。利用每段关节速度、
加速度和 jerk 的上界估计加速度二阶导数的模 M，对相邻样点补入 M·Δt²/8 的插值余量。
若仍超限，按关节速度比或加速度比的平方根中较大者扩时，附加 0.5% 余量，向上取整到
20 ms 后重新求解。最多六轮，总时长上限 600 s。每条已接受的路径仍经过位姿、关节、
碰撞和 Rolling 接缝校验。双臂独立规划后按共同时间轴合并，先到达目标的一侧保持位置。
以上参数约束正常目标轨迹，取消与故障停车沿用原有制动策略。

## 加速度旁路诊断

`/cartesian_motion/acceleration` 每秒最多发布 5 次 `std_msgs/msg/String` JSON，
使用 best effort、队列深度 1。观察线程只读取同一帧关节位置、速度、ROS 时间戳和已发送的
轨迹，按反馈时间取参考加速度。消息中的 `shadow` 为 true，诊断不参与许可、限速或停车决策。
运行模型使用配置的 TCP 与规划基座，升降保持。两臂使用各自七轴的 Rolling 关节加速度限值，
沿用规划余量系数 0.98 一次，不叠加 RPZ 的工艺系数，也不使用离线分档表。

- `plans` 给出每臂最近已发规划的时长、主导限制、重定时次数和 TCP 加速度估计上界。
- 每臂最近一次发送的统计在 `plans.<arm>.rolling`，双臂同步目标共用同一组发送时间。
  `count` 是成功送入发送端的窗口数，`first_send_ms` 从节点开始执行目标计至首窗发出，
  包括取得保持值和规划。`max_compute_ms` 是单窗准备最长耗时，含排队和线程调度。
  `min_lead_ms` 是各窗口发送前的最小接缝提前量，`required_ms` 来自 Rolling 运行参数。
  以上时间均以毫秒为单位，不含网页请求、控制器收包和电机响应延迟。
  若窗口准备过晚，目标返回本次不足的时间，未发出的窗口不计入统计。
- `arms.left` 与 `arms.right` 中的参考值来自规划，空闲为零。六个 `axes` 分别沿规划基座
  的 X、Y、Z 和三个旋转轴单独追加加速度，其余五个分量保持参考值。求解
  `J q̈ + J̇ q̇ = 参考加速度 + 方向 × 追加量`，以七轴零空间消元，复核双向端点。
  `lower/upper` 是有符号的追加量，`symmetric` 是双向较小的余量，使用 m/s² 和 rad/s²。
  `sign` 和 `joints` 给出较紧的一侧与对应约束。该估算没有包含碰撞、制动、力矩和工艺上限。
- 反馈超时、缺速度、时间戳重复或倒退、奇异、参考值不可行等情况下返回 `reason`。
  每次运动结束后，ROS 日志记录旁路有效采样数、不可用次数和采样期间的最小关节包络余量。
  低频采样不代表连续时间极值。连续目标之间即使没有空闲采样，也会分开统计。
- `snapshot_ms` 为当前旁路快照计算时间，`feedback_age_ms` 为关节反馈年龄。
  `sigma_min` 是使用 SI 单位的 TCP 雅可比矩阵最小奇异值。最小奇异值低于 1e-6
  或条件数高于 1e6 时，该臂的估算标为不可用，其他臂仍可单独观测。
  未收敛路径的错误信息包含臂别、位姿偏差和按允许误差归一化后偏差最大的时刻。
  额外检查该处和起点的奇异性，仅用于解释已有拒绝，不据此放宽或收紧运动许可。

## 配置和构建

先复制两个 example 配置，并将 TCP link、规划基座和碰撞参数替换为当前部署的真实配置。
Rolling 参数来自运行中的 controller_manager，节点不接受旧的单个 position_margin 作为
15 轴余量来源。

    source /opt/ros/humble/setup.bash
    colcon build --merge-install --base-paths robot_interfaces robot_cartesian_interfaces robot_cartesian_motion
    source install/setup.bash
    bash scripts/start_cartesian_node.sh /绝对路径/cartesian-motion.yaml

启动脚本只启动本节点。它不会修改生产基线。实机联调前需要由现场确认 Rolling 已经激活、
机械臂已经使能、急停可用并且空间清空。
