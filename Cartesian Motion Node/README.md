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

双臂同步 Action /cartesian_motion/move_dual 类型 robot_cartesian_interfaces/action/MoveDualCartesian。
它同时接收 left_xyz、left_rpy、left_v、left_angular_velocity 和对应的右臂字段。两个 Mink
规划任务在独立线程中从同一关节反馈快照开始，规划完成后合并为一个完整 15 轴时间基。合并窗口
会执行双臂互碰和各自自碰撞复核，任一侧失败则整组目标不发布。

停车接口是 /cartesian_motion/stop，类型 std_srvs/srv/Trigger。最近一次结果发布在
/cartesian_motion/status。Action 一次只接受一个目标，不排队，不抢占。

只读限幅接口是 /cartesian_motion/reach，类型 robot_cartesian_interfaces/srv/ComputeCartesianReach。
它读取当前关节反馈，计算选定 TCP 在固定姿态下沿 XYZ 正负方向的局部连续可行范围，不获取运动控制权，
不发布 Rolling 轨迹。网页在运动期间保持上一次结果，运动停止后才重新调用该接口。

## 配置和构建

先复制两个 example 配置，并将 TCP link、规划基座和碰撞参数替换为当前部署的真实配置。
Rolling 参数来自运行中的 controller_manager，节点不接受旧的单个 position_margin 作为
15 轴余量来源。

    source /opt/ros/humble/setup.bash
    colcon build --merge-install --base-paths robot_interfaces robot_cartesian_interfaces robot_cartesian_motion
    source install/setup.bash
    bash scripts/start_cartesian_node.sh /绝对路径/cartesian-motion.yaml

启动脚本只启动本节点，默认通过 `run_on_cpu.sh` 将节点进程绑定到 CPU 27。它不会修改生产基线。
如果部署机的 CPU 编号不同，可设置 `FORCE_CONTROL_CPU` 覆盖。实机联调前需要由现场确认 Rolling
已经激活、机械臂已经使能、急停可用并且空间清空。

若 Motion 常驻占用 Rolling 发布入口，参见 [Rolling 发布权切换工具](../cartesian-admittance/rolling_control_switch/)。
该工具独立于节点启动流程。配置时核对本版发布者 `cartesian_rolling_sender` 和双臂 Action 状态话题。
