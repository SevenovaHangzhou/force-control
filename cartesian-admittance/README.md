# LA77 双臂独立笛卡尔导纳 · v0.1.0 影子版

2026-12-14 | 双 A10 | 上游 r6 | CPU27 | 仅计算预测量

[CPU27 计算优化与复测](verification/cpu27.md)：本地离线基准、两进程 CPU 统计与采集积压诊断。未在现场运行本次候选。

本包独立于 r6，需已有运行且会话有效的 r6。没有控制权、Rolling 客户端、驱动命令、自动运动、真空和清零功能。不得把预测话题直接重映射到执行器。当前只设计静态及低速手推的旁路观察。

## 开发和验收顺序

1. 已完成本地算法和接口准备。导纳使用 r6 净力，不再换算原始计数或重复去皮。双臂单独管理状态。
2. 上电后先检查实际 URDF、双腕身份和唯一发布者。复用 A10 质量质心。按现场约定在预热、空载、无接触、静止、管线自然且同步数据有效时分别核对并更新会话零偏。保留记录，以独立新数据复核。旧会话不跨主机重启复用。
3. 在 CPU27 启动本包，先只读。上次基准位出现 coverage_supported=false，需核对新姿态到标定锚点的距离及独立残差。覆盖不足时保持待命，保留未通过记录。该布尔量不保证精度。
4. 取得有效数据后先观察静置，再在现场允许的静止条件下逐臂轻推，检查三个平移、三个转动方向及卸力回零。记录两臂各自输入、预测输出和状态。此时机械臂不会因本节点而动。
5. 后续单独实现运控适配器。双方先约定参考位姿、时间戳、协同模式、唯一控制权、执行状态回读、超时停车、碰撞检查和停稳交还。先验证原地切换、失联停车及冻结交还，再低速单轴、六维联调。带箱和自动贴合另验。

## 输入与计算

上游 /la77_net_wrench/{left,right}/external_wrench，geometry_msgs/WrenchStamped，BEST_EFFORT，深度 8。源时间为系统时钟。每侧同步检查 source_valid 和 coverage_supported 两个 Bool 及全局 /la77_net_wrench/diagnostics。r6 应为 physical、A10，左右序列号 2640142 / 2640145，质量约 3.008850 / 2.988208 kg。

当前几何以本地 A10 URDF 为依据。现场启动时重新核对两侧 link7 到 tool_link、ft_sensor_link 和 tool0 的三段固定变换。传感器原点到 tool0 的向量在传感器系中为 p=(0,0,0.1172) m。将传感器系向量换到工具系的 R(x,y,z)=(-y,x,z)。F_t=R F_s，M_t=R(M_s−p×F_s)。作用在吸嘴实际端面的力，若作用线不经过 tool0，仍可产生真实弯矩。

采用源时间差、20 Hz 一阶低通、力与力矩各自的矢量连续死区。输入 u=(1−d/‖w‖)w，模长不超过 d 时为零。按 M x''+B x'+K x=u 半隐式积分。以下为离线候选值，未获真机放行。

| 参数 | 平移 | 小角度 RPY |
|---|---:|---:|
| 虚拟质量或惯量 | 6 kg | 0.18 kg·m² |
| 阻尼 | 140 N·s/m | 4 N·m·s/rad |
| 刚度 | 350 N/m | 18 N·m/rad |
| 矢量死区 | 7 N | 1.2 N·m |
| 速度上限 | 30 mm/s | 0.10 rad/s |
| 积分前加速度限值 | 0.12 m/s² | 0.5 rad/s² |
| 修正范数上限 | 30 mm | 3° |

到界会投影并去掉外向速度。预测限值不代表真实制动能力。运动时惯性和管线扰动仍存在，禁止据此放行碰撞检测。

## 上电后只读检查

在工控机同一目录解包后，终端一执行下列命令。脚本使用 /usr/local/libexec/la77-cpu27-entry.sh 加入分区，然后加载电控环境，域为 77。源文件直跑无需改生产工作空间，另提供 ament_python 包清单。脚本按当前整机入口 advantech_full-real 取模型。

```bash
bash start-shadow.sh
```

终端二在同目录执行下列命令，录制 30 秒。记录保存在新建的 record-* 目录中，含每侧输入 CSV、预测 CSV 及状态 JSON。记录器也占用 CPU27，需分别测量开关记录时的开销。

```bash
bash capture.sh
```

按源时间戳匹配输入与预测，检查源时间单调性、最大间隔、到达时延 P99、重复数及预期输出缺失。先核实上游约 500 Hz 是否保持，比较 CPU27 线程亲和性和联合负载。待命时预测条数为零属正常情况。

## 状态和输出

下列命令只改变影子计算状态。已加载 ROS 环境和相同域的终端可查看 /la77_cartesian_shadow/status（std_msgs/String，JSON，5 Hz）。ready 为真表示候选数据检查满足，手动确认后才可启用该侧计算。

```bash
export ROS_DOMAIN_ID=77
ros2 topic echo /la77_cartesian_shadow/status --once
ros2 service call /la77_cartesian_shadow/left/activate std_srvs/srv/Trigger '{}'
```

按需替换 left 为 right，或将 activate 换为 freeze、exit、reset。STANDBY 要求连续 1 秒合力 ≤5 N、合力矩 ≤1 N·m。这只检查幅值，不能证明无接触。ACTIVE 逐帧计算，FROZEN 保持预测量，EXIT 停止发布。FAULT 锁存，恢复数据不会自动激活。EXIT 或 FAULT 后 reset 返回待命并重新收集状态。冻结和退出均非机械臂停车命令。

每侧输出 /la77_cartesian_shadow/{left,right}/predicted_delta，geometry_msgs/TransformStamped，BEST_EFFORT。保留输入源时间戳，父帧为该侧 tool0，子名为该侧 shadow_target。XYZ 为米，内部 RPY 按 Rz Ry Rx 转四元数。状态中 delta_m_rad 给出 XYZ 和 RPY。只在 ACTIVE 或 FROZEN 且条件有效时发预测。它是相对参考姿态的总修正，不能逐帧累加，未广播 TF。影子测试假定固定工具参考方向，真实运动时仍需将输入转换至约定的固定参考系并对齐实际执行反馈。

候选失效条件包括身份不符、会话变化、零偏满 90 分钟、数据或覆盖失效、源时间倒退或重复、样本年龄超过 30 ms、样本间隔超过 20 ms、接收中断超过 30 ms、传感器合力 ≥30 N 或合力矩 ≥12 N·m。时限由非实时 Python 回调检查，尚未做实时性验证。

## 离线复核

在包根目录执行 python -B -m unittest 和 python -B replay.py。历史 CSV 可用 python -B replay.py <录制目录> 复算，CSV 回放仅评价信号，模拟健康标志及会话，不构成在线准入记录。

本地 43 项单元测试通过。CPU27 已完成生产域待命测时与隔离 ROS 2 测试。上游为 [双臂 A10 净力节点](../net-wrench-alignment/net-wrench/dual-a10/README.md)。[RPZ 箱面贴合](../net-wrench-alignment/alignment-RPZ/README.md) 不依赖此预测节点。尚未接管真机运动。详见 [版本及验证记录](CHANGELOG.md)。

500 Hz 合成信号，沿工具 X 轴 12 N 持续 1 s，预测峰值 13.036 mm，释放 3 s 后约 0.0043 mm。绕工具 Y 轴 2 N·m 持续 1 s，预测峰值 2.524°，释放 3 s 后小于 0.000001°。未使用真机逐帧数据。
