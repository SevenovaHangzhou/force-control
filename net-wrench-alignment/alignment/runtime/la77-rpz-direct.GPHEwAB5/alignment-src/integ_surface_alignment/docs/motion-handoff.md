# 给净力与运控同事的 RPZ 接线说明

本轮交付可独立运行的 RPZ 计算节点：接触后维持目标压紧力，并减小吸盘局部 Roll/Pitch 弯矩。
暂沿用 WrenchStamped 净力输入，所有 topic 和 frame 通过参数接线。

## 净力节点需要提供

| 内容 | 约定 |
|---|---|
| 消息 | `geometry_msgs/msg/WrenchStamped`，SI 单位 N、N·m |
| 左臂 topic（10 吸嘴） | `/la77_home_20261205/left/channels/left/external_wrench` |
| 右臂 topic（8 吸嘴） | `/la77_home_20261205/right/channels/right/external_wrench` |
| 发布节点 | `/la77_home_20261205/left`、`/la77_home_20261205/right` |
| QoS / ROS 域 | BEST_EFFORT / VOLATILE；域 77，与 RPZ 的 SensorDataQoS 兼容 |
| 输入 frame | 运行标定资源配置为 `left_ft_sensor_link` / `right_ft_sensor_link`；收到消息后还应核对 header；若改为 TCP 输出，同步修改 frame 和移点参数 |
| 时间 | 真实源采样时间；无有效新数据时停止发布，禁止旧值刷新时间戳 |
| 补偿 | 零偏/重力/惯性等由净力节点完成；RPZ 仅做坐标变换和导纳，不重新采偏 |
| 质量 | 数据失效不可输出假零值继续声称有效；最终接线需把资格状态与运动消费者联锁 |

用户于 2026-12-05 提供：07:48 两侧本会话零偏验证通过并输出有效数据。
08:07:59 的只读复核中，发布端类型/QoS/节点名均匹配，但两侧诊断变为 `MODEL_MISMATCH`、
`integration_wrench_valid=false`，6 秒窗口内均收到 0 条净力样本。
因此 topic 接线已确认，当前持续有效输出尚未确认；输入恢复前 RPZ 等待新数据。
这次复核没有修改净力参数、模型、零偏或独立验证。
RPZ 接入使用上述新路径，避免订阅仍可能存在的旧 `/la77_dual/retest` 实例。
当前 WrenchStamped 不携带标定 ID/资格位；这些信息不能从 frame_id 推断。
同事更换实现后，先以录包核对六分量方向、单位、源时间和故障停发行为。

## 运控需要提供和接收

提供实际 cup_frame 在 reference_frame 的位姿。可直接发布 PoseStamped，
也可提供由实际关节位置生成的 TF，由本包 actual_cup_pose 转发。
当前运动节点的规划参考系与 RPZ reference_frame 必须一致，TCP 原点/轴向必须与 cup_frame 一致；
若不一致，适配器必须做完整刚体变换，不能只改 frame 名称。

优先消费 `~/target_pose_preview` 的组合结果。它已经合成当前实际位姿、局部旋转和朝向平移。
`~/delta_rpy` 与 `~/delta_translation_preview` 用于观测，不要再次叠加执行。

已有 `MoveCartesian.action` 的字段映射如下（基于本地交付的末端节点接口）：

| RPZ | MoveCartesian |
|---|---|
| 参考系目标位置 x/y/z，m | `xyz`，m |
| 目标四元数 | 先转为绝对固定轴 XYZ 欧拉角，再转为**度**填入 `rpy`；旋转矩阵为 Rz(yaw)Ry(pitch)Rx(roll) |
| `reference_frame` | `frame_id`，必须经核对一致 |
| 实例配置的手臂 | `arm` |
| 已核准执行速度限值 | `v`（m/s）、`angular_velocity`（度/s）；明确传值，不借 0 使用接口默认值 |

这是单次 Action 的字段映射，**不能在 50 Hz 回调中为每个增量反复发一个 Action goal**。
持续贴合应使用现有笛卡尔流式入口，或扩展其适配层，使 Rolling 未来轨迹窗口连续接续。
既有试验流契约 `CartesianSuggestion` 已含 session_id、sequence、valid_until_ns、model_id、
config_id、calibration_id、payload_id 等；本包不伪造这些身份或把独立 status 拼成已原子绑定的命令。
接该流时，应在 RPZ 结果生成处一并封装身份与期限，复用既有控制权、准入、去重和取消机制。
公共生产契约继续由独立 robot_interfaces 管理。

## 联调顺序

1. 填写参数：确认输入原点/轴向、cup_frame、参考系水平朝向、压力目标、符号与限值。
2. 只启动 RPZ 和实际位姿桥接，检查净力/位姿频率、源时间差与 frame；此时不接运动消费。
3. configure、activate、start；应先看到 WAIT_CONTACT。净力含真实接触时转 WAIT_SETTLED。
4. 执行方确认接近动作已停稳后调用 confirm_contact_stop；检查压力偏低和偏高产生相反进退建议，
   局部弯矩对应正确 Roll/Pitch 方向。稳定后出现 ALIGNED_CANDIDATE，载荷改变后恢复 ALIGNING。
5. 末端消费者完成上述流式适配及取消反馈后，接入运动链路；用同一记录关联净力、实际姿态、
   组合目标、RPZ status、笛卡尔状态和 Rolling 回执。
6. 输入停发/过期、接触丢失或 stop 时，核对 RPZ 停发和执行方实际停车分别成立。

本轮完成 RPZ 算法与 ROS 接口；现场压力参数和末端流式适配仍需补齐，未声称真实运动闭环通过。
