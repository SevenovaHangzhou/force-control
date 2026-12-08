# RPZ 朝向恒压接口

2026-12-05：A13–A17 已在现有核心中实现，组合模式不再返回后端未实现。
本文描述局部 Roll/Pitch + 固定机体朝向平移；净力计算由同事负责，末端执行由运控负责。

## 参数

以下参数位于 `forward` 下；启用时全部显式填写。完整通用参数见 `config/unconfigured.yaml`。

| 字段 | 含义和单位 |
|---|---|
| `enabled` | 是否同时控制朝向轴压力；RPZ launch 强制为 true |
| `axis_reference` | 机体参考系中的水平朝向单位向量；正位移沿此向量 |
| `up_reference` | 同一参考系中的水平面单位法线，与朝向轴正交 |
| `force_sign` | +1 或 -1；使 `sign * dot(axis, R_reference_cup * F_cup)` 的压缩方向为正 |
| `target_force_n` | 朝向轴目标压紧力，N |
| `force_deadband_n` | 目标减实测的力误差死区，N |
| `aligned_force_error_n` | 完成/恢复调节判据的力误差容差，N，至少等于死区 |
| `force_limit_n` | 未滤波朝向投影力的绝对值上限，N |
| `gain_m_per_n_s` | 有符号力误差到速度增益，m/(N·s)；实物正反馈方向需确认 |
| `max_speed_mps` | 朝向速度上限，m/s |
| `max_acceleration_mps2` | 建议速度变化上限，m/s² |
| `max_step_m` | 单步位移上限，m |
| `max_cumulative_m` | 累计建议路程上限，m，往返都计入、不会抵消 |
| `max_offset_m` | 实际位置及建议目标相对会话起点的朝向偏移上限，m |
| `aligned_speed_mps` | 稳定候选的建议速度阈值，m/s |

`target_force_n ± aligned_force_error_n` 必须位于 `[0, force_limit_n]`，
`max_step_m ≤ max_offset_m ≤ max_cumulative_m`。参数不完整或不一致时 configure 失败。
这些字段没有现场默认值。它们与局部法向接触阈值、弯矩/横向力保护共同生效；
当吸盘法向与机体朝向不同，两者测得的力不相同，不能混用符号或阈值。

## 已实现算法

| 项目 | 实现与验证 |
|---|---|
| A13 输入处理 | 净力刚体变换、同步姿态投影、独立样本峰值保护、可选低通、压力误差死区 |
| A14 导纳更新 | 一阶阻尼式力误差→速度；按实际处理间隔生成位移；低压/高压方向及有符号增益测试 |
| A15 约束 | 速度、加速度、单步、累计路程、实际/目标偏移；不同 dt 导致约束无法同时满足时拒绝 |
| A16 稳定与接触 | 朝向压力、局部法向力、局部弯矩、建议速度和持续时间联合判定；候选偏离后恢复调节；失接触抑制 |
| A17 生命周期 | start、stop、reset、activate/deactivate/cleanup/error；源时间回退、超时和非有限值拒绝；重新启用不复用旧输入 |

当 `policy.wrench_lowpass_hz` 大于 0 时，低通使用 `alpha=1-exp(-2π f_c dt)`，其中 `f_c` 是截止频率。
RPZ r2 双臂配置取 `0.0`，压力与力矩修正直接使用当前去皮样本。
低通之前检查未滤波净力；等待姿态的独立力样本最多 `queue_depth` 个，无法配对不继续输出。
输出预算是已经发布的建议量，不是实际执行量；实际偏移另由 Pose 反馈检查。

轴向稳定容差建议与死区分开选定，避免将渐近到达死区边缘等同于必须精确到达某个值。
在稳定候选时不持续发增量，但继续读净力；超出候选范围后恢复调节。
`operation_timeout_s` 始终包含维持阶段，累计路程也不会因进入稳定态而清零。

## 坐标与输出

`cup_frame` 跟随吸盘旋转，`axis_reference` 固定在静止机体参考系。
`pose_topic` 应描述 cup_frame 的实际位置和姿态；PoseStamped 没有 child_frame_id，发布方负责这一约定。

```text
F_C = R_C_S * F_S
M_C = R_C_S * (M_S - r_SC × F_S)
F_forward = force_sign * dot(axis_reference, R_reference_cup * F_C)
p_target = p_actual + axis_reference * Δs
R_target = R_actual * Ry(ΔPitch) * Rx(ΔRoll)
```

`delta_rpy` 为当前吸盘局部 rad 增量；`delta_translation_preview` 为参考系 m 向量；
`target_pose_preview` 为同期实际位姿叠加两种修正的单条 PoseStamped。
该输出尚无完整命令身份与执行回执，不能直接 remap 为生产命令。

## 与运控协作

运控先接近箱面；RPZ 检测接触后发 `APPROACH_STOP_REQUIRED`，
运控确认真实停稳后调用 `confirm_contact_stop`，RPZ 才输出组合修正。
接触期朝向轴压力由 RPZ 调节，不再叠加另一套同方向压力环。
RPZ 停止/故障只停止建议，执行方负责在途轨迹、取消、退让与实际停车。
稳定候选不证明真空密封。

消费者应消费组合目标一次，其余分量只观测；不能在执行目标之后再执行相同来源的增量。
IK 与碰撞检查在运动侧，位置及姿态修正可能影响多个关节。
Rolling 接续从已接受轨迹未来替换点保持 q/v 连续，不将末端增量直接加到关节接续首点。
现有笛卡尔接口具体映射见 [运控接线说明](motion-handoff.md)。
