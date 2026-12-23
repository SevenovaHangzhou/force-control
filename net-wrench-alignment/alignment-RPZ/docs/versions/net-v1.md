# 双腕净力与 RPZ 接口 v1

## 使用边界

源码改动包含 [反馈桥管理](../../runtime/la77-rpz-direct.GPHEwAB5/rpz_feedback.py)、[双臂执行入口](../../runtime/la77-rpz-direct.GPHEwAB5/run-dual-rpz-r2.sh) 和 [只读探针](../../verification/net_input_probe.py)。相对于 e0e47ec，保留其净力资格判定，补充缺少关节反馈时的启动和检查。

双 A10 原生服务启用 `startup_zero`，在同一 Runtime-LOG 数据源完成启动采零和独立复核后常驻发布。每腕使用自己的原始采样时间、六轴单位 N 和 N·m、传感器坐标系与力矩参考点。业务订阅不需要采集租约。服务不发运动目标，不控制泵阀，不识别箱体任务。零偏从估计窗末起有效 90 分钟，到期停止有效输出，不自动把接触载荷扣成零。换源后必须满足静止、预热、悬空无载、气管自然、泵阀关闭的采零条件。

| 发布端 | 类型 | 消费规则 |
|---|---|---|
| `/la77_net_wrench/{left,right}/external_wrench` | geometry_msgs/msg/WrenchStamped | Best effort，源时间戳。单帧年龄 0–30 ms。拒绝非有限数或错误坐标系 |
| 同前缀的 `source_valid` 与 `coverage_supported` | std_msgs/msg/Bool | 兼容旧客户端。两项均为真且新鲜，仍需检查诊断 |
| `/la77_net_wrench/diagnostics` | diagnostic_msgs/msg/DiagnosticArray | 一侧一行，唯一发布者。核对硬件序列号、工具、模型哈希、标定 ID、会话和写入者 |
| `/la77_dual/retest/rt_feedback_1khz` | control_msgs/msg/DynamicJointState | RPZ 配套只读反馈桥从 Runtime-LOG 取数，保留原始时钟，包含位置、速度、状态与计数。禁止拿到达时间重打戳 |

## 两层检查

`contract_version=la77.net.v1` 的输入检查核对 `net_valid`、`zero_valid`、`data_fresh`、`tool_model_matched`。诊断快照年龄不得超过 1.5 s，逐帧仍需独立验时。关节及六维力以完全相同的源时间戳配对。零偏或写入者变化时旧会话失效。仅缺少版本字段的完整旧版档案可走原严格兼容分支。缺字段、未知版本、重复诊断或多个发布者均不可放行。

执行还需 `pose_verified`、`algorithm_qualified`、`closed_loop_eligible` 同时为真且诊断级别为 OK。本轮在线观测版 D 只供观测。仓库后续 [D 准入实现](d-a10-contract.md) 将装配 ID 用于 calibration_id，版本使用 algorithm_id。迁移时按装配重新渲染配置，不复用旧版算法标签作标定 ID。当前物理档案的训练距离是几何参考，不能代替 D 的独立留出精度。禁止复制旧覆盖或设置假通过。预接触前不发目标，只有合格的同一任务到位事件才触发后续流程。

## 执行顺序

1. 独立净力服务完成采零并持续发布。Q8 预滤波启用时只消费主话题，避免在下游重复陷波。
2. 通过 `verification/check-input-only.sh <已渲染的槽位绝对路径>` 检查输入。若反馈桥不存在且无其他用户，将临时启动，退出时清理。已有合格桥则复用。检查只输出接入结果，不产生可供执行的许可。工控机需有配套的 CPU27 入口、ROS 环境、Runtime-LOG 和双腕反馈桥程序。槽位部署时将同库 `net-wrench/integ_wrench_compensation/tools/bridge_la77_feedback.py` 放在 `rpz_feedback.py` 旁。
3. RPZ 的净力入口使用 `tare.validate_only=true`，预接触窗口仅检查稳定性，禁用降级。旧的 r6 路由名指外部净力归属。独立 raw_v2 路由单独采零，禁止串联。
4. 通过全部闭环检查后，由运控发送 `/motion/rpz/precontact_reached`。RPZ 执行前探、贴合和双侧目标配对，校验会话、有效期、停稳回执和唯一写入者。关节与净力配对成功不等于双臂目标已配成。运动交权和真空权限保持原配置。

## 验证边界

覆盖零租约、时钟、异常输入、算法未准入、模型不匹配、关节反馈同戳和桥退出。未在生产环境放行 D 闭环。现场标定、录包和识别信息不随文档分发。

## 本次静态联调记录

H05、H10、H15 三档使用同一双 A10 外部净力配置方式。三档分别独立构建，各通过 6 项 ROS 2 测试。以下数据来自在线观测版 D 与 H05 接入探针，不能当作新版 D 资格测量。等待 DDS 发现后，两个 8 秒只读窗口按原始纳秒时间戳统计。

| 窗口 | 关节帧 | 左腕同戳数 / 净力帧 | 右腕同戳数 / 净力帧 | 数据齐备年龄 P99 左 / 右 |
|---|---:|---:|---:|---:|
| 1 | 8001 | 3999 / 3999 | 4000 / 4000 | 3.85 / 3.65 ms |
| 2 | 7951 | 3975 / 4004 | 3973 / 4003 | 5.71 / 5.74 ms |

第二轮存在未配对样本，不补帧，不改写时间戳。输入检查允许少量缺帧，要求时间连续性、单帧年龄和模型等约束保持。该检查不测运动控制端延迟，不代表 RPZ 已生成有效目标对或取得 Rolling 权限。
