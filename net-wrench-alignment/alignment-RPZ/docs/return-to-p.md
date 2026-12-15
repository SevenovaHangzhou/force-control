# RPZ 原路回 P 与交权

本版由 RPZ 保存 P、生成回程、保留 Rolling 执行权并核对回 P 结果。运控负责把所选手臂送到 P，提供开阀、吸附状态和带箱路径校验，收到本轮交权成功后从 P 开始抽离与运输。不得再执行原来从接触点返回 P 的那一段。

## 入口

使用本目录配套的 C++ 节点、执行桥、python-overlay 和启动脚本。沿用[双 A10 接入说明](../运控接入接口.md)准备净力会话、模型、现场配置和 CPU27 入口。更新 C++ 后必须重新构建，缺少 monitor_return 服务时拒绝回程任务。开机后仍由独立净力节点发布 r6；手推影子节点不参与。

常驻程序入口为 `runtime/la77-rpz-direct.GPHEwAB5/run-dual-rpz-r2.sh --return-to-p <left|right|both> <现场策略.json>`。选择单臂时仅启动对应贴合节点和桥，另一侧保持。所有回 P 任务统一使用下方无侧别前缀的任务话题。原单臂一次性入口和不带该参数的双臂入口不执行回程。

配置从 [return-to-p.template.json](../return-to-p.template.json) 填写：实测 TCP 位置容差（m）、姿态夹角容差（度）、等待吸附、带箱校验及监测切换、回程执行三项超时（s）、最大轨迹点数（整数，含前探、等待和停车）。容量按本次最大作业时长除以 Rolling 点间隔再加窗口余量核算。均须为正值，未填写时不放行。接续、关节偏差和动力学限值沿用已加载的执行配置。测试夹具参数不可作现场默认值。

## 时序

下列均为 `std_msgs/msg/String` 包装的 JSON，Reliable / Volatile，话题前缀为 `/motion/rpz/`。所有消息携带同一轮唯一的 `task_id` 和当前 ROS 时钟的 `stamp_ns`（整数纳秒）。旧轮次不可复用。普通请求有效期 1 s，吸附确认有效期 0.5 s。

1. 运控在 P 停稳，发 `precontact_reached`：`return_to_p:true`、`side:"left"|"right"|"both"`，以及每个参与侧的 `left_ready:true` 或 `right_ready:true`。必须与本次启动配置一致。贴合模式由对应 YAML 指定。
2. RPZ 核对 r6 和位姿，在首批运动前读取实际关节位置作为 P，校验其与静止指令锚点相符。开始前探并记录控制器确认的轨迹，保留 Roll/Pitch 修正。贴稳侧保持，`status.state=WAIT_SUCTION` 表示等待吸附。开阀回执不能代替吸附确认。
3. 运控逐侧发 `suction_confirmed`，附 `side:"left"|"right"`。须已检测首触；接受后退出该侧恒压，继续受力监测。双臂须都确认，任一侧无箱或超时则停车并报告失败。不用压力突变代替吸牢判据。
4. 接触点停稳后，RPZ 检查反向轨迹并发 `return_plan`。包含 `request_id`、`path_id`、`model_id`、`sessions`、`loaded_sides`、`joint_names`、`spacing_ns`、`position`、`velocity`。后两项为按时间递增的 N×轴数数组，每行按 joint_names 排列，单位沿用本轮 Rolling，行间按原三次 Hermite 插值。path_id 绑定随机请求号、会话、轴序、模型、持箱侧及轨迹。
5. 带箱校验方按本任务实际箱体、工具、障碍和动力学检查这条轨迹，经 `return_clearance` 原样回传 `task_id` 和 `path_id`，附 `stamp_ns`、`accepted` 布尔值。只接受本次发出计划后的新回执。拒绝、超时或缺少该能力时不执行回程。现有腕力及机械臂模型不能代替带箱碰撞校验。
6. RPZ 激活 `monitor_return`，检查原会话、反馈和停点，在原网关下恢复一段新 Rolling 流，状态为 `RETURNING_TO_P`。轨迹按时间反向，关节位置倒序、速度反号、加速度不反号。原路指已确认的命令曲线，非反放存在采样噪声的实测数据。每个回程窗口仍检查关节与碰撞。回程单独核算轴向行程，力/力矩、姿态、源时效和总任务时限仍生效。
7. 回到起始点后等待本轮最后窗口及停稳确认，读取实际关节位置，用 FK 比较各侧 P 的位置和旋转误差。关闭修正入口和贴合会话后才发 `result`。成功需同时匹配任务、侧别、`status=SUCCEEDED`、`reason=RETURNED_TO_P_AND_HOLDING`、`returned_to_p=true`、`handoff_ready=true`。结果附 `return_errors`、`return_points`、`path_id`、`p_holding_stamp_ns`。正常回到 IDLE，等待新的 task_id。

## 中断与现场边界

中断用 `end`。已吸附侧失吸时立即发送 `suction_lost`，附当前侧别；任何一侧触发即打断整轮。取消、超限、确认丢失、时钟/会话错误、回 P 偏差和停稳失败均不发送成功交权。未确认停稳时 BLOCKED，不自动重试、松阀或回位。录制包含回程计划、校验、失吸、业务状态、控制器目标和回执。

当前仅完成软件验证，带箱校验回执提供方及现场吸附确认须另行接入。无真空压力传感器时需明确有效的外部确认来源。未验证真实箱体扫掠范围、实际制动、双臂带箱与交权。首轮验收先做隔离回放，核对路径替换、取消、过期/错任务、失吸及未停稳拒绝，再做现场验证。

代码入口：[回程轨迹](../python-overlay/admittance_pipeline/return_path.py)、[握手与时效](../python-overlay/admittance_pipeline/return_session.py)、[执行器](../python-overlay/admittance_pipeline/dual_stream_runner.py)、[测试](../verification/r2/test_return_to_p.py)。

离线复验：加载 ROS 2 Humble、现有 admittance_trial_interfaces 和笛卡尔依赖，在本目录用 `PYTHONPATH="$PWD/python-overlay:$PYTHONPATH" python3 -B verification/r2/test_return_to_p.py -v`。该测试用真实 CurrentStream 和三次曲线校验，网关、反馈和带箱回执为合成数据。另用 colcon 构建 integ_surface_alignment 并运行 CTest；原双臂隔离脚本使用 localhost domain 229 的模拟执行器。
