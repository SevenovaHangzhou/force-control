# 六维外力补偿节点壳子

> **2026-12-02：** 补偿后端已实现（静态工具重力 + 本会话固定零偏），未经 colcon 构建验证。
> 新增 `config/left_wrist_compensation.yaml`、`launch/left_compensation.launch.py`，
> 以及每路两个服务 `~/channels/<id>/confirm_startup_bias`、`~/channels/<id>/validate_net_wrench`。
> 详见交付根目录 `docs/06_功能实现交回_20261202.md`。下文是壳子阶段的原文，“尚未实现”“`BACKEND_NOT_IMPLEMENTED`”等描述以该文档为准。

此包已支持左右腕实时观测，并保留 ROS 2 Humble / C++17 lifecycle、时间与样本检查及补偿功能插槽。**补偿算法尚未实现，不发布有效净外力；原始状态和未补偿测量观测可独立输出。**

实时使用见交付根目录 `docs/04_左右腕实时读数.md`。新增 `observation_only=true` 无需关节输入或后端，
只读取已运行的 broadcaster。`observe.launch.py` 强制此模式并自动激活本观察节点，不启动硬件。

`src/backend.cpp` 提供中文 TODO，`src/processing.cpp` 已把插槽接到节点真实调用链。工厂默认返回 `nullptr`，源样本绑定和实际关节对齐默认返回 `nullopt`，补偿 `evaluate()` 也保留失败返回。没有原始力透传、零值替身或可绕过资格的参数。

调用顺序为输入门禁 → 源样本绑定 → 实际关节对齐及来源检查 → W08 初始化观察 → 会话资格/身份检查 → 补偿与输出检查。W08 默认无动作，同源只观察一次且换会话清空记录；后端仍须保证异常重试幂等。数据到达或稳定不等于无接触许可，真实无接触确认及零偏采集控制契约尚待实现，未具资格始终不发布。

详细职责与各插槽验收见 [IMPLEMENTATION.md](IMPLEMENTATION.md)。

## 节点与话题

默认节点名 `wrench_compensation`。启动后 unconfigured，由标准 lifecycle 服务 configure / activate；deactivate 清空输入和会话状态，cleanup / shutdown / error 释放订阅、发布器和 timer。参数在 configure 成功后冻结，cleanup 后才可更改。

| 接口 | 类型及约定 |
| --- | --- |
| `channels.<id>.wrench_topic` | WrenchStamped；传感器原点、传感器坐标系、F 后 M，N / N·m，未软件去皮；硬件倍率/方向资格由算法接入时核准 |
| `channels.<id>.state_topic` | DynamicJointState；按明确组件与接口名提取 sample counter；不同消息的到达次序不证明属于同一物理样本 |
| `joint_state_topic` | JointState；实际反馈，按名字绑定；不得用目标关节状态代替 |
| `~/channels/<id>/measured_state` | DynamicJointState；配置六个 `raw_value_interfaces` 后按独立 counter 更新，保持设备原始值、来源时间及坐标标签 |
| `~/channels/<id>/measured_wrench` | WrenchStamped；仅转发通过检查的 SI 输入，未做补偿，不等待关节/state/后端 |
| `~/channels/<id>/external_wrench` | WrenchStamped 私有探针；只有完整实现通过全部门禁才能发布 |
| `~/channels/<id>/external_wrench_tcp` | 可选 TCP 原点及轴向的外力；配置 `tcp_frame` 才创建端点 |
| `~/diagnostics` | DiagnosticArray，配置后非 active 时也发布 |

输入及外力探针使用 best effort / volatile / 有界队列；诊断 reliable / volatile / depth 1。节点不发送运动命令，不修改总线、生产控制器或公共接口。两个外力话题不是原子成对消息；正式跨域使用仍需冻结身份、资格、失效与时效契约。

## 配置

`config/framework.template.yaml` 是故意不完整的参数模板；原样 configure 必须失败。现场轴名、话题、frame、年龄限制和模型/标定资源由交接方填写，不给质量、质心、重力方向、标定值或运动阈值猜测默认值。

- `channels`：1–2 个不同通道；补偿模式中 `joint_names` / `joint_state_topic` 必填，`observation_only=true` 时不需要也不订阅关节状态。
- `observation_only`：默认 false；true 禁用后端及 external_wrench 发布端点，仅提供测量观测。
- `channels.<id>.raw_value_interfaces`：可选的六个不同完整接口名称；配置后从 state 按名称读六路 raw，不赋予物理单位。
- `input_timeout_ms`：显式源 ROS 时间及接收 steady 时间限制；0 表示未配置。
- `queue_depth`：每路 DDS 深度以及 counter / 实际关节历史上限，默认 8；取值 1–1024，仅为软件容量。
- `diagnostic_period_ms`：默认 250 ms，仅为诊断节拍，不是补偿控制频率。
- `channels.<id>.sensor_name / counter_interface / sensor_frame / wrench_topic / state_topic` 必填；`tcp_frame` 可选。
- `channels.<id>.model_resource / calibration_resource / payload_resource` 只传入工厂；当前不加载也不宣称有效。完成 W01 时须验证资源内容身份、装配与会话资格，不能仅凭文件存在放行。

每路保留一个最新 wrench 观测和有界 counter 历史，另保留有界实际关节历史。历史只供后续绑定/对齐算法使用，不代表已完成时间同步。输入被格式、源时间、接收时间、frame、独立 counter 变化等门禁约束；counter 下降要求重新激活，ROS 回跳清空历史并换会话世代。

## 未实现时的表现

补偿模式正常输入到齐后，`status.message=COMPENSATION_BACKEND_UNAVAILABLE`，`backend_reason=BACKEND_NOT_IMPLEMENTED`，`output_valid=false`。在输入错误、过期或 counter 重置时报告相应输入故障。external_wrench 端点存在但不发布数据。

只读模式 active 时 `status.message=OBSERVATION_ONLY`、`output_valid=false`；观测有效性单独看
`raw_input_valid` / `measured_input_valid`。诊断给出六路 raw、对应 counter、未补偿 SI 值及各自数据年龄；
无样本显示 unavailable，过期保留最后值但 valid=false。raw 重复计数不重发，也不刷新独立样本年龄。

原有框架测试保留，另外包含工厂未实现、即使时间戳一致也不能虚构源绑定/对齐、历史容量及会话清理测试。SIGINT / SIGTERM 用实际进程和 lifecycle 服务测试。它们验证壳子的失败关闭和接口行为，**不是补偿精度、模型资格或实机验收**。本文件不沿用原仓库历史测试结论，交付包的实际构建结果由统一验证记录给出。

从交付包根目录可独立构建本包；构建/运行应使用隔离本地 DDS 域，生产部署入口未提供。
