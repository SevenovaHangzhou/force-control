# 双腕净力常驻与按需服务

[内置 Q8 观察分支](Q8.md) 在净力解算后使用 PLC 实际反馈，单独发布 `external_wrench_q8`。下文的 `notch` 配置控制解算前的固定陷波。启用该配置的腕不再创建 Q8 分支。

[D 与物理模型的统一接入规则](../../alignment-RPZ/docs/versions/d-a10-contract.md)。原生 D 和 profile 在启动复核通过后常驻发布，读者可直接订阅。仅未启用启动采零的兼容模式按租约启停。净力节点不写泵阀或运动。

默认 `net_wrench` 使用 rclcpp。Python 负责冷启动校验和后台采零，日常流式解算仍由 C++ 执行。详见 [500 Hz 运行和复测](CPP500.md)。

## 运行框图

```mermaid
flowchart TD
    Z[双 A10 profile（默认）或显式 D] --> T[等待唯一新鲜数据源]
    T --> W[5 秒估计 零偏固定后间隔 1 秒 再复核 2 秒]
    W -->|双腕通过| S
    W -->|失败| T
    S -->|换源并撤销旧租约| T
    C[兼容模式客户端] -->|按需申请| L[按侧管理租约]
    L -->|第一份有效租约| S[从当前写入位置开始读取]
    L -->|所有租约结束| I[停采并释放共享内存]
    R[Runtime-LOG 双腕六轴与关节状态] --> S
    S --> V[时间、总线、腕状态校验和计数去重]
    P[泵状态反馈] --> F
    V --> F[各腕上游固定陷波或旁路]
    F --> M{启动时选定一种算法}
    V -.空载原始均值.-> B
    C -.确认空载静止.-> B
    M -->|short_window| B[短窗零偏和姿态范围检查]
    M -->|profile| A[标定模型补偿]
    A --> O[按源时间限频]
    D[D 净力解算] --> O
    M -->|D| D
    O --> Q[符合条件时进行 Q8 观察滤波]
    P --> Q
    Q --> Y[独立 external_wrench_q8]
    B --> O
    O -->|原时间戳 WrenchStamped| C
```

## 客户端接入

原生启动采零会发布 automatic_tare=True。它描述启动方式。新版 RPZ 检查完整的 la77.net.v1 资质。旧版无版本号的输入仍按旧契约校验。

接口前缀为 /la77_net_wrench。以下租约在常驻模式可选，在按需模式用于管理采集生命周期。

| 服务 | 请求 | 成功语义 |
|---|---|---|
| `acquire` · AcquireStream | 随机会话 ID `client_id`、`side` 取 left、right 或 both | 返回 `lease_id`、`ttl_ms`、`strategy`、`publish_rate_hz`。相同 ID 和侧别重试复用租约 |
| `renew` · StreamLease | `lease_id` | 从本次续约重新计时，过期后需重新申请 |
| release · StreamLease | lease_id | 仅按需模式在最后一份租约释放后停采 |
| confirm_unloaded · ConfirmUnloaded | 有效租约与现场空载确认 | 仅供旧按需参考。常驻会话禁止单侧修改零偏 |

默认 `lease_ttl_ms=10000`，最多 64 份并发租约。客户端按返回时长的三分之一续约，未续约时用单调时钟自动回收。服务调用超时或 `accepted=false` 时停止使用本次数据并查看 `reason`。数据源故障会撤销全部租约。启用启动采零时，服务恢复后重新申请即可。固定档案模式保持原故障处理逻辑。

主话题 /la77_net_wrench/{side}/external_wrench 保留原坐标系、源时间、N 与 N·m，BEST_EFFORT 深度 8。常驻模式就绪后不依赖读者。下游同时检查同侧有效性、覆盖和诊断。

[双臂贴合判断](CONTACT.md) 使用同侧 force_base。存在订阅者且净力正在发布时，使用同帧关节角把三轴力变到基座系。

已加载安装环境且服务已启动时，以下示例客户端自动续约，Ctrl+C 时释放。客户端每 0.5 秒打印最新值，话题按节点配置发布。

```bash
ros2 run la77_net_wrench wrench_client --side right
ros2 param set /la77_net_wrench publish_rate_hz 100.0
```

第二行在另一个终端执行，频率对所有客户端生效。0.0 表示每个独立样本一条。按源时钟选帧，不插值、不重复补发。低频观察时需另核对消费端超时和混叠。原有 RPZ 仅订阅的流程需持有有效租约，可由同周期的示例客户端代持。短窗模式标记为 `bias_owner=short_window`，旧版 RPZ 要求 r6 标定，不能直接用于闭环。可选 C++ 共进程入口沿用原逻辑。

## 配置

沿用当前有效的 A10 本机档案、URDF、boot_id、共享内存来源检查。短窗模式也需通过这些启动检查。重建时用 `bash build.sh` 同时构建接口包与节点。按原 CPU27 启动流程设置 `LA77_STREAM_CONFIG` 为 JSON 绝对路径，或使用 launch 参数 `stream_config`。模板中的 null 和空列表必须根据实测填写，禁止当作现场参数。未设置文件时使用 profile，上游固定陷波关闭。

- [短窗模板](examples/short-window.template.json)选择 `short_window`。人工确认对应侧已空载、静止且无接触后，使用 `wrench_client --side right --confirm-unloaded` 或调用确认服务。仅取确认后连续的 `frames` 个独立**未滤波**六轴读数的均值，单位换算后从当前六轴数据直接扣除。无二次重力或档案零偏扣减。采集期间逐帧检查关节速度、计数步长、最大时间间隔和分量标准差。恒定接触力无法仅靠方差识别。
- 首帧七关节实测位置作为锚点。单个关节偏差超过 `max_joint_delta_rad`、样本断档或该侧最后一份租约结束时丢弃短窗零偏。失效后需重新确认，回原位也不会自动恢复。有效期间拒绝再次清零。双侧独立确认。短窗的 `coverage_supported` 表示在零点附近，不能解读为全姿态标定精度。
- [模型及陷波模板](examples/profile-notch.template.json)选择 `profile`，按现有档案计算静态重力、重力矩和会话零偏。新增算法需同步 [C++ 实现](src/la77_net_wrench/native/pipeline.cpp)、[模型导出](src/la77_net_wrench/la77_net_wrench/prepare_cpp.py) 和 Python 对照实现。全局单选，重启时生效。D 使用下节的独立冻结系数。
- 所有算法都可配置相同的 `notch` 对象。省略时关闭。每侧独立配置 1 至 16 个有效频点，均小于腕部采样率一半，quality 为公共 Q 值。`sample_hz` 为 500，`counter_step` 和 `max_jitter_s` 来自独立腕样本。六通道按频点依次滤波，限频发生在计算之后。可选 `raw_wrench` 始终保留未滤波原值。滤后结果不可替代独立保护信号。
- `pump_topic` 为唯一可信的周期性 `std_msgs/msg/Bool` 反馈，Reliable、Volatile，按本机接收时间判新鲜。气泵开启时使用实测频点，停泵、来源不唯一、反馈超时、计数或节拍异常时旁路并清滤波历史。开启陷波的短窗在泵状态不明时拒绝采零。现场需要提供该反馈及实测频点。驱动的 `/plc/io_state` 属于 RT-Control 内部消息，不能直接当作 Bool，开泵指令也不能证明泵已开启。
- 诊断包含 `active_leases`、`processed`、`published`、`notch_state`、`notch_gaps`、`pump_on`、`tare_state` 和 `strategy`。未做运动惯性补偿。

## D

从 [stream.json](stream.json) 选择策略。仓库默认使用 `profile`，生产启动入口在未设置 `LA77_STREAM_CONFIG` 时拒绝自动切换到 D。D 只在显式提供含 `"strategy":"D"` 的配置时启用。每次只运行一种策略，双臂共用同一策略。直接用 launch 启动时指定 `stream_config:=/绝对路径/stream.json`。

| strategy | 力 | 力矩 | 申请后首次空载确认 |
|---|---|---|---|
| D | 腕姿模型加空载参考 | 原静态模型 | 启动采零自动建立三轴力参考 |
D 使用传感器系重力方向及末三关节角的正弦、余弦计算三轴力，并以启动采零或显式空载参考窗口修正三轴力。原生 A10 启动采零路径使用物理重力矩与会话偏置，关闭启动采零时使用原静态力矩模型。保留可选泵陷波，无额外的 r6 重力或零偏扣减。

原生 D 在首次接入和换源时使用 8 秒双腕启动复核。下述 2 秒参考流程仅适用于未开启启动采零的按需模式，不授予闭环资格。

```bash
ros2 run la77_net_wrench wrench_client --side right --confirm-unloaded
```

沿用辨识扫描的 2 秒采集时长、关节速度和位置跨度、升降跨度及 0.2 秒反馈时限，独立样本计数步长为原记录的 2。首次参考窗口只初始化。重新确认时该窗口继续用旧参考计算，成功后从下一个样本起更新。运动、计数中断、确认方离开或已配置的泵状态变化会取消本次采参考。源失效或该侧租约全部结束时清除参考。未确认空载时请勿使用确认命令，静止检查无法识别恒定外力。

部署须提供与 stream.json 匹配的本地 ABCD 冻结包，校验三份 JSON 摘要和模型绑定。旧按需 D 保留观测用途。原生启动版 D 的闭环条件见[D 与物理模型的统一接入规则](../../alignment-RPZ/docs/versions/d-a10-contract.md)。

**验证范围**　使用 `scan-20261218-182512` 原轮记录逐窗口对照，按原始标记保留每个参考窗口的全部样本，未开启泵陷波。D 共 510 个双臂窗口。逐行核对六轴均值、合力与合力矩的 RMS 和峰值，最大绝对数值差统一按保守上界 5.08 × 10⁻¹³ 记录。在线参考用配置时长，录制时的窗口末尾可能额外包含数帧。结果是同一轮离线回放，不能替代新的跨开机实机验证。

## 本地复测

在 dual-a10 目录执行。使用临时合成数据，ROS 图测试仅限空闲的回环域 199。测试不读取现场共享内存。

```bash
source /opt/ros/humble/setup.bash
export LA77_BUILD_ROOT="$(mktemp -d)"
bash build.sh
source "$LA77_BUILD_ROOT/install/setup.bash"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=199 PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$PWD/../../../cartesian-admittance/verification:$PWD/../../../cartesian-admittance:$PYTHONPATH"
python3 tests/test_stream.py
python3 tests/test_abcd.py
python3 tests/test_ros_stream.py
python3 tests/launch_smoke.py
```

持有原始记录并放好模型 ZIP 时，可在相同测试环境中运行以下两项。

```bash
python3 tests/replay_abcd.py /path/to/scan-20261218-182512
python3 tests/ros_abcd.py /path/to/scan-20261218-182512
```
