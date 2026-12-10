# 算法接入位置与验收

> **2026-12-02：** W01–W04、W07、W08 已实现，W05 未实现（配置 `tcp_frame` 时工厂拒绝）。`BackendSkeleton` 已换成 `StaticGravityBackend`；
> W02 增加了保持样本的首次出现时刻，W08 的无接触确认契约由后端接口的 `request_bias_capture()` 和节点的确认服务补上。
> 各插槽的实现、原因码和对照下文最小验收的测试情况见交付根目录 `docs/06_功能实现交回_20261202.md`。下文是交接时的原文。

2026-12-01 新增 `observation_only=true` 的原始/测量实时观测，该模式完全跳过下面的补偿调用链。
`measured_state` / `measured_wrench` 不能作为已经补偿的输入；本文件中的 W01–W08 仍只负责净外力算法。

框架承担 ROS I/O、生命周期、参数冻结、基础输入验证、有界缓存、源时间保留、输出检查和诊断。算法同事实现 `src/backend.cpp` 中 W01–W05 / W07 / W08，并根据已冻结采样契约扩展必要的配置与测试。不得仅把默认失败返回改为成功来接通发布。

## 实际调用链

```text
configure
  → read_config()
  → create_backend(configuration, reason)                       W01
activate / 时钟回跳
  → reset_observations(): generation++、清空历史
  → backend.reset_session(generation)                          W07
有效 wrench / counter / 实际 joint 回调，以及诊断计时器
  → process_channel()
  → active + 输入格式/年龄 + 独立counter + 无复位门禁
  → bind_source_sample(wrench, bounded_counter_history)         W02
  → align_actual_joints(bound, bounded_actual_joint_history)    W03
  → 校验绑定身份、对齐来源与有限值
  → backend.observe_preparation_sample(aligned_sample)         W08（同源去重）
  → backend.qualified(generation) + identity完整性              W01
  → backend.evaluate(aligned_sample)                           W04/W05
  → output_matches + 再检查输入年龄                             W06
  → 保留原source stamp，发布sensor及可选TCP外力
```

当前工厂实际被 configure 调用并返回空指针，因此每条合法观测最终停在 backend unavailable；W02/W03/W08/W01/W04 的节点调用位置已经写好，工厂实现后将按顺序执行。准备入口先于会话资格门禁，使未具资格的后端可以观察本轮初始化样本；W08 默认无动作，W01 仍返回 false。其余插槽继续默认失败，防止只实现前一个插槽便意外输出。

每路在当前世代记录 W08 正常返回后的 stamp / counter，同源再次触发时跳过观察，后退或冲突身份拒绝；会话重置清空记录。后端仍须按 generation + counter + stamp 幂等，尤其异常前已部分执行时，不能把重试次数当独立样本数。

## 插槽和责任

| 编号 | 位置 | 必须实现与验证 |
| --- | --- | --- |
| W01 | `create_backend()`、`BackendSkeleton::qualified()` | 工厂读取并验证权威模型、传感器/台套标定、工具及负载等静态资源；构造成功不代表本轮零偏已就绪。`qualified()` 另核对单位/符号、装配、TF、标定独立验证与当前会话资格。身份用内容版本/哈希，不能用文件路径或开关代替。缺项返回 nullptr / false 和原因。空载也要有明确负载身份，不能以空字符串推断空载。 |
| W02 | `bind_source_sample()` | 证明原始 SI wrench 与独立 counter 属于同一物理样本。不能以“都是最新”“时间接近”“counter 看起来新”建立绑定；现有消息不足时先补采样契约。保留源时间与世代，重复/歧义/跨会话返回 nullopt。 |
| W03 | `align_actual_joints()` | 依据明确时间基准在有界实际反馈历史中精确匹配或受限插值，按 `required_names` 排序。明确角度跨圈/直线关节单位及最大同步误差；禁止把最新快照当对齐值，禁止无依据外推。速度若是算法必需，缺省就拒绝。 |
| W04 | `BackendSkeleton::evaluate()` | 从未软件去皮的传感器系读数扣固定零偏及实际姿态下工具/负载重力和重力矩。遵循标定符号与实际装配，输出净力 F[N]、净矩 M[N·m]；不重复扣补偿，不以恒零或透传替代。缺数据返回 nullopt。 |
| W05 | 同一 `evaluate()` 的可选 TCP 路径 | 同时做旋转与矩心平移，明确向量方向。若 r 是传感器原点至 TCP 的传感器系向量，则先 M_TCP,S = M_S − r×F_S，再旋转 F 和 M 到目标轴。没有验收过的 TF 不返回 TCP 结果。 |
| W06 | `processing.cpp` 已有框架门禁 | 检查输出 source stamp、counter、generation、frame、有限值和当前年龄；检查请求 TCP 时结果完整；每个独立源最多发布一次。算法新增字段/失败模式后同步扩展该门禁及测试，不把资格写成可绕过参数。 |
| W07 | `reset_session()` | 激活、失活及 ROS 回跳触发新世代；清理算法滤波/关联缓存，旧会话零偏或资格不得自动继承。读取配置资源得到的静态模型也必须与新会话装配一致。 |
| W08 | `observe_preparation_sample()` | 只观察已经 W02 绑定、W03 对齐且通过来源/有限值检查的本轮初始化样本；输入 F[N]、M[N·m]，实际 q/qd 按关节单位契约，不返回外力。数据到达、数值稳定或调用次数都不是无接触许可。实际无接触确认及零偏采集开始/结束/取消控制契约仍待实现；未获许可、准备失败或数据不足必须保持不具资格。缓存有界，按 generation + counter + stamp 幂等，异常部分执行后的重试不得重复累计资格。 |

`BackendSkeleton` 只是实现位置示意。可以改为实际类或从同包工厂构造已有经过验收的实现，避免保留两份相同算法。框架不会在本包复制 URDF、厂家协议或标定权威文件。

## 输入/输出结构

- `WrenchObservation`：传感器原点和轴向的六维 SI 读数、源 stamp、generation。
- `CounterObservation`：独立 state 消息的源 stamp、counter、generation；**不是**已与 wrench 绑定的样本。
- `ActualJointObservation`：实际关节名称、位置、可选速度与源 stamp / generation，单位按关节契约。
- `BoundSample`：只有 W02 证明对应关系后才成立的 wrench + counter。
- `AlignedSample`：W03 对齐到 wrench 源时刻的实际 q / qd，并完整保留绑定身份。
- `CompensatedWrench`：净 sensor wrench、可选净 TCP wrench，以及 source stamp / counter / generation 和 frame；输出资格通过 W01 获取。

## 完成插槽后的最小验收

1. W01：错误传感器/装配/模型/标定/负载版本全部拒绝；运行世代切换不能沿用旧零偏资格。
2. W02：乱序、丢包、重复、同 stamp 不同计数、不同发布频率、计数器复位均不能误绑定。
3. W03：名字乱序正确重排；已知轨迹的时间对齐误差可量化；缺轴、过期、跨会话、需速度却缺速度、外推全部拒绝。
4. W04：已知合成重力+零偏数据和独立录制数据分别回放；不得只用拟合数据自己验自己。正负方向、姿态变化及负载切换有可追溯的残差结果。
5. W05：纯力产生的力臂矩、纯矩、非单位旋转、往返变换均有独立期望值；确认符号和参考点。
6. W06/W07：后端失败/抛异常/NaN/错误frame/错误身份/计算过期时无输出；停用后无消息，新会话旧样本不能重放。
7. W08：未获无接触许可时，即使输入持续到达或稳定也不能取得零偏资格或输出；绑定/对齐失败的样本不进入准备；重复回调及异常重试不增加独立样本数，世代切换清空准备状态。实际采集控制须待契约实现后再验收。

当前壳子测试只覆盖框架和默认拒绝路径；有效输出、绑定正确性、时间插值、补偿精度与 TCP 物理一致性都留给完成插槽后的测试。正式对接还需公共契约、配置源与生产组合验收，本包没有现场执行授权。
