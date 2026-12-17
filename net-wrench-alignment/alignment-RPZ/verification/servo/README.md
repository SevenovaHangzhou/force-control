# RPZ → Mink → Servo 影子验证：左右单臂与双臂分箱

2026-12-17 更新：[气泵时钟回放](../../docs/versions/pump-clock.md)支持带 sample_counter 的独立样本。使用 [filter.json 示例](pump-counter.example.json) 前请核对实际步长和采样率。未加两个新配置项时继续按原始时间戳逐帧检查。

[双臂分箱联调](双臂联调.md)提供双臂 Servo 离线构建、接触闭环、模拟带载回程及运动中异常注入步骤。

[右臂 M2 接触联调及复现步骤](M2联调记录.md)使用外部 Servo 交接源码与内存 Mock，单独运行。下方 replay.py 仍为不带执行器的影子入口。

2026-12-16，基于 force-control 4e686d5 的 fixed-p/2。此入口是**离线回放**，不申请控制权，不创建 ROS 节点，不发布目标。原 Rolling 路径仍是默认实现。输出的 TARGET / STOP 只用于对照，不能转发到执行器。

## 分工

1. 从参与侧 alignment/status 的法向速度和局部 Roll/Pitch 角速度开始，利用实测关节和分臂工具几何换点到 TCP。新分支只使用原有 demand 解析，不调用独立 DLS。启动配置须匹配各侧 A10、模型摘要和 15 轴顺序。
2. [ArmMink 与 MinkGroup](../../python-overlay/admittance_pipeline/mink_servo.py) 复用 15 轴 ArtifactMink 碰撞约束和轴映射，以同一快照做一次 Mink QP，冻结非参与自由度。复核关节预测位置、TCP 和吸盘速度以及单步插值。单臂输出七轴 rad/s，双臂输出一帧 14 轴；q1 仅作预测。保护依赖已有 RPZ 原始扳手检查；不得把过滤后的力用于替代保护。
3. [ServoShadow](../../python-overlay/admittance_pipeline/servo_shadow.py) 校验任务、源与执行会话、逐帧许可、时效和更新顺序。有效零速度仍是 TARGET。首触后提前确认吸附或贴稳均产生一次 STOP，之后不得恢复目标。完整停止和真实吸附确认都成立时，允许核对固定 P 与停车点 Q；输出 Q_VERIFIED 仍为 handoff_ready=false。正式 p_id 由 fixed-p/2 的 ReturnSession 在 Q 生成，origin_id 仅标识影子会话起点。
4. 固定 P 回程按 [Q→R→P](../../docs/return-to-p.md) 由 RPZ 编排，运控做带箱校验和从 P 预规划；不把 Servo 速度目标积分或倒放为回程。此版只离线核对 Q，不切换模式或执行回程。

## 复测

依赖 Python 3.10、NumPy、SciPy、PyYAML、Mink 1.3.0、MuJoCo 3.15.0、qpsolvers/DAQP，以及支持 15 轴和 position_margins 的 integ_operator_web 源码包。以下从 alignment-RPZ 运行，CARTESIAN_PY_ROOT 指向包含 integ_operator_web 包的父目录。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export PYTHONPATH="$PWD/python-overlay:$PWD/runtime/la77-rpz-direct.GPHEwAB5:$CARTESIAN_PY_ROOT:$PYTHONPATH"
python3 -B -m unittest discover -s verification/servo -v
python3 -B verification/servo/replay.py --synthetic 1000 --side left
python3 -B verification/servo/replay.py --synthetic 1000 --side right
python3 -B verification/servo/replay.py --synthetic 1000 --side both
python3 -B verification/servo/replay.py --session /path/to/offline-session
python3 -B verification/servo/replay.py --pump /path/to/pump-replay
```

**会话回放目录**：现场文件不入库。model.urdf、parameters.json（含 15 轴 joints、关节限值及 position_margins）、jog.yaml、meshes/（按 package URI 展开）、left.yaml 和/或 right.yaml（参与侧 RPZ 参数）、session.json、events.jsonl。合成测试用 --side；文件回放以 session.json 的 side 为准。旧文件缺省 side 时为 right。

### 双臂分箱回放

使用 [PairedRPZ](../../python-overlay/admittance_pipeline/paired_rpz.py)。session.json 顶层需 side=both、task_kind=independent_boxes、max_skew_ns、start_ns 和全轴 p；left、right 各自含下述 binding 和 settings。两侧任务、执行会话、epoch、P、场景、模型、预测期和求解阻尼一致；源会话、标定、载荷、工具、控制轴和限值按侧读取。共箱模式拒绝启动，不把独立抓取当作共箱闭环。

- FRAME 使用 snapshots 和 permits，均为含 left、right 的字典，单侧格式同下。两侧源时间差不超过配置阈值，取较新快照检查两个锚点。同一时间戳下两份全轴反馈必须一致。联合目标按运行模型轴序排除升降，不按字典顺序拼接；输出记录两侧源计数、时间、许可及整组最早有效期。
- 分臂事件含 side 和该侧身份。先完成侧产生 SIDE_HOLD；回放 HOLD_ACK 需 ack 含同侧身份、arm、request_id、command_held、measured_stopped 和七轴 q、measured_q。只有保持核对通过后该侧才被冻结。保持侧持续提供新反馈、保持窗或吸附状态及许可；重复样本不得续期。两侧均完成时输出整组 STOP，异常联停。
- 双臂影子支持整组 STOP 之后的 STOP_ACK 和 CHECK_Q。双臂运行中的带载回程仍按现有 fixed-p/2 基线，未连接新 Servo。

<a id="paired-stop"></a>

### 双臂分箱停车核验

1. 先停侧的 HOLD_ACK 增加 `first_held_write_sequence`，指进入保持的第一拍实际写入序号。旧样例缺此值只允许做跟踪回放，不能通过整组轨迹核验。最后一帧的时效限制仍适用，过期回执不得恢复运动。
2. 正常整组 STOP 返回 `request_id` 和 `arm_bindings`。STOP_ACK 与单臂一样包含 ack、trace、held、capacity、now_ns、feedback_ok、permit_ok。ack 和 trace 都需携带相同的任务、epoch、执行会话、模型、场景、origin_id，并原样关联 arm_bindings（left、right 各自包含 source_session_id、calibration_id、payload_id）。使用同一份 15 轴记录。示例见 [test_paired.py](test_paired.py) 的 stopped_pair。
3. 升降全程保持，先停侧从指定序号起指令不得再改变。核对实际写入连续性、轴序、P、Q、静止指令与实测 Q；不完整或错误轨迹锁存故障。过期会话及重复回执不能覆盖已确认结果。两臂可以先后确认吸附；发生失吸、取消或反馈失效后禁止继续核对回程。
4. HOLD 且两侧都确认吸附后才允许 CHECK_Q 输出 Q_VERIFIED，含 p、q、q_measured 和 `handoff_ready=false`。这里只验证影子数据，不发起实际带箱回撤，不代替全路径、制动与现场验收。

### 单臂输入和公共字段

- session.json：start_ns、p（关节名到静止指令值的映射）、binding、settings。binding 含正整数 epoch、15 轴 joint_names，及非空字符串 task_id、session_id、source_session_id、model_id、scene_id、payload_id、calibration_id、origin_id。source_session_id 使用本轮 RPZ session 的字符串表示；model_id 为模型规范化文本摘要。
- settings：prediction_horizon_s、qp_damping、minimum_sigma、tcp_twist_limit[6]、joint_velocity_limits[7]、held_tolerance[15]、anchor_joint_tolerance[7]。使用模型轴序及 SI 单位，升降用 m。全部明确提供。夹具中的数值只用于测试。
- events.jsonl 每行一个事件，含 event、now_ns（同一回放时钟）。FRAME 含 snapshot 和 permit。snapshot 含 binding 字段、arm=right、valid、feedback_ok、positions（全部实测关节）、anchor（对应的右七轴）、joint_stamp_ns、sample_counter、status（alignment 诊断 KeyValue 字典）。计数须从实际采样获取，与关节和状态使用同一源时间；不能把 RPZ 的输出计数当采样计数。status 中必须有当前源会话、bias_owner、phase、reason、姿态同步、速度及命令期限等原字段。
- permit 含相同身份、valid、permit_id、sequence（对应 sample_counter）、from_ns、until_ns、brake_ns、lower_rad_s[7]、upper_rad_s[7]。使用逐帧约束，截止取源时间 + TTL、指令截止和许可截止减制动预算的最小值。记录不代表现场存在许可颁发方。运行时耗时叠加到回放时钟检查算后过期。
- 非 FRAME 事件含 feedback_ok、permit_ok，工艺事件附相同身份。TICK 必须独立于新帧插入，覆盖断流；CANCEL / SUCTION_LOST 触发故障停机；CONTACT / SEATED / SUCTION_CONFIRMED / BOX_NOT_FOUND 描述工艺。STOP_ACK 另含 ack、trace、held、capacity。ack 含身份、request_id、command_held、measured_stopped、measured_q[15]、last_write_sequence、trace_id；trace 含身份、trace_id、joint_names、complete、final 及 samples，每行含 written、write_sequence、relative_ns、q[15]、v[15]。CHECK_Q 只校验影子交接。参看 [测试样例](test_servo.py)。
- 泵回放目录：filter.json 给出 rate_hz、band_hz、quality、window、hop、min_peak_fraction、max_jitter_s；wrench.jsonl 每行含 stamp_ns、wrench[6]、pump_on 和 contact。仅对有明确泵状态的空载段学习，接触期间冻结主频；断流或未知泵状态旁路。[滤波器](../../python-overlay/admittance_pipeline/pump_notch.py) 的 raw 和 control 分开输出，不改变线上净力或保护。

## 验证与限制

2026-12-17 对照：以 0112d56 为基线，同一台机器、相同单线程数值库和 15 轴合成模型，每组预热 20 帧后计时 1,000 帧。下表为适配器毫秒数，输出关节速度、关节目标、TCP 与吸盘速度按原序逐帧计算 SHA-256，三组新旧摘要分别一致。26 项影子测试、13 项 fixed-p/2 回归通过。

| 组别 | 原 P50 → 优化后 | 原 P99 → 优化后 |
|---|---:|---:|
| 左 | 1.541 → 0.854 | 2.238 → 1.099 |
| 右 | 1.483 → 0.830 | 2.178 → 1.073 |
| 双臂分箱 | 1.773 → 0.953 | 2.763 → 1.314 |

表中列最终版复测。首次优化后左、右、双臂 P99 分别为 1.228、1.138、1.135 ms。两次复测均未出现超过 20 ms 的帧；数值受本机调度影响，不能作为现场最坏耗时。

优化只用于影子预测的单步关节直线段。用起点最小距离下界减去所有参与碰撞对中两物体位移上界之和的最大值；仍大于规定间距和数值容差时，整段可直接通过。其他情况继续执行原曲线检查。Mink 碰撞约束和起点检查不变。此项不用于真实制动包络或带箱回程，未在 CPU27 上测量。

### 2026-12-16 旧基线

更新后 21 项测试通过。每组预热 20 帧后采 1,000 帧，以 15 轴合成模型回放，包含状态解析、许可核对、Mink 与碰撞复核。下表为本机整段适配耗时，非 CPU27 现场数据。

| 参与侧 | P50 / ms | P99 / ms | 最大 / ms | >20 ms |
|---|---:|---:|---:|---:|
| 左 | 1.483 | 2.144 | 2.466 | 0 |
| 右 | 1.450 | 1.703 | 1.852 | 0 |
| 双臂分箱 | 1.730 | 1.944 | 2.081 | 0 |

### 右臂首轮基线（历史）

本机合成模型为右七轴、左七轴、一个升降轴，不含现场箱体。初测预热 20 帧后取 1,000 帧，适配器计算 P50/P95/P99/最大值约 1.48/1.60/1.66/1.88 ms，Mink QP P99 0.18 ms。测时不含 ROS、真实采集、RT 写入和机械响应。不同机器及场景需重新测量。合成球体靠近时，同一 10 mm/s 请求被约束到约 0.25 mm/s；越过碰撞余量后拒绝。12 项影子测试及 13 项原 fixed-p/2 隔离测试通过。50→72 Hz、6 N 合成振动下，接触后 1 s 的 15.3 N 阶跃均值约 15.295 N。不能据此认定现场泵频和最优带宽。

另增 C++ 可选参数 policy.step_budget_dt_s，单位秒，默认 0 沿用原行为。启用需在 update_period_ms 对应秒数与 max_dt_s 之间。限速额外考虑 max_step / max(实测周期, 设计周期)，积分、加速度和超时仍用实际时间。30 档测试中，原方案在 22 ms 单拍出现冲突，合成设计周期 25 ms 将速度预算限制为 24 mm/s，测试通过；未把 25 ms 写入现场档位。

下一阶段需要实际的执行会话仲裁、独立停止和重试回执、ServoState、已写轨迹导出、制动与环境许可来源、跨域接口冻结及 15 轴配套验证。场景与载荷必须由上游提供，现有 Mink 身体几何只验证双臂与自身碰撞；不证明未知环境或制动全过程安全。正式接入前复核样本时钟和许可，比较默认 Rolling、真实生效的短提前量 Rolling 与 Servo，并在 CPU27 实测全链时延。
