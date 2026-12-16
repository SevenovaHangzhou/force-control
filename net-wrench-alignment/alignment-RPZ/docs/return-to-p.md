# 固定 P 点、分段带载回程、运控并行预规划

**fixed-p/2 · 双 A10 · 2026-12-16 联调候选**　[ROS 2 完整消息表](../../运控与RPZ导纳_ROS2接口对接说明.md) · [Git 差异和验收记录](versions/fixed-p-2.md)

![固定 P 的双路同步架构](fixed-p.png)

## 三个位置如何定义

| 点 | 约束 | 处理 |
|---|---|---|
| P 预接触位 | 运控先把机器人送至预接触位并停稳。执行器接管时按模型轴序固定本轮实测位置和参与侧 TCP | 运控从这个 P 的静止状态规划搬运。整个任务只读，不能用 Q 或路径截断点重定义 P |
| Q 吸牢停稳位 | 全部参与侧有可靠吸附确认，前探结束并有停车回执 | 发送实测 Q 用于确定箱体挂接关系。连续执行的起点取最后确认的 Rolling 锚点，核对实测偏差。保留吸附和失吸监测 |
| R 脱离点 | 运控根据箱体、支撑、相邻箱和出入方向给出每侧基座系平移量 | 保持 Q 姿态脱离，充分净空后恢复 P 构型。若一段直线无法安全脱离，拒绝本轮，另行规划 |

顶吸通常需要先离开支撑面。侧吸要根据托底和剪切条件确定方向。向量由运控逐任务提供，配置仅限制其长度。不能证明侧吸可承重时不允许抬升。P 必须同时适合空载接近和带箱停留，箱体到 P 仍干涉时须在新任务中重选 P。双臂仅支持独立负载，同箱协同需要闭链约束，当前不得开通。

## 并行关系

1. 在 P 绑定轴序，运行双 A10 净力和 RPZ 贴合。吸牢后结束贴合修正，保留回程监测。吸附状态依赖外部可信信号，开阀和力值不能代替。每轮固定会话零偏。
2. Q 停稳，发 `carry_plan_request`。运控只计算 P 至目标的带载轨迹，不取得第二个 Rolling 写入权。另一路生成 Q→R→P 的关节曲线，运控用独立校验工作线程回复 `return_clearance`。两项不能互相等待。
3. Q→R 沿指定直线，逐点用基座系几何雅可比迭代求解。R→P 在关节空间平滑恢复原构型，TCP 可能走曲线。两段共用三次均匀 B 样条，三重端点使 R 和 P 的速度、加速度为零。R 无固定停留时间。运行时按 q/v 三次 Hermite 插值，保留完整轴序。未参与轴保持锚点。
4. 本地分块调用原轨迹校验与碰撞模型，抽查 Q→R 节点及中点偏差。外部须另外检查真实箱体、工具和其他机构的全曲线扫掠、载荷能力、停止包络、R 净空和 P 可达性。无授权不下发，禁止失败后倒放或直接连线。
5. P 先到则保持等待，计划先完成则缓存。验收实际 FK、关节、保持轴、控制器停稳、监测和有效期。关闭建议输入及会话，释放本轮租约并发成功结果。运控须重新核验现场、吸附、速度和写入权再启动。首版要求在 P 停稳，禁止二次回撤和过点飞接。

预估从 Q 至可接管用时为 `max(生成与审批时间 + 回程时间, 预规划时间) + 交接时间`。与串行相比理想节省两支耗时的较小值。按同一 task_id 记录 Q 请求、审批、回程首包、计划 READY、P 停稳、result 和运控首包，比较同负载同路线串并行 P50/P95，单列失败与重规划。当前无实机节拍结论。

## 入口

使用本目录配套的 C++ 节点、执行桥、python-overlay 和启动脚本。沿用[双 A10 接入说明](../运控接入接口.md)准备净力会话、模型、现场配置和 CPU27 入口。更新 C++ 后必须重新构建，缺少 monitor_return 服务时拒绝回程任务。开机后仍由独立净力节点发布 r6；手推影子节点不参与。

常驻程序入口为 `runtime/la77-rpz-direct.GPHEwAB5/run-dual-rpz-r2.sh --return-to-p <left|right|both> <现场策略.json>`。选择单臂时仅启动对应贴合节点和桥，另一侧保持。所有回 P 任务统一使用下方无侧别前缀的任务话题。原单臂一次性入口和不带该参数的双臂入口不执行回程。

## 策略与参数

从 [策略模板](../return-to-p.template.json) 另存现场策略。所有字段必填，空模板拒绝启动。升降轴按米，其余转动关节按弧度。实机值需在对应型号、吸附方式及载荷下验证。

| 参数 | 作用 |
|---|---|
| position_tolerance_m / orientation_tolerance_deg | 实测 P、Q 与目标偏差上限及 Q→R 保姿路径偏差上限 |
| extraction_s / recovery_s | 两段时长，按 spacing_s 向上取整且各至少 3 个间隔。过短可能触发曲线或关节约束 |
| max_extraction_m | 脱离向量模长上限。正长度，frame 必须与当前链基座相同 |
| held_tolerance | 未参与关节与升降实测偏差上限，分别用 rad 和 m，数值同取现场两者较严值 |
| max_points | 整条回程点数上限，两个区间数之和加 1，至少 7，与单窗缓冲容量独立 |
| suction_timeout_s / clearance_timeout_s | 全部保持后等吸附的预算，以及审批和监测切换各自的等待预算 |
| return_timeout_s / carry_timeout_s | 回程执行预算需含首次提前量和末窗保持余量。到 P 后另计等待计划预算。两种许可都须覆盖实际交接 |

## 运控接入

[适配器](../python-overlay/admittance_pipeline/motion_handoff.py) 在运控侧每个 task_id 创建一次。订阅和发送按[完整对接表](../../运控与RPZ导纳_ROS2接口对接说明.md)，回调收到 JSON 字典后按下例接入。提供的线程池并行调用现有规划器和带载校验器。两者须有独立或线程安全的场景快照、超时和取消能力。这里不包含公司的私有规划器、机器人制品、ROS 安装或实际硬件权限。

```python
from admittance_pipeline.motion_handoff import MotionHandoff

job = MotionHandoff(task_id, ros_now_ns, send_json, plan_loaded,
                    inspect_loaded_curve, check_start)
# carry_plan_request 和 return_plan 在两个独立订阅中处理
def on_carry_request(data):
    job.submit(data)

def on_return_plan(data):
    job.submit(data, clearance=True)

def on_terminal_result(data):
    trajectory = job.claim(data, check_handover)
    if trajectory is not None:
        queue_for_motion_owner(trajectory)
    job.close()
```

- send_json 接收话题短名和字典，发布至 /motion/rpz/ 下同名 String。使用同一 ROS 时钟。plan_loaded 返回轨迹和失效时间 ns，check_start 须核对初始关节构型、速度为零、模型及挂接关系。
- inspect_loaded_curve 返回校验有效截止时间 ns，失败抛异常。clear_until_ns 需覆盖回程预算和交接。返回布尔值无效。失吸单独发 suction_lost，场景变化调用 invalidate 并发 end。临时 STOP_PENDING 不销毁本轮监测。
- check_handover 仅在吸附持续有效、实测 P 和停稳、现场版本一致及租约切换条件满足时返回 True。claim 单次取出轨迹，不负责创建发布器。常驻发布者仍需运控协调释放或共用唯一仲裁入口。执行前再次核对实际写入权及有效期。
- 失败时保留泵阀控制和监测，执行受控停止，未确认停止时 BLOCKED。按现场处置流程恢复。没有自动松阀或带箱自动重试。

## 文件索引

[曲线和 IK](../python-overlay/admittance_pipeline/return_path.py) · [状态和消息匹配](../python-overlay/admittance_pipeline/return_session.py) · [Rolling](../python-overlay/admittance_pipeline/dual_stream_runner.py) · [ROS 2 执行器](../python-overlay/admittance_pipeline/dual_execution.py) · [测试](../verification/r2/test_return_to_p.py)
