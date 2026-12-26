# RPZ 版本记录

## 2026-12-23 · 外部净力输入和同戳关节反馈

[反馈桥、接入检查和实测边界](docs/versions/net-v1.md) · 双臂外部净力入口按需管理反馈桥。可单独检查读数和源时间，不取得运动控制权。

[双 A10 净力准入更新](docs/versions/d-a10-contract.md) · 原生 D 和 physical 共用输入质量检查，支持启动复核后常驻发布。RPZ 预接触窗口只核验，不重复扣零。

## 2026-12-23 · 回程交接终态保护

同一任务只处理首个终态。FAILED、ENDED、PARTIAL 或独立复核失败均结束本次交接，迟到的成功结果不能恢复授权。REJECTED、STOP_PENDING 不触发领取。复核期间可撤销，返回轨迹前再次检查结果新鲜度、计划和路径许可期限。

[改动与验证范围](docs/versions/handoff-recheck.md)

## 2026-12-20 · 三种探测策略离线回放

[对照说明与测试](motion-integration/decision-replay/README.md) · 分开记录真空事件、首次力候选和事件时力状态。保持泵阀权限及执行端不变。

## 2026-12-20 · 停用提前启泵候选

移除候选的泵阀写入和适配文件生成路径。离线选择器仅返回观察模式，旧策略显式拒绝。运控发布逐侧通知，RPZ 负责接收。

[版本核对与离线验证](docs/versions/preseat-a.md) · [接入说明](motion-integration/preseat/README.md)

## 2026-12-17 · 气泵陷波回放的采样时钟

新增可选的独立样本计数检查、滑窗相位偏差检查及逐帧复位原因。保留原始时间戳和保护输入。现有配置默认沿用原逐帧检查。[配置和验证](docs/versions/pump-clock.md)

## 未发布 · 2026-12-17 右臂 RPZ 与 M2 离线联调

新增只用内存 Mock 的 M2 测试工具，复现首帧时效及许可边界，比较侧吸与顶吸，核对 Q 停稳和 Q→R→P 交接。3° 斜面的压力达标早于姿态对齐。[曲线、数据和适用范围](verification/servo/M2联调记录.md)

## 未发布 · 2026-12-17 双臂停车与单步碰撞复核

双臂分箱回放可检查完整 15 轴已写轨迹和两侧吸附屏障，生成 Q_VERIFIED，不能以此交权。复用现有几何位移上界减少重复细分，近界自动走完整曲线验证。[输入变化与对照结果](verification/servo/README.md#paired-stop)

## 未发布 · 左右单臂和双臂分箱

将影子求解改成按臂配置的单次 Mink QP。双臂逐侧核对时间、源会话与许可，支持保持回执和故障联停，未开放共箱模式。[回放格式与三组测时](verification/servo/README.md)

## 未发布 · 右臂 Mink 单步影子验证

新增 15 轴约束求解、逐帧许可与锁存停止回放、停车点 Q 记录核对、泵振动离线陷波和可选的单步周期预算。正式 Servo 消息和实际写入仍待实时侧联调。见[范围与测时](verification/servo/README.md)。

## 2026-12-16 · fixed-p/2 联调候选

固定本轮 P，Q 保姿脱离到 R，再恢复 P 关节构型。运控并行准备后续搬运，校验和计划分开回复。旧回程配置与消息必须升级。[版本差异和验证](docs/versions/fixed-p-2.md) · [架构与接口](docs/return-to-p.md)

## 未发布 · 原生建议桥与进程内通信

可选 C++ 路径使用与净力同源的七轴关节快照计算吸盘和 TCP，复用当前 FK 及雅可比；执行端只复用已验证的不可变快照，保留发送前时效和实际偏差检查。[数值对照、ROS 隔离测试与切换说明](../native/README.md)

## 未发布 · CPU27 时序

单臂、双臂及回 P 按单调时钟定期规划，计算后复核发布期限和剩余提前量；桥、RPZ 和 Rolling 各自给出时序统计。[复核与边界](docs/timing.md)

## 历史 · 76def5a 原路回程（已替换）

常驻执行器支持单臂及双臂，记录已确认轨迹并按时间反向生成回程。吸附确认与带箱路径校验分开；回程独立计程，停稳及实测位姿合格才发交权结果。旧入口仍按接触点结束。见[回程接入与验证](docs/return-to-p.md)。

## 2026-12-15 · 双 A10 共享净力接口（开发版）

按侧发现独立 r6，检查会话、标定、来源和覆盖。下游只校验预接触稳定性，不再重复扣零。已执行本地离线检查，未做 ROS 2 实机验收。[接口与边界](../README.md#compatibility)

## 未发布 · 2026-12-15

将原独立版的侧吸、顶吸模式和法向核对同步至 r2 计算节点与流适配；保留原顶吸倾角范围、双臂去皮和保持逻辑。顶吸可单独关闭刚度估计。通过本地 6 组 CTest 与 10 组分臂配置检查，现场未复测。[接入说明](运控接入接口.md#箱面模式)

## 独立补丁归档 · 2026-12-14

迁入[独立版侧吸/顶吸改动](proposals/side-top-20261214/)作为待合入补丁，保存配置模板、基线哈希和原版验证摘要。现有 runtime、r2.4 推荐版本及现场行为未改变。后续 RPZ 开发统一在本库维护。

从 1.0 实机基线开始记录。2.0 各版本页包含改动内容、验证结果与源码差异。

| 版本 | 工程记录 | 优化方向 | 版本说明 |
| --- | --- | --- | --- |
| r2.4 | 2026-12-11 | 双臂 0.2 s 滑动去皮，最长等待 2 s，每次落盘六轴统计和超限轴 | [现场调整与验证](docs/versions/r2.4.md) |
| r2.3 | 2026-12-09 | 双臂保持窗、单侧无箱、吸附提前结束与分段结果 | [双臂独立收尾](docs/versions/r2.3.md) |
| r2.2 | 2026-12-08 | 接入双臂联合执行器，两臂同步出发、各自贴合，单一 Rolling 写入 | [联合执行器](docs/versions/r2.2.md) |
| r2.1 | 2026-12-08 | 停用 15 Hz 低通，缩短当前净力进入修正计算的路径 | [停用低通](docs/versions/r2.1.md) |
| r2.0 | 2026-12-08 | 固化单侧连续前探和贴合基线，左右可选 | [分臂基线](docs/versions/r2.0.md) |
| 1.0 | 2026-12-05 | 跑通右臂前探、首触制动、贴合和停稳保持 | [实机基线与 2.0 优化](docs/versions/1.0.md) |

最新版独立代码包见 [r2.3 发布页](https://github.com/SevenovaHangzhou/force-control/releases/tag/rpz-2.0-r2.3)。

## 未发布 · physical 静态源用于低速 RPZ 闭环

RPZ 适配器新增显式 `admission.static_rpz_closed_loop`。开启后，已通过
零偏、数据新鲜度、A10 模型、姿态覆盖和唯一发布者检查的 physical 静态净力
可进入低速 RPZ 贴合执行流。诊断仍保留 `algorithm_qualified=False`、`closed_loop_eligible=False`，动态或惯性补偿资格不会被伪造。双臂 20/30 mm/s 生产模板统一启用该 RPZ 专用准入，输入开关仍默认为关闭。[版本说明](docs/versions/static-test-admission.md)

## 未发布 · 离线路径模板匹配

新增 `offline/approach_templates.json` 和只读匹配工具。已登记一条右臂 A10
十吸嘴顶吸的碰撞核验起点，命中模板后仍要求现场做模型、净空、限位、奇异性、
气管和线缆快速检查。未命中时明确返回完整在线碰撞检查要求，不通过修改阈值
放行。[离线模板与现场检查](docs/offline-path-template-and-runtime-check.md)
## Unreleased

- Low-speed static RPZ admission no longer requires `pose_verified`,
  `coverage_supported`, `algorithm_qualified`, or `closed_loop_eligible`.
- `source_valid`, current net data, session zero, A10 model/calibration identity,
  freshness, READY state, and unique publisher checks remain hard gates.
- The diagnostic flags remain unchanged and are not promoted by this rule.
- RPZ discovery preflight now applies the same static admission rule and no
  longer rejects a live source solely because coverage is false.

