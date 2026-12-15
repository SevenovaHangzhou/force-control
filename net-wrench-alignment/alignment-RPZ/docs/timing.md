# CPU27 控制链时序与现场复核

本版提供软实时调度、过期拒绝和分段观测。Python、ROS 2、Linux 调度和规划求解没有硬实时最坏时延保证。现场启用前要测真实 CPU27、双臂并行、录包、负载校验和运控竞争下的表现。

## 节拍与保护

| 环节 | 当前配置 | 观测和处理 |
|---|---|---|
| 双臂净力 | 默认 2 ms 轮询，按独立计数发布；不将重复计数当新样本 | r6 发布前再次核对源时间与配置的 source_max_age_s。诊断的 max_poll_us、max_poll_gap_us、max_poll_cycles、max_net_age_ms 是最近一段的峰值，poll_overruns、missed_poll_periods 和 ring_gaps 为累计计数。两侧进程 CPU 不能相加。 |
| RPZ 与位姿 | 标准配置 20 ms 更新，独立力样本仍逐条检查 | alignment/status 报告 tick_gap_us、last_tick_work_us（上一轮含发布耗时）、max_tick_work_us、tick_overruns 和 tick_missed_periods。周期缺口按间隔完整跨过的额外周期计，不代表硬件丢帧。预览发布前再次核对源 TTL。 |
| 配对与执行桥 | r6 入桥最大源年龄 30 ms，按原始时间戳精确配对；执行建议另受 valid_until_ns 限制 | 消息构造后再次核对时间和 r6 资格，过期就关闭输入。桥状态的 publish_timing 报告每臂历史最大投影与组包时间、发布前历史最大源年龄和过期次数。 |
| 单臂、双臂及回 P | 以当前 stream.period_s 为准；标准配置 30 ms | 单调时钟安排下一轮，超周期跳过，制动请求可提前唤醒。发送前重新检查两侧数据有效期以及控制器 replace_lead_ms 余量。回程不复用前探目标，继续检查本轮监测资格、取消和回退期限。 |

历史单臂入口通过 cartesian_admittance_stream/status 发布 timing，常驻执行器通过 motion/rpz/status 及 result 发布。approach 与 return 分别计数：cycles、overruns、skipped、max_work_ms、max_wake_late_ms、min_send_margin_ms。余量为实际提前量减控制器要求，非正值不得下发。超周期记录和输入失效是不同事件，不能只看平均 CPU 判断时效。

## 只读观测

加载现场对应的 ROS 2 和 DDS 环境，在 alignment-RPZ 目录执行：

```bash
python3 -B verification/r2/observe_timing.py --seconds 120
```

只订阅状态，不发任务。用独立观测进程分别记录空闲、接近、双臂贴合、保持以及回程。故障和超限注入只在隔离域进行。部署启动脚本先进入现有 CPU27 分区，数值库单线程；需核对整个分区负载以及启用录包后的变化。

报告包含 observed、unobserved、stats、counter_deltas、counter_resets、latest_stream 和 invalid_messages。每项最多留最近 16,384 个观测值。针对名称含 max 的指标，P99 表示观测到的峰值序列分位数，不能当成原始逐帧 P99。计数为第一次和最后一次读数之差，若重置则为 null。latest_stream 为各阶段最后一份非空任务统计，不统计 IDLE 缓存。仅完成接触任务时，回 P 应显示未观测。

核对原始环无丢帧、两侧独立计数、数据年龄、过期次数、跳过周期、最小发送余量及真实停稳回执。超周期或遗漏要结合录包定位；未覆盖阶段和未给定的现场抖动预算均不判通过。预接触统计写盘和回程校验属于阶段切换开销，必须另看完整任务耗时；不计入匀速段的计算基准。

## 本地验证记录

- 合成双腕关节与原始值 20,000 对：读取、原生补偿、手推影子计算合计 P99 64.081 µs，最大 219.143 µs，未超过 2 ms，输出哈希与既有基线一致。不含 ROS、RPZ、IK、Rolling 或现场调度。
- 51 项净力及影子测试、6 组 CTest、9 项回 P、5 项时序注入、13 个双臂模拟执行器场景通过。隔离 ROS 使用合成配置和本地进程通信，未测试实际网络和真实执行器。
- [时序用例](../verification/r2/test_timing.py)需要当前 ROS 接口和笛卡尔依赖，加载后在本目录运行 `PYTHONPATH="$PWD/python-overlay:$PYTHONPATH" python3 -B verification/r2/test_timing.py`。
