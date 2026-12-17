# 气泵自适应陷波 · 独立样本时钟

2026-12-17，基线 7a797fd。仅适用于 [PumpNotch](../../python-overlay/admittance_pipeline/pump_notch.py) 离线回放。接入前仍需验证真实采样节拍。没有改动在线 r6、RPZ 执行器、时效许可或硬件保护。

## 接口

1. 每腕单独建实例。源端核对身份、采样状态和有效性，从 Runtime-LOG 按 sample_counter_raw 去重。保持完整源时间，禁止把 ROS 发布次数、行号或补帧序号当作设备计数。会话、采样率或设备切换时重新建实例。
2. 原配置继续使用 max_jitter_s。启用[示例配置](../../verification/servo/pump-counter.example.json)需同时给出 counter_step 和 max_phase_span_s。前者为相邻独立样本的计数差，后者为一个 FFT 窗口内允许的相位偏差极差，必须小于一个样本周期。本次样本步长 2、500 Hz，名义样本周期 2 ms，示例范围 1.1 ms，取一个总线周期加 0.1 ms 余量。计数模式用该约束替代逐间隔 max_jitter_s 检查。现场步长变化时须复核，不能自动推定跳号为新步长。
3. 每行数据含 stamp_ns、wrench 六维数组、pump_on、contact 和 sample_counter 整数。建议采用有效的同帧净力。保护和时效校验始终使用原始数据及源时间。输出保留 stamp_ns、sample_counter、raw，另有 control、frequency_hz、reset_reason 和 shadow_only。
4. 对每帧检查计数及时间严格递增。以计数差除以步长得到样本索引 i，计算相位偏差 e(i)=t(i)−t(0)−round(i×10⁹/rate_hz)。检查单步偏差和最近 window 帧内 max(e)−min(e)。无插值、补点或时间戳重写。采用两个单调队列，摊销每样本常数时间。
5. 丢样 COUNTER_GAP、重复或回退 COUNTER_REPLAY_OR_RESTART、缺失或格式不符 INVALID_COUNTER、时间倒退 TIME_REGRESSION、单步超限 TIME_GAP、窗口超限 CLOCK_DRIFT 均清除学习和滤波状态，当拍返回原值。重启和计数回绕同样重置。接触期间不学习，只有下次确认无接触才恢复学习。未知状态旁路。无数据到来时仍需上游独立看门狗，不延长任何到期时间。

## 复核

在 alignment-RPZ 环境加载 python-overlay 和匹配的 integ_operator_web。准备同一目录内的 filter.json 及 wrench.jsonl。

```bash
python3 -B verification/servo/test_pump_clock.py -v
python3 -B verification/servo/replay.py --pump /path/to/one-arm-replay
```

6 项时钟测试和 13 项 fixed-p/2 隔离回归通过。双腕共 5000 帧离线回放逐帧保留计数、原值和源时间。两侧在约 0.498 秒首次识别，结束频率均为 40 Hz。现场确认的 5 秒开泵悬空窗口无时钟重置，与理想等间隔对照输出逐帧一致。录包未上传。该窗口用于确定时钟容差和复核结果，真实变频、不同采样链路与在线运行需另验。
