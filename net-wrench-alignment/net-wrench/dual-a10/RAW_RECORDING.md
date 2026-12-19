# 笛卡尔运动期间录制双腕原始六维力

记录器 `/la77_cartesian_raw_recorder` 只读取运控节点 `/alfa_curobo_motion` 的布尔参数 `end_Cartesian_motion_is_running` 和本机 Runtime-LOG。一次 `true → false` 区间生成一份双臂记录。开关在多段运动间保持 true 时，这些运动属于同一份记录。

## 现场查看

在工控机部署目录执行。查看日志不会触发录制，退出 `tail` 后后台录制器继续运行。

```bash
tail -f recordings/recorder.log
```

- `Motion parameter connected` 表示已成功读取参数。空闲时不写样本。
- `RECORD` 表示新段开始，日志中会给出本段目录。
- `END` 表示完成本段，日志列出各侧帧数、共享内存缺口数和结束原因。记录器继续等待下一次参数变为 true。

## 每段文件

目录为 `recordings/cartesian-<开始时间纳秒>-<唯一后缀>/`。等 `summary.json` 生成后再分析。

| 文件 | 内容 |
|---|---|
| `left.csv`、`right.csv` | 各腕独立采样，按各自计数去重。保留 `rt_seq`、`source_time_ns`、`sample_counter_raw`、`status_code_raw`、六路原始计数和六轴换算值 |
| `summary.json` | 开关边界、触发来源、结束原因、各侧帧数和实际频率、最大相邻间隔、状态异常、非有限值和环形缓冲缺口 |

双 A10 的 `channel_1_raw` 至 `channel_6_raw` 依次除以 10000，得到传感器坐标系下的 `Fx_N, Fy_N, Fz_N, Tx_Nm, Ty_Nm, Tz_Nm`。未滤波、未去零偏、未扣重力。两腕通常各约 500 Hz，按 `source_time_ns` 对齐，不能假定左右 CSV 行号一一对应。用 64 位整数读取 Unix 纳秒时间戳。

优先使用参数事件时间戳，回读环形缓冲中自开始时刻起的样本，并暂存最近 350 ms 以处理落后的停止事件。每 100 ms 读一次参数兜底。运动中途启动或漏收事件时，`start_origin=poll` 表示只能从观察到 true 时开始。参数失联会结束当前段。若 `end_reason` 并非 `parameter_event`、`history_covers_start=false`、`late_stop=true`、`ring_gaps>0`，或某侧无样本、状态报错，应先核对该段完整性。运动记录范围取决于运控参数的切换时刻。

## 启动和结束监听

仅在记录器未运行时启动。使用普通用户分区写盘，避开净力和贴合节点的 CPU27。依赖当前部署目录里的 `.work/install/setup.bash`。不需要启动净力服务或判断节点。

```bash
mkdir -p recordings
nohup setsid bash "$PWD/start-record-raw.sh" >> recordings/recorder.log 2>&1 </dev/null &
```

同一输出目录只允许一个记录进程。以下命令只在 PID 和命令行均匹配时结束此记录器。结束后如有未完成的分段，将尽量保存并标记 `shutdown`。该进程不随开机自启。

```bash
pid=$(cat recordings/.recorder.lock)
if [ -n "$pid" ] && tr '\0' '\n' < "/proc/$pid/cmdline" | grep -Fxq "$PWD/tools/record_cartesian_raw.py"; then
  kill -TERM "$pid"
fi
```

本地复测使用 [净力服务复测环境](STREAMING.md#本地复测) 的回环域 199，执行 `python3 tests/test_cartesian_raw.py`。测试只操作模拟节点和临时目录中的合成共享内存。
