# 真空泵阀控制边界

力控仓库只负责净力、贴合判据、状态通知和吸附结果等待。它不新增真空泵或电磁阀的控制权限，也不直接调用真空泵启停服务。

- 运控发布逐侧 `notify_valve_open` 业务通知，RPZ 接收并在符合本轮贴稳与保持条件时登记等待
- 允许订阅外部吸附确认、失吸和压力状态
- 泵阀动作和物理回读由既有运控或电控链负责

`notify_valve_open` 只是登记等待状态的通知，不是开阀命令，更不是开泵命令。禁止在力控代码中新增 `/rt/vacuum/pump/set_enabled`、`/rt/vacuum/left_valve/set_enabled`、`/rt/vacuum/right_valve/set_enabled` 或同类服务。

录包可以记录压力、泵阀状态和任务编号，但不得改变输出。没有外部吸附确认时，力控不得伪造 `SUCTION_CONFIRMED`。
