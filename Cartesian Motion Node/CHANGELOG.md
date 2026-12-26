# 末端笛卡尔移动变更记录

## 2026-12-26

- 从独立工具迁移到 force-control 的 `codex/cartesian-motion` 分支。
- ROS 2 节点放入 `Cartesian Motion Node`，网页和网关放入 `web_tool`。
- 对齐当前 15 轴 Rolling 参数，使用逐轴 `position_margins`、`stop_deceleration` 和 `stop_jerk`。
- 网页为左右 TCP 分别绘制亮光轨迹。
- 增加只读 `/cartesian_motion/reach` 服务，TCP XYZ 限幅在运动停止后刷新。
- 增加 `MoveDualCartesian` 双线程规划入口，统一合并 15 轴 Rolling 窗口并复核双臂碰撞。
- 节点和网页启动脚本统一通过 `taskset` 绑定 CPU 27，CPU 不可用时拒绝启动。
- 本地离线规划测试 86 项通过，ROS Action 测试 2 项通过，网页控制权互斥通过。
- 未部署工控机，未进行实机运动验收。
