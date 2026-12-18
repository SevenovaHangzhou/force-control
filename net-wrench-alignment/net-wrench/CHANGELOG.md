# 版本记录

## 2026-12-18 · [双腕 500 Hz 独立 C++ 净力节点](dual-a10/CPP500.md)

默认使用 rclcpp 采集、计算和发布，支持 Profile、短窗、ABCD 与可选陷波。ABCD 仅供观测。升级前请将直接订阅的客户端迁移到[按需租约接口](dual-a10/STREAMING.md)，无有效租约时节点停采。保留 Python 对照入口。

本地双腕回放和隔离 ROS 2 测试通过。工控机 CPU27 和实机降噪效果待测。现场数据、标定和冻结模型由本地提供。

## 2026-12-18 · [240 姿态重力辨识一键入口](gravity-240/)

保存 onekey240-direct-v1。现场单次确认后，启动或复用专用笛卡尔服务，单段移入、复核到位、录制双腕数据并分析。独立规划模块取消绝对目标的 100 mm 距离限制，相对点动维持原边界。保存起点的单段移入与后续 255 段路径通过离线验算。9 项流程测试通过，新版未执行真机运动验收。

## 2026-12-15 · 双 A10 共享净力接口（开发版）

按侧发现独立 r6，检查会话、标定、来源和覆盖。下游只校验预接触稳定性，不再重复扣零。已执行本地离线检查，未做 ROS 2 实机验收。[接口与边界](../README.md#compatibility)

## 2026-12-15 · CPU27 热路径优化

原 r6 移至 [dual-a10](dual-a10/)。减少小批量采集和关节整理开销，保留逐行校验和独立计数去重。诊断新增进程 CPU、采集最大耗时和一次最多读取行数。[离线验证](../../cartesian-admittance/verification/cpu27.md)

## 2026-12-14 · [r6 双 A10 融合版](dual-a10/)

复用 Runtime-LOG 同步采样与原生计算，绑定双 A10 物理模型、每臂会话零偏和现场 URDF。实测双腕各约 500 Hz。r6 是现场版本名，代码包沿用 0.1.3 元数据。历史 C++ 工程版继续保留。

| 标签 | 主要变化 | 单版本文档 |
| --- | --- | --- |
| [v0.2.0](https://github.com/SevenovaHangzhou/force-control/tree/la77-v0.2.0) | 双臂在线零偏管理，90 分钟有效期，按臂申请重取 | [v0.2.0](docs/versions/v0.2.0.md) |
| [v0.1.0](https://github.com/SevenovaHangzhou/force-control/tree/la77-v0.1.0) | 导入现有 C++ 双臂净力实现作为差异基线 | [v0.1.0](docs/versions/v0.1.0.md) |

[查看两版源码差异](https://github.com/SevenovaHangzhou/force-control/compare/la77-v0.1.0...la77-v0.2.0)
