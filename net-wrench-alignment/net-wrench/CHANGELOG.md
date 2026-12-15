# 版本记录

## 未发布 · 双 A10 C++ 采集发布候选

增加只读 Runtime-LOG v1 消费、静态重力补偿、双臂净力发布及覆盖检查的 [C++ 入口](../native/README.md)。沿用既有标定和会话校验，Python 只在启动时准备模型。尚无 CPU27 实机测时。

## 未发布 · 采集时序

增加轮询间隔、超期、批次缺口和单侧净力发布年龄统计；补偿完成后再次检查采样时间。[分段测量](../alignment-RPZ/docs/timing.md)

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
