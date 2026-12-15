# 版本记录

## 2026-12-14 · [r6 双 A10 融合版](r6/)

复用 Runtime-LOG 同步采样与原生计算，绑定双 A10 物理模型、每臂会话零偏和现场 URDF。实测双腕各约 500 Hz。r6 是现场版本名，代码包沿用 0.1.3 元数据。历史 C++ 工程版继续保留。

| 标签 | 主要变化 | 单版本文档 |
| --- | --- | --- |
| [v0.2.0](https://github.com/SevenovaHangzhou/force-control/tree/la77-v0.2.0) | 双臂在线零偏管理，90 分钟有效期，按臂申请重取 | [v0.2.0](docs/versions/v0.2.0.md) |
| [v0.1.0](https://github.com/SevenovaHangzhou/force-control/tree/la77-v0.1.0) | 导入现有 C++ 双臂净力实现作为差异基线 | [v0.1.0](docs/versions/v0.1.0.md) |

[查看两版源码差异](https://github.com/SevenovaHangzhou/force-control/compare/la77-v0.1.0...la77-v0.2.0)
