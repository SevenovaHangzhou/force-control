# 力控

三代机力控代码、接口和版本资料集中维护于此。

## 按模块查找

联调和交付请先查 `main` 的集成版本及对应验证记录。查看在研改动时，点击开发分支即可进入对应模块目录。

| 模块与职责 | 集成版本（main） | 开发分支 | 版本与验证记录 |
| --- | --- | --- | --- |
| LA77 净力与 RPZ 导纳贴合 · 从双腕采样到贴稳、停稳和交权 | [全程源码地图与流程图](https://github.com/SevenovaHangzhou/force-control/tree/main/la77-rpz) · [净力 r6](la77-rpz/la77-dual-net-wrench/r6/) · [贴合 r2.4](la77-rpz/rpz/) | [codex/la77-rpz](https://github.com/SevenovaHangzhou/force-control/tree/codex/la77-rpz/la77-rpz) | [净力记录](la77-rpz/la77-dual-net-wrench/CHANGELOG.md) · [贴合记录](la77-rpz/rpz/CHANGELOG.md) |
| 末端笛卡尔导纳 · 由净力和净力矩计算末端位姿修正量 | [v0.1.0 影子节点](https://github.com/SevenovaHangzhou/force-control/tree/main/cartesian-admittance) | [codex/cartesian-admittance](https://github.com/SevenovaHangzhou/force-control/tree/codex/cartesian-admittance/cartesian-admittance) | [验证与仿真](cartesian-admittance/CHANGELOG.md) |
| 关节空间导纳 · 连杆接触估计、关节柔顺与仿真 | [融合候选与 T37](https://github.com/SevenovaHangzhou/force-control/tree/main/joint-space-admittance) | [codex/joint-admittance](https://github.com/SevenovaHangzhou/force-control/tree/codex/joint-admittance/joint-space-admittance) | [更新记录](joint-space-admittance/CHANGELOG.md) · [只读测试台 v0.5](joint-space-admittance/testbench/) |

净力和贴合在同一分支维护。通用六维导纳和关节空间导纳分别保留独立入口。日常改动提交到对应模块分支，同步更新该模块的变更记录。验证后合入 `main`，跨模块接口变更需注明受影响的节点和兼容版本。具体上机条件以各模块的验证记录为准。

## 目录迁移与版本

2026-12-15 起，原顶层的两个目录统一移入 [la77-rpz](la77-rpz/)。净力仍可独立供其他节点订阅。**r6 与 RPZ r2.4 尚需适配话题、启动检查和右臂 A10 模型**，请先读 [接入差异](la77-rpz/README.md#compatibility)。旧开发分支 [净力](https://github.com/SevenovaHangzhou/force-control/tree/codex/la77-net-wrench/la77-dual-net-wrench/r6) 和 [RPZ](https://github.com/SevenovaHangzhou/force-control/tree/codex/rpz/rpz) 保留作迁移前快照。

[LA77 v0.2.0 工程版](https://github.com/SevenovaHangzhou/force-control/releases/tag/la77-v0.2.0) · [RPZ r2.4 发布](https://github.com/SevenovaHangzhou/force-control/releases/tag/rpz-2.0-r2.4) · [r2.4 版本说明](la77-rpz/rpz/docs/versions/r2.4.md)

[全部发布与下载](https://github.com/SevenovaHangzhou/force-control/releases)按标签区分模块。RPZ 保留 `rpz-*` 标签，LA77 使用 `la77-v*` 标签，关节空间导纳使用 `joint-admittance-*` 标签。

后续力控模块直接在本库建立模块目录，维护各自的 README、CHANGELOG 和接入资料，并在此首页登记。各模块发布使用独立的标签前缀。

原项目的提交历史可追溯至 [RPZ 历史](https://github.com/SevenovaHangzhou/force-control/tree/archive/rpz/main) 和 [LA77 历史](https://github.com/SevenovaHangzhou/force-control/tree/archive/la77/main)。RPZ 的 [去皮与贴合稳定性分支](https://github.com/SevenovaHangzhou/force-control/tree/archive/rpz/codex/rpz-tare-seat-stability) 已单独保存。
