# 力控

三代机力控代码、接口和版本资料集中维护于此。

## 按模块查找

联调和交付请先查 `main` 的集成版本及对应验证记录。查看在研改动时，点击开发分支即可进入对应模块目录。

| 模块与职责 | 集成版本（main） | 开发分支 | 版本与验证记录 |
| --- | --- | --- | --- |
| 双臂 LA77 净力 · 同步采样、重力补偿、零偏管理和 ROS 2 发布 | [r6 双 A10](https://github.com/SevenovaHangzhou/force-control/tree/main/la77-dual-net-wrench/r6) | [codex/la77-net-wrench](https://github.com/SevenovaHangzhou/force-control/tree/codex/la77-net-wrench/la77-dual-net-wrench/r6) | [标定与更新](la77-dual-net-wrench/CHANGELOG.md) · [工程版 v0.2.0](https://github.com/SevenovaHangzhou/force-control/releases/tag/la77-v0.2.0) |
| 末端笛卡尔导纳 · 由净力和净力矩计算末端位姿修正量 | [v0.1.0 影子节点](https://github.com/SevenovaHangzhou/force-control/tree/main/cartesian-admittance) | [codex/cartesian-admittance](https://github.com/SevenovaHangzhou/force-control/tree/codex/cartesian-admittance/cartesian-admittance) | [验证与仿真](cartesian-admittance/CHANGELOG.md) |
| 关节空间导纳 · 连杆接触估计、关节柔顺与仿真 | [融合候选与 T37](https://github.com/SevenovaHangzhou/force-control/tree/main/joint-space-admittance) | [codex/joint-admittance](https://github.com/SevenovaHangzhou/force-control/tree/codex/joint-admittance/joint-space-admittance) | [更新记录](joint-space-admittance/CHANGELOG.md) · [只读测试台 v0.5](joint-space-admittance/testbench/) |
| RPZ 贴合 · 箱体贴合流程、运控接口与双臂联调 | [源码与接入](https://github.com/SevenovaHangzhou/force-control/tree/main/rpz) | [codex/rpz](https://github.com/SevenovaHangzhou/force-control/tree/codex/rpz/rpz) | [更新记录](rpz/CHANGELOG.md) · [r2.4 发布](https://github.com/SevenovaHangzhou/force-control/releases/tag/rpz-2.0-r2.4) · [版本说明](rpz/docs/versions/r2.4.md) |

各开发分支从同一份完整仓库起步。日常改动提交到对应模块分支，同步更新该模块的变更记录。验证后合入 `main`，跨模块接口变更需注明受影响的节点和兼容版本。具体上机条件以各模块的验证记录为准。

## 版本和后续归档

[全部发布与下载](https://github.com/SevenovaHangzhou/force-control/releases)按标签区分模块。RPZ 保留 `rpz-*` 标签，LA77 使用 `la77-v*` 标签，关节空间导纳使用 `joint-admittance-*` 标签。

后续力控模块直接在本库建立模块目录，维护各自的 README、CHANGELOG 和接入资料，并在此首页登记。各模块发布使用独立的标签前缀。

原项目的提交历史可追溯至 [RPZ 历史](https://github.com/SevenovaHangzhou/force-control/tree/archive/rpz/main) 和 [LA77 历史](https://github.com/SevenovaHangzhou/force-control/tree/archive/la77/main)。RPZ 的 [去皮与贴合稳定性分支](https://github.com/SevenovaHangzhou/force-control/tree/archive/rpz/codex/rpz-tare-seat-stability) 已单独保存。
