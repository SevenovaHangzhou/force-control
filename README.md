# 力控

三代机力控代码、接口和版本资料集中维护于此。

当前双臂力控入口　[r6 双 A10 净力](la77-dual-net-wrench/r6/) · [标定与版本记录](la77-dual-net-wrench/CHANGELOG.md)

末端笛卡尔导纳　[v0.1.0 影子节点](cartesian-admittance/) · [验证与仿真记录](cartesian-admittance/CHANGELOG.md)

| 分类 | 模块 | 代码与更新记录 |
| --- | --- | --- |
| 传感器与净力 | 双臂 LA77 净力节点。同步读取六维力和关节反馈，按臂补偿工具重力、管理零偏并发布 ROS 2 净力。 | [源码与接入](la77-dual-net-wrench/) · [更新记录](la77-dual-net-wrench/CHANGELOG.md) · [最新工程版](https://github.com/SevenovaHangzhou/force-control/releases/tag/la77-v0.2.0) |
| 贴合与运控接入 | RPZ 执行流。包含箱体贴合、RPZ 接口、运行配置和双臂联调资料。 | [源码与接入](rpz/) · [更新记录](rpz/CHANGELOG.md) · [r2.4 最新发布](https://github.com/SevenovaHangzhou/force-control/releases/tag/rpz-2.0-r2.4) · [版本说明](rpz/docs/versions/r2.4.md) |
| 关节柔顺与碰撞估计 | 关节空间导纳。包含左臂融合候选、T37 仿真、S0 实时侧评审材料和只读测试台。 | [源码与接入](joint-space-admittance/) · [版本记录](joint-space-admittance/CHANGELOG.md) · [测试台 v0.5](joint-space-admittance/testbench/) |

## 版本和后续归档

[全部发布与下载](https://github.com/SevenovaHangzhou/force-control/releases)按标签区分模块。RPZ 保留 `rpz-*` 标签，LA77 使用 `la77-v*` 标签，关节空间导纳使用 `joint-admittance-*` 标签。

后续力控模块直接在本库建立模块目录，维护各自的 README、CHANGELOG 和接入资料，并在此首页登记。各模块发布使用独立的标签前缀。

原项目的提交历史可追溯至 [RPZ 历史](https://github.com/SevenovaHangzhou/force-control/tree/archive/rpz/main) 和 [LA77 历史](https://github.com/SevenovaHangzhou/force-control/tree/archive/la77/main)。RPZ 的 [去皮与贴合稳定性分支](https://github.com/SevenovaHangzhou/force-control/tree/archive/rpz/codex/rpz-tare-seat-stability) 已单独保存。
