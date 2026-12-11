# 力控

三代机力控代码、接口和版本资料集中维护于此。

| 分类 | 模块 | 代码与更新记录 |
| --- | --- | --- |
| 传感器与净力 | 双臂 LA77 净力节点。同步读取六维力和关节反馈，按臂补偿工具重力、管理零偏并发布 ROS 2 净力。 | [源码与接入](la77-dual-net-wrench/) · [更新记录](la77-dual-net-wrench/CHANGELOG.md) · [最新工程版](https://github.com/SevenovaHangzhou/force-control/releases/tag/la77-v0.2.0) |
| 贴合与运控接入 | RPZ 执行流。包含箱体贴合、RPZ 接口、运行配置和双臂联调资料。 | [源码与接入](rpz/) · [更新记录](rpz/CHANGELOG.md) · [r2.3 发布](https://github.com/SevenovaHangzhou/force-control/releases/tag/rpz-2.0-r2.3) · [r2.4.1-field 候选](rpz/docs/versions/r2.4.1-field.md) |

## 版本和后续归档

[全部发布与下载](https://github.com/SevenovaHangzhou/force-control/releases)按标签区分模块。RPZ 保留 `rpz-*` 标签，LA77 使用 `la77-v*` 标签。

后续力控模块直接在本库建立模块目录，维护各自的 README、CHANGELOG 和接入资料，并在此首页登记。各模块发布使用独立的标签前缀。

原项目的提交历史可追溯至 [RPZ 历史](https://github.com/SevenovaHangzhou/force-control/tree/archive/rpz/main) 和 [LA77 历史](https://github.com/SevenovaHangzhou/force-control/tree/archive/la77/main)。RPZ 的 [去皮与贴合稳定性分支](https://github.com/SevenovaHangzhou/force-control/tree/archive/rpz/codex/rpz-tare-seat-stability) 已单独保存。
