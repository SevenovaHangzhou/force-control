# 力控

三代机力控代码、接口与版本资料入口。

| 分类 | 模块 | 职责 | 代码与版本 |
| --- | --- | --- | --- |
| 传感器与净力 | 双臂 LA77 净力节点 | 同步读取六维力和关节反馈，计算工具重力补偿，按臂管理零偏并向 ROS 2 发布净力 | [仓库](https://github.com/SevenovaHangzhou/la77-dual-net-wrench) · [更新记录](https://github.com/SevenovaHangzhou/la77-dual-net-wrench/blob/main/CHANGELOG.md) · [版本发布](https://github.com/SevenovaHangzhou/la77-dual-net-wrench/releases) |
| 贴合与运控接入 | RPZ 执行流 | 查看箱体贴合流程、RPZ 接口、运行配置和双臂联调资料 | [仓库](https://github.com/SevenovaHangzhou/RPZ-) · [更新记录](https://github.com/SevenovaHangzhou/RPZ-/blob/main/CHANGELOG.md) · [版本发布](https://github.com/SevenovaHangzhou/RPZ-/releases) |

## 联调入口

| 需要核对 | 先看 |
| --- | --- |
| 净力话题、坐标系、零偏有效性和标定档案 | [LA77 v0.2.0 接口与验证](https://github.com/SevenovaHangzhou/la77-dual-net-wrench/blob/main/docs/versions/v0.2.0.md) |
| RPZ 测试、运行与运控接入 | [RPZ 仓库说明](https://github.com/SevenovaHangzhou/RPZ-/blob/main/README.md) |

[按 `force-control` 主题查看本组织仓库](https://github.com/search?q=org%3ASevenovaHangzhou+topic%3Aforce-control&type=repositories)
