# 力控

三代机力控代码、接口和版本资料集中维护于此。

真空控制边界见 [真空泵阀控制边界](net-wrench-alignment/docs/vacuum-control-boundary.md)。RPZ 发布贴合状态并接收运控的逐侧开阀通知，不提供开泵、开阀服务，也不新增泵阀权限。

[固定 P 分段带载回程架构图与代码](net-wrench-alignment/alignment-RPZ/docs/return-to-p.md) · [运控 ROS 2 接口](net-wrench-alignment/运控与RPZ导纳_ROS2接口对接说明.md) · [版本差异与验证](net-wrench-alignment/alignment-RPZ/docs/versions/fixed-p-2.md)

## 按模块查找

联调和交付请先查 `main` 的集成版本及对应验证记录。查看在研改动时，点击开发分支即可进入对应模块目录。

| 模块与职责 | 集成版本（main） | 开发分支 | 版本与验证记录 |
| --- | --- | --- | --- |
| 净力节点与导纳贴合 | [架构与源码地图](net-wrench-alignment/) · [双臂净力](net-wrench-alignment/net-wrench/dual-a10/) · [RPZ 贴合](net-wrench-alignment/alignment-RPZ/) | [codex/net-wrench-alignment](https://github.com/SevenovaHangzhou/force-control/tree/codex/net-wrench-alignment/net-wrench-alignment) | [接口与验收](net-wrench-alignment/README.md#compatibility) |
| 末端笛卡尔导纳 · 由净力和净力矩计算末端位姿修正量 | [v0.1.0 影子节点](https://github.com/SevenovaHangzhou/force-control/tree/main/cartesian-admittance) | [codex/cartesian-admittance](https://github.com/SevenovaHangzhou/force-control/tree/codex/cartesian-admittance/cartesian-admittance) | [验证与仿真](cartesian-admittance/CHANGELOG.md) |
| 关节空间导纳 · 连杆接触估计、关节柔顺与仿真 | [融合候选与 T37](https://github.com/SevenovaHangzhou/force-control/tree/main/joint-space-admittance) | [codex/joint-admittance](https://github.com/SevenovaHangzhou/force-control/tree/codex/joint-admittance/joint-space-admittance) | [更新记录](joint-space-admittance/CHANGELOG.md) · [只读测试台 v0.5](joint-space-admittance/testbench/) |

净力和贴合在同一分支维护。通用六维导纳和关节空间导纳分别保留独立入口。日常改动提交到对应模块分支，同步更新该模块的变更记录。验证后合入 `main`，跨模块接口变更需注明受影响的节点和兼容版本。具体上机条件以各模块的验证记录为准。

## 共享净力输入

双臂 A10 净力节点独立运行。导纳贴合、自由拖动、碰撞检测与关节柔顺分别订阅所需信号，接入进度见[架构图](net-wrench-alignment/)。[RPZ 箱面贴合项目](net-wrench-alignment/alignment-RPZ/)保留历史实现和验证记录。

## 版本

[全部发布与下载](https://github.com/SevenovaHangzhou/force-control/releases)按标签区分模块。RPZ 保留 `rpz-*` 标签，LA77 使用 `la77-v*` 标签，关节空间导纳使用 `joint-admittance-*` 标签。

后续力控模块直接在本库建立模块目录，维护各自的 README、CHANGELOG 和接入资料，并在此首页登记。各模块发布使用独立的标签前缀。

原项目的提交历史可追溯至 [RPZ 历史](https://github.com/SevenovaHangzhou/force-control/tree/archive/rpz/main) 和 [LA77 历史](https://github.com/SevenovaHangzhou/force-control/tree/archive/la77/main)。RPZ 的 [去皮与贴合稳定性分支](https://github.com/SevenovaHangzhou/force-control/tree/archive/rpz/codex/rpz-tare-seat-stability) 已单独保存。

## 独立末端笛卡尔移动

末端笛卡尔工具位于 [Cartesian Motion Node](Cartesian%20Motion%20Node/) 和 [web_tool](web_tool/)。ROS 2 节点负责 Mink、双臂碰撞与自碰撞约束、15 轴 Rolling 连续窗口和官方 RollingSender。网页只通过 Yomk Web Gateway 转发受控 ROS Action，不直接连接 DDS。

[Rolling 发布权切换工具](cartesian-admittance/rolling_control_switch/)供现场人员在 Motion 与独立笛卡尔服务之间交接唯一发布权。实际切换会中断来源服务，请先核对现场配置并进行只读预演。

当前实现保存在 [codex/cartesian-motion](https://github.com/SevenovaHangzhou/force-control/tree/codex/cartesian-motion)。它不修改 `main` 或 `master`，也不在启动时切换控制器、使能或复位。
