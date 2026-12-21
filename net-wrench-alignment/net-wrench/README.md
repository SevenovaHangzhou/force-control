# 双臂 LA77 净力节点

[双 A10 内置 Q8 多频陷波](dual-a10/Q8.md) · [C++ 核心](dual-a10/src/la77_net_wrench/native/q8.hpp) · [离线回归](dual-a10/tests/test_q8.cpp)

[双十吸嘴 240 姿态重力辨识与录制](gravity-240/) · [现场操作](gravity-240/onekey240/)

[返回净力与贴合全程源码地图](../README.md) · [查看接入差异](../README.md#compatibility)

**双 A10 实测融合版**　[r6 代码与运行说明](dual-a10/) · [版本记录](CHANGELOG.md)。下方为历史工程版本。

ROS 2 C++ 节点按臂读取同步六维力和关节反馈，输出传感器坐标系下扣除工具重力与会话零偏后的有符号三轴力、三轴力矩。左右臂分别维护零偏、采样许可和记录。

| 版本 | 优化方向 | 详情 |
| --- | --- | --- |
| v0.2.0 | 90 分钟零偏管理、许可重取、跳变拒绝和有效性诊断 | [改动、接口与验证](docs/versions/v0.2.0.md) |
| v0.1.0 | 双臂同步反馈、质量质心补偿、按臂会话零偏 | [基线来源与测量背景](docs/versions/v0.1.0.md) |

[版本记录](CHANGELOG.md) · [双臂标定档案](profiles/README.md) · [ROS 2 源码](integ_wrench_compensation/)

## 历史 C++ 版本数据链（v0.2.0）

```mermaid
flowchart LR
  A[运行域 RT 反馈快照] --> B[Runtime-LOG 共享内存只读桥]
  B --> C[按臂校验源时间、计数和关节状态]
  C --> D[按姿态计算工具重力与重力矩]
  D --> E[扣除本侧会话零偏]
  E --> F[有效净力 WrenchStamped]
  E --> G[诊断含代次、年龄和观测值]
  H[运控空载许可] --> I[静止检查与重取]
  C --> I
  I --> E
```

## 历史 C++ 版本构建与运行资源

在 ROS 2 工作区的 `src` 中放入本仓库，加载团队的运行域与消息包环境，再在工作区根目录构建。

```bash
colcon build --packages-select integ_wrench_compensation
source install/setup.bash
```

部署目录按 [双臂标定档案](profiles/README.md) 放置实际运行模型。双臂启动示例中的 `REPO_ROOT` 指本模块目录 `net-wrench-alignment/net-wrench/`，`LA77_PROFILES` 指准备好的部署资源目录，`LA77_READINESS_NAME` 取当前运行域发布的名称。

```bash
ros2 launch integ_wrench_compensation dual_trial.launch.py \
  handoff_root:="$REPO_ROOT" profiles:="$LA77_PROFILES" \
  readiness_name:="$LA77_READINESS_NAME"
```

默认输出 `/la77_dual/retest/{side}/channels/{side}/external_wrench`，消息类型为 `geometry_msgs/msg/WrenchStamped`。同侧 `/la77_dual/retest/{side}/diagnostics` 提供有效性及标定标识。正式接入使用本侧新鲜有效的输出，并按 [v0.2.0 接口](docs/versions/v0.2.0.md) 处理数据中断、有效期和零偏代次。
