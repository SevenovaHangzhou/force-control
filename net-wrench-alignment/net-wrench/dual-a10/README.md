# LA77 双臂净力 r6 · 按需服务

**独立进程 0.2.0**　[运行框图、租约接口、净力算法冷切换与复测步骤](STREAMING.md)。首次申请开始采集，最后一份租约释放或过期后停采。旧订阅者需增加租约客户端。

[修改 stream.json](stream.json) 的 `strategy` 可选 `profile`、`short_window`、`A`、`B`、`C`、`D`。重启独立净力服务生效。见 [ABCD 使用与验证](STREAMING.md#abcd)。

[独立节点的 C++ 实现和 500 Hz 测试](CPP500.md) 随 `build.sh` 构建，`start-a10.sh` 默认使用它。

运行包名 la77_net_wrench。下文介绍双 A10 的默认 profile 模式。仅发布观测数据，无运动控制权。

[从净力到贴合的源码地图](../../README.md#source-map) · [导纳贴合接口](../../README.md#compatibility)

此目录为原 r6 的维护入口。双腕采集与补偿独立运行。箱面贴合使用 [RPZ](../../alignment/README.md)，不要求启动 [六自由度手推预测](../../../cartesian-admittance/README.md)。

在此目录执行 `bash verify-cpu27.sh` 可用合成输入验证净力与手推预测、回放 20,000 对双臂样本。见 [CPU27 复测说明](../../../cartesian-admittance/verification/cpu27.md)。该脚本需要同库的手推预测包，不使用现场档案，不测试 RPZ。现场档案仍用 `verify.py` 单独检查。

## 计算与接口

从 Runtime-LOG 共享内存读取同步位置与两腕计数，按传感器样本计数去重。六轴原始值除以 10000，再扣除本会话零偏和工具载荷 [m g, (m c) × g]。g 在实时传感器系中计算。保留力和力矩方向，参考点为传感器原点。未补偿运动惯性，未自动更新零偏。

- [共享内存读取](src/la77_net_wrench/native/source.cpp) · [补偿与陷波](src/la77_net_wrench/native/pipeline.cpp) · [ROS 2 发布与租约](src/la77_net_wrench/native/node.cpp) · [模型校验](src/la77_net_wrench/la77_net_wrench/prepare_cpp.py)
- /la77_net_wrench/{left,right}/external_wrench 使用 geometry_msgs/WrenchStamped，BEST_EFFORT，深度 8。参考系分别为 left_ft_sensor_link、right_ft_sensor_link，单位 N、N·m。
- 检查同侧 source_valid、coverage_supported、时间戳及 /la77_net_wrench/diagnostics。覆盖标记表示接近拟合锚点，不能代表全部精度。两侧时效独立处理。下游不得重复扣除重力。

## 使用本地现场包

Linux x86_64，ROS 2 Humble、Python 3.10、NumPy、PyYAML、colcon、C++17、Python 开发头文件。使用与本机匹配的 A10 目录。公开源码不携带实际 URDF、会话零偏、现场录包或二进制文件。仅可使用本机有效的会话。脚本会拒绝覆盖已有目录。

```bash
python3 import_profile.py /path/to/local/a10
python3 -B verify.py
source /opt/ros/humble/setup.bash
LA77_BUILD_ROOT="$PWD/.work" bash build.sh
```

本机运行依赖 CPU27 入口和 Runtime-LOG。确认装配、标定、启动标识、数据源、会话时效和唯一发布者后，在此目录用 bash start-a10.sh 启动。启动脚本检查 boot_id 和共享内存来源，90 分钟时效由消费端另行检查。默认域 77。重启运行域或更换工具后须按约定重采零偏。预热、静止、空载无接触时按原始值减理论重力取均值，整轮固定并用独立数据复核。tools/prepare_a10.py 用于已有现场数据目录的离线导出，依赖原拟合报告、采集清单与原始窗口。

## 验证边界

12 月 13 日拟合的质量左 3.00885 kg、右 2.98821 kg。12 月 14 日重采后 5 秒独立同姿态合力 RMS 左 0.660 N、右 0.416 N，各约 500 Hz。当前参考位未进入十个拟合锚点。长期漂移、运动中精度及真机导纳闭环仍待验证。
