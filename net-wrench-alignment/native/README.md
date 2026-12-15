# 双 A10 净力与 RPZ 的 C++ 入口

此入口可选。默认的分进程入口继续使用原 Python 净力发布器和桥。两种方式共用净力、RPZ 状态、输入开关和 CartesianSuggestion 契约，不要同时运行。没有新的 Rolling 发布者。

## 分工

- [prepare.py](prepare.py) 仅在启动时执行。复用 r6 的标定、覆盖范围、模型、boot_id、共享内存选择和分臂参数检查，读原始 A10 节点的 node.yaml。通过继承只读文件描述符及匿名内存文件传递配置，随后 exec C++ 进程。仅支持双 A10 physical、标准 20 档模板和现有常驻执行器。辅助原始值发布和 physical_rbf 继续用原入口。
- [ring.hpp](include/force_native/ring.hpp) 以只读方式映射 Runtime-LOG v1，每次轮询读取一次双腕同步记录，复制前后检查序列号。逐总线行校验，包含重复腕计数行。覆盖、时间回退、异常状态和积压超过 256 行时停止输出。90 分钟会话资格到期时锁定，不能沿用旧会话。
- [model.cpp](src/model.cpp) 在同一帧由七轴 FK 求法兰、传感器、吸盘和 TCP；共享当前雅可比。补偿为传感器原点处的静态重力、力矩及本会话零偏，不含运动惯性。按侧保留最近 256 个独立样本，按源时间取回，不插值或使用最近邻。
- [main.cpp](src/main.cpp) 用一个 C++ executor 运行净力节点、选中的 RPZ 生命周期节点和建议桥。净力和实测吸盘位姿在进程内传递并保留 ROS 话题。姿态由同帧实测关节生成，无需另起 actual_cup_pose 或重复订阅 1 kHz DynamicJointState。实际模型仍从 /robot_description 复核。ROS 话题仍可被外部观测，不承诺所有环节零拷贝。
- [bridge.cpp](src/bridge.cpp) 核对模式、轴向、会话、时效、保持和超限，计算下一步关节建议。默认关闭输入。下游仍独立做完整的 FK 和契约校验，之后仅对同一个不可变目标复用校验结论。时间、身份、会话、实际关节偏差和发包期限继续逐周期检查。
- 任务调度、Mink、Rolling 和[回 P](../alignment-RPZ/docs/return-to-p.md)继续使用既有执行器，不在此进程中写运动命令。计算、生命周期与 DDS 共用一个线程，诊断或去皮写盘仍可能影响采集。进程退出同时失去净力和贴合，外部消费者必须处理失联。

## 构建和复测

在 native 目录加载 ROS 2 Humble、现场对应的 admittance_trial_interfaces、robot_cartesian_interfaces 和原有笛卡尔 Python 依赖。需要 Eigen3、OpenSSL、yaml-cpp、C++17、NumPy、SciPy 和 PyYAML。保留同一检出目录下的 net-wrench 与 alignment-RPZ，旧二进制不能与本版打包混用。

```bash
export LA77_NATIVE_BUILD_ROOT=/tmp/la77-force-native-build
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
bash build.sh
source "$LA77_NATIVE_BUILD_ROOT/install/local_setup.bash"
ctest --test-dir "$LA77_NATIVE_BUILD_ROOT/build/integ_surface_alignment" --output-on-failure
python3 -B test/compare.py "$LA77_NATIVE_BUILD_ROOT/build/la77_force_native/force_probe" 1000
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=229 python3 -B test/ros_loop.py \
  "$LA77_NATIVE_BUILD_ROOT/install/la77_force_native/lib/la77_force_native/force_native"
```

隔离测试需同库 cartesian-admittance 中的模拟环工具，不能在业务域运行。程序只生成临时合成模型与数据；测试不启动 Rolling 或真实设备。

## 现场接入边界

先按 [A10 接入说明](../alignment-RPZ/运控接入接口.md) 生成 active-model，核对双腕零偏、模型、部署版本和 CPU27 入口。原 RPZ 常驻脚本继续从现场部署目录加载配置。新模式支持以下两种互斥入口：

1. 仅净力：在本目录用 `bash start-net.sh INSTALL A10_DIR RUNTIME_URDF ACTIVE_MODEL`。参数使用绝对路径，INSTALL 是上述 colcon 安装目录。运行时没有 RPZ 实例。仍需提供生成的 active-model 作为双臂几何与运动链校验输入。
2. 净力与贴合共进程：在已经同步更新的常驻脚本原参数之前增加 `--native NATIVE_DIR INSTALL A10_DIR RUNTIME_URDF`。NATIVE_DIR 为本目录绝对路径。需要回 P 时保留后续 `--return-to-p left|right|both POLICY.json`。脚本自行启动新进程、核对来源并配置生命周期，不能预先手动启动净力。须保证 NATIVE_DIR 相邻源码与现场执行器同版。旧的 --expect-no-box 和单次业务脚本不走新入口。

回退时先结束本轮并核对实际停稳、输出关闭及控制权交还，再退出共进程。按旧入口独立运行 r6，常驻脚本去掉 --native 及其四个参数。不得在同一会话中热切换。现场验证仍需比较[诊断和观测数据](../alignment-RPZ/docs/timing.md)，重点看整个分区 CPU、输入年龄、丢帧、窗口提前量以及真实回 P 确认。新入口的 process_cpu_pct 覆盖整个 C++ 进程，左右诊断中相同数值只计一次。

## 本地验证记录

同机合成模型，每侧 1,000 个关节/外力样本，左右分别有 2 和 0 个奇异姿态被两版一致拒绝。其余 1,998 个样本中，净力、目标位置、四元数夹角、关节位置、速度和力矩等数值差的各项最大值小于 5.2e-14。更改快照或过期会重新校验或拒绝。

| 单臂离线计算，µs，P50 / P99 | 左 | 右 |
|---|---:|---:|
| 原 Python project（已给净力，含内部复核） | 1217.694 / 1746.177 | 1190.942 / 1732.067 |
| C++ evaluate + project（含补偿及消息字段赋值） | 4.028 / 6.292 | 4.008 / 5.931 |
| 两次原完整校验 | 866.618 / 1259.673 | 851.374 / 1251.036 |
| 两次不可变快照复核 | 3.206 / 8.046 | 3.256 / 8.346 |

两个计算段边界不同；新的首次下游完整验证仍保留。以上数字不含实际采集等待、调度、ROS 传输、Mink 和执行延迟。隔离 ROS 域验证了完整启动、双臂净力、同步位姿、前探建议、输入开关及单腕故障使两侧失效。未部署工控机，未验证 CPU27 实际占用、真实吸附或闭环运动。
