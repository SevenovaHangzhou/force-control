# LA77 双臂净力 r6 · 按需服务

[内置 Q8 多频陷波、驱动依赖与回放结果](Q8.md) · 兼容模式默认提供独立观察话题。可在启动时用 `q8_precompensate:=true` 将 Q8 移至补偿前，并通过主话题发布。构建前需加载提供 `rt_control_interfaces` 的驱动工作空间。

[CPU27 开机自启、状态查看与停用](CPU27_BOOT.md) · 可先于 Runtime-LOG 启动，换源后自动采零。

[笛卡尔运动自动分段录制双腕原始六维力](RAW_RECORDING.md) · 独立只读记录器，无需净力服务、零偏或贴合阈值。

[末端贴合判断节点](CONTACT.md) · [侧吸和顶吸阈值配置](contact.yaml) · [独立启动入口](start-contact.sh)

**独立进程 0.2.0**　[运行框图、租约接口、净力算法冷切换与复测步骤](STREAMING.md)。双 A10 默认入口先完成启动采零，再按租约开始采集，最后一份租约释放或过期后停采。

[修改 stream.json](stream.json) 的 `strategy` 保留 `D`、`profile` 和 `short_window`。生产默认使用 `D`。重启独立净力服务生效。见 [D 使用与验证](STREAMING.md#d)。

[独立节点的 C++ 实现和 500 Hz 测试](CPP500.md) 随 `build.sh` 构建，`start-a10.sh` 默认使用它。

运行包名 la77_net_wrench。下文介绍双 A10 的默认 D 模式。仅发布观测数据，无运动控制权。

[从净力到贴合的源码地图](../../README.md#source-map) · [导纳贴合接口](../../README.md#compatibility)

此目录为原 r6 的维护入口。双腕采集与补偿独立运行。箱面贴合使用 [RPZ](../../alignment-RPZ/README.md)，不要求启动 [六自由度手推预测](../../../cartesian-admittance/README.md)。

在此目录执行 `bash verify-cpu27.sh` 可用合成输入验证净力与手推预测、回放 20,000 对双臂样本。见 [CPU27 复测说明](../../../cartesian-admittance/verification/cpu27.md)。该脚本需要同库的手推预测包，不使用现场档案，不测试 RPZ。现场档案仍用 `verify.py` 单独检查。

## 计算与接口

从 Runtime-LOG 共享内存读取同步位置与两腕计数，按传感器样本计数去重。六轴原始值除以 10000，再扣除本会话零偏和工具载荷 [m g, (m c) × g]。g 在实时传感器系中计算。保留力和力矩方向，参考点为传感器原点。未补偿运动惯性。启用启动采零时，首次接入和换源后自动估计零偏，正常出流期间保持不变。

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

## 启动采零

CPU27 分区和运行模型就绪后即可运行 `bash start-a10.sh`，允许比 Runtime-LOG 先启动。首次接入、换源及采零重试时须保证双腕已预热、空载、静止、无接触，软管固定。默认读取本目录的 `a10/`，需要 `compensation.json`、`coverage.json`、`model.urdf`、`node.yaml` 和左右两份 `*-calibration.json`。装配与运行 URDF 必须匹配。

1. `profile` 启动时自动选择本域唯一有效的 Runtime-LOG。使用档案内的质量和质心，忽略上次开机的零偏和共享内存路径。不查询泵阀，不要求人工确认。
2. 双腕同步采集约 8 秒。前 5 秒按独立样本估计对应模型的偏置，间隔 1 秒，后 2 秒独立复核。每腕残余合力与合力矩峰值须分别满足本腕标定档案的 `limits.force_N`、`limits.torque_Nm`。稳定的外部接触可能被计入零偏，初始化期间须保持无接触。
3. 采零期间任一腕断流、运动、过噪或复核失败，本次结果作废。等待至少 2 秒后从头重试。模型和配置不匹配时禁止放行，按错误日志排查配置。
4. 看到 `waiting for leases` 或诊断 `startup_state=READY` 即可申请。零偏只在内存中生效，客户端释放和重新申请都保留该值。同一写入进程的短时断流保留零偏，换源后重新采零。源异常会撤销租约，客户应重新申请。贴合判断节点已具备重试逻辑。下游时效和资格校验不变。

### 查看当前状态

在相同 ROS 域执行 `ros2 topic echo --once /la77_net_wrench/diagnostics`。检查 `startup_state`、`startup_detail`、`zero_sessions` 和 `active_leases`。

| 状态 | 含义 |
|---|---|
| `WAIT_RUNTIME_LOG` | 等待唯一、可用且数据新鲜的 Runtime-LOG。每 0.5 秒复查 |
| `ZEROING` | 后台进行 5 + 1 + 2 秒采集及复核，暂不开放申请 |
| `ZERO_RETRY` | 当前结果未通过，等待重新采集 |
| `READY` | 可以申请净力。无租约时显示 `IDLE`，不会持续发布净力 |

直接启动裸节点或 `dual.launch.py` 时默认 `startup_zero=false`，回放和固定档案行为不变。`start-a10.sh` 在 `D` 下自动传入 true，启动采零结果用于三轴力空载参考。

## 验证边界

12 月 13 日拟合的质量左 3.00885 kg、右 2.98821 kg。12 月 14 日重采后 5 秒独立同姿态合力 RMS 左 0.660 N、右 0.416 N，各约 500 Hz。当前参考位未进入十个拟合锚点。长期漂移、运动中精度及真机导纳闭环仍待验证。
