# 2026-12-26 · Rolling 发布权交接

收录 [Motion 与笛卡尔服务切换工具](rolling_control_switch/)、脱敏配置模板及无硬件测试。
保留 12 月 22 日脚本行为，现场配置与审计日志不入库。未执行实机服务切换。

# 2026-12-15 · CPU27 离线优化

简化三维积分、复用每臂预测消息、限制诊断缓存容量并报告 CPU。与 [双 A10 净力](../net-wrench-alignment/net-wrench/dual-a10/) 联合做了 [20,000 对样本复测](verification/cpu27.md)，未接管实机运动。

# v0.1.0 · 2026-12-14

双臂独立的 [ROS 2 节点](la77_cartesian_shadow/node.py) 和 [六维核心](la77_cartesian_shadow/core.py)。r6 净力经工具系转换、20 Hz 低通、连续矢量死区、质量阻尼弹簧积分，生成相对于参考位姿的修正量。仅发布影子话题，不能直接驱动机械臂。

## 结果与边界

| 场景 | 记录 |
|---|---|
| 本地算法 | 43 项单测。500 Hz 合成输入 12 N 持续 1 秒，预测峰值 13.036 mm |
| ROS 2 隔离域 | 合成数据验证双侧激活、冻结、退出、复位、卸力回位和断流锁定 |
| 生产域 | 仅待命。120 秒接收年龄最大值左 5.49 ms、右 6.42 ms，未发生真实拖动。参考位未包含在拟合锚点内 |
| [独立软件闭环](verification/summary.json) | 120 秒左右各 59,999 帧。源至目标最大值左 4.59、右 4.51 ms。虚拟反馈最大 6.55 ms。未含真机机械响应 |
| [MuJoCo](simulation/results.json) | 34 组，正常平移峰值 13.03 至 13.12 mm，旋转峰值 2.575 至 2.628°。另测冻结、断流、超力和伺服假设 |

![左臂仿真位移和速度](simulation/response.png)

## 复核

模块目录中执行 python -B -m unittest 和 python -B replay.py。verification 保存测量脚本。measured.py 是影子进程的替代测量入口，不能与原节点重名同时启动。ros_test.py 仅用于隔离测试，使用模拟诊断，需独立 ROS 域。loop_test.py 需要 r6 环境和 LA77_A10_DIR，参数为秒数，使用真实采样节拍和虚拟执行器。现场工具均须通过 CPU27 入口运行。stats.py 和 verify_loop.py 需要本地原始记录。

MuJoCo 4.0.0、NumPy、SciPy、Matplotlib。使用本地 URDF 和 11 月 27 日总装网格，在 simulation 目录依次运行以下命令。

```bash
python build.py --model /path/to/model.urdf --meshes /path/to/meshes
python run.py
python review.py
```

仿真采用名义惯量、理想净力和假设伺服。按 40 ms 间隔抽查部分连杆距离，未覆盖所有障碍或实现实机制动验证。下一步仍需真实执行适配、独占交权、闭环时延和实机验收。
