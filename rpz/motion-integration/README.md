# 运控侧 RPZ 候选移植

`rpz-stability-motion-dba3589a.patch` 面向 12 月 10 日现场版本 dba3589a 的 `deployment/`。补丁覆盖 `force_contact.py`、`rpz_stability.py`、`force_control.json`、`admittance_exec.py`、`executor_process.py` 和 `node.py`。从对应工作区进行 `git apply --check` 后应用。

本补丁在两侧启用 0.2 s 标准差滑窗，最长等待 2 s。逐轴阈值为 2.0 N 和 0.20 N·m，取首个合格窗口的均值。实机复测待完成。 [版本说明](../docs/versions/r2.4-field.md)

每侧每次去皮的六轴统计写入 `~/.local/state/la77-rpz-tare/`，文件名随 `tare_stats_file` 返回。 [统计字段和结局](../docs/versions/r2.4.1-field.md)

## 输入与诊断

| 输入 | 约定 |
| --- | --- |
| `/motion/force/{side}/wrench` | 当前补偿后的六维力，发布原始样本时间戳 |
| `/motion/force/{side}/cup_pose` | `PoseStamped`，`base_link` 下实际吸盘中心。与力样本同一时钟，最近配对差 ≤20 ms |
| `/motion/force/sensor_status` | 本侧 `bias_applied` 有效，供 5 N 空载判据使用 |
| `grasp_mode` | 每侧由目标传入。2 为顶吸 |

`motion_cup_pose.launch.py` 复用独立包的实际 TF 位姿发布器。左右传入对应的 r2 YAML。联调时确认已有 TF 的同名吸盘坐标只有一个发布者。顶吸估计取 `base_link` 的实测下降量，现场需确认该坐标的 +Z 向上。位姿缺失时去皮无合格窗口，运行中的顶吸刚度估计在缺少配对位姿时采用当轮已经使用的保守增益。

保持运控现有开阀和动作流接口。字段、录制话题及验证状态见 [候选记录](../docs/RPZ去皮与贴稳候选_20261210.md)。
