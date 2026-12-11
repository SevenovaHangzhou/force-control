# 关节空间导纳版本记录

## 关节链

| 版本 | 变化 | 源码和验证 |
| --- | --- | --- |
| 2026-11-23 至 11-26 离线基础 | PDO 通道审计、逐轴证据、驱动侧与输出侧力矩区分，建立离线影子估计基础。 | [通道契约](fusion/candidate/fixtures/channel_contract_v3_pdo_verified.json) · [来源记录](fusion/candidate/fixtures/PROVENANCE.json) |
| v0.3.0 融合候选 | 按腕部传感器分段计算模型力矩，融合动量观测、LA77 残差、逐轴准入与分级响应。T37 发现块均值和块末位置错时引起动态假残差。 | [T37 历史报告与脚本](https://github.com/SevenovaHangzhou/force-control/tree/joint-admittance-candidate-v0.3.1/joint-space-admittance/sim-t37/v0.3.0) · 完整候选源码未确认 |
| v0.3.1 融合候选 | 观测器补偿 20 点块的 9.5 ms 平均滞后，力矩和 LA77 的时间对齐容差收至 2 ms。补充模型失配回归及 T37 仿真。 | [Git 标签](https://github.com/SevenovaHangzhou/force-control/tree/joint-admittance-candidate-v0.3.1/joint-space-admittance/fusion-v0.3.1) · [T37 仿真](sim-t37/) · [任务清单](fusion/05_任务清单与待定事项.md) |
| v0.3.2 任务卡基线 | 2026-12-08 任务卡引用此版。归档中的 S0 字段按任务卡和 v0.3.1 接口交叉核对。 | 原始包及其完整改动未确认 |
| S0 2026-12-08 至 12-09 | 20 点力矩块、120 000 点静止记录、左臂启动重采零偏候选和分析工具。真实 RT 源码审计定位到 ros2_control 状态接口和 controller 更新周期。 | [Git 标签](https://github.com/SevenovaHangzhou/force-control/tree/joint-admittance-s0-20261209/joint-space-admittance/s0-rt-review) · [S0 状态](s0-rt-review/README.md) |

## 只读测试台

| 版本 | 变化 | 精确版本 |
| --- | --- | --- |
| v0.3 | 交互页面、三维视图、离线模型生成与模拟数据。 | [源码](https://github.com/SevenovaHangzhou/force-control/tree/joint-admittance-testbench-v0.3/joint-space-admittance/testbench) |
| v0.4 | 增加 Python/WebSocket 桥接、关节状态映射和 CSV 回放。历史工控机验证发现 ROS 默认图端点及信号退出问题。 | [源码](https://github.com/SevenovaHangzhou/force-control/tree/joint-admittance-testbench-v0.4/joint-space-admittance/testbench) |
| v0.4.1 | 关闭额外发布与参数服务，加启动时 ROS 图自检，修正 SIGTERM/SIGINT 退出。原版入口在隔离域和工控机实机域通过端点及停止检查。 | [源码](https://github.com/SevenovaHangzhou/force-control/tree/joint-admittance-testbench-v0.4.1/joint-space-admittance/testbench) |
| v0.5 | 浏览器加入关节重力力矩、LA77 重力旋量和净力计算。桥接从同一订阅转发左右腕六维原始量、计数和状态。更新工控机实装模型来源与复验记录。 | [源码](https://github.com/SevenovaHangzhou/force-control/tree/joint-admittance-testbench-v0.5/joint-space-admittance/testbench) · [核验记录](docs/INTEGRATION.md#2026-12-11-工控机只读复验) |

公开归档保留各版本原版桥接和算法源文件。测试台模型的显示网格用外包络方盒近似，回放使用 50 Hz 合成样本。随原交付包提供的实机 CSV、实机回归夹具、旧零偏记录和整机网格保存在内部资料中。

## 目录整理（2026-12-11）

主线只保留当前版本和仍在使用的材料，目录名不再带版本号。下面这些内容从主线移除或改了位置，需要时从对应标签取回。

| 原位置 | 处理 | 去哪里找 |
| --- | --- | --- |
| `fusion-v0.3.1/` | 改名为 [`fusion/`](fusion/) | — |
| `fusion-v0.3.1/01_审查结论.md` | 移除：审查对象是不在本库里的早期代码 | 标签 [joint-admittance-candidate-v0.3.1](https://github.com/SevenovaHangzhou/force-control/tree/joint-admittance-candidate-v0.3.1/joint-space-admittance/fusion-v0.3.1) |
| `fusion-v0.3.1/05_变更说明与交回Codex的工作.md` | 只保留任务清单和待定事项，改名为 [`05_任务清单与待定事项.md`](fusion/05_任务清单与待定事项.md) | 同上 |
| `fusion-v0.3.1/仿真输出/pytest输出.txt` | 移除：运行测试即可重现 | 同上 |
| `sim-t37/v0.3.0/` | 移除：已被 v0.3.1 取代，结论记在上表 | 同上 |
| `sim-t37/v0.3.1/` | 上移到 [`sim-t37/`](sim-t37/)，去掉空日志 | — |
| `s0-rt-review/step2_left_bias_patch/baseline/` | 移除：对 `patched/` 反向打补丁即可逐文件还原 | 标签 [joint-admittance-s0-20261209](https://github.com/SevenovaHangzhou/force-control/tree/joint-admittance-s0-20261209/joint-space-admittance/s0-rt-review) |
| `s0-rt-review/evidence/isolated/` 里的合成原始数据和图 | 移除：用 `tools/generate_synthetic_capture.py` 可重现，保留分析结果 | 同上 |
| `s0-rt-review/docs/00_三步状态.md` | 并入 [S0 的 README](s0-rt-review/README.md) | 同上 |
| `s0-rt-review/docs/06_Claude审阅入口.md`、`evidence/field_pending/` | 移除：审阅分工说明和占位文件 | 同上 |

