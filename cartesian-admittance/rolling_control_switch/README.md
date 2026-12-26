# Rolling 发布权切换

独立终端工具，交接 `/rt/arms/rolling/target_batch` 的唯一发布者。适用于 Motion 与笛卡尔节点分别由两个系统级 systemd 服务托管的部署。**切到 Cartesian 会暂停整个 Motion 服务，原会话将中断。** 不要在任务或人工操作期间切换。

工具不切换 JTC/Rolling 控制模式，不修改服务定义、开机项或制品指针，不发送使能、复位、泵阀或轨迹命令。该分支的网页和节点启动脚本不会调用本工具。独立 RPZ 执行器等第三方发布者须先按各自流程释放。

## 先核对现场配置

在目标机由普通用户使用同目录的 `site.json`。仓库仅提供 [配置结构示例](site.example.json)。脚本会加载其中的 `source_env` 并导入 Motion 代码，因此只使用可信且已核验的文件。不要提交现场配置、密钥或日志。

- 核实主机名、普通用户名、ROS 域、实测关节话题和两项系统服务。确保这些服务启动后保持空闲。仅有 ROS 节点名或容器名不能证明本机 systemd 管理该发布者。
- 核实两个发布者的节点名，命名空间须为 `/`。本分支的独立节点使用 `cartesian_rolling_sender`。旧部署可能使用 `operator_jog_rolling_sender`，旧配置不能直接沿用。核对 `cpu` 与目标服务主进程的单核亲和性。
- 按现场实际 Action 补齐 `action_status_topics`，尤其是单臂、双臂及运控入口。脚本只检查已收到的状态，不会从未收到的 Action 消息推断真实执行情况。切换期间须由现场阻止其他客户端提交新任务。
- 核验 `motion_root/deployment/monitor.py`、停稳策略及其依赖。将环境脚本、上述文件、服务定义与启动文件的绝对路径及 SHA-256 填入 `files`。同一台设备的所有调用使用同一私有可写 `state_dir`，供互斥锁与审计使用。

## 检查与预演

在脚本目录逐项运行。帮助和离线测试不需要 ROS。状态与预演需要现场的 ROS 2、消息包和 Motion 环境，均不启停服务，不申请 sudo。

```bash
./rolling-switch.sh --help
./rolling-switch.sh status
./rolling-switch.sh cartesian --dry-run
./rolling-switch.sh motion --dry-run
```

`status` 显示服务、发布者和停稳信息。预演执行当前来源的资格检查，列出预计操作。预演无法证实目标启动后的发布者名称或 CPU 绑定。若已选中目标，`ALREADY_SELECTED` 表示无需切换，不证明已停稳。

## 授权后的交接

现场确认原任务已结束、整机停稳、无其他操作者或新目标，保留来源状态及原始配置。确认对应方向的预演通过后只执行所需的一条。脚本内部使用 sudo 管理指定服务，请勿用 sudo 运行整个脚本。

| 目的 | 命令 |
|---|---|
| 暂停 Motion，交给独立笛卡尔节点 | `./rolling-switch.sh cartesian` |
| 暂停独立笛卡尔节点，交回 Motion | `./rolling-switch.sh motion` |

先停止来源，等旧发布者退出，再启动目标。工具复核唯一发布者，切到 Cartesian 时还检查 CPU。看到 `SWITCH_OK` 后再次查询状态。交接成功只表明发布入口已切换，运动前仍需另行核对控制器模式、停稳及现场条件。

失败或中断后停止后续操作，先查 `status` 和 `state_dir/runs/*.jsonl`。目标可能已经启动，来源也可能已经停止。工具不强杀、不自动回滚。查明原因并重新确认现场条件后，预演并选择原服务恢复入口。原任务不会自动恢复。

## 离线检查

```bash
bash -n rolling-switch.sh
python3 -B -m unittest -v test_rolling_switch.py
```

测试使用模拟服务与反馈，不连接实机。此次收录未验证真实双向切换。
