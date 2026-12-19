# 双 A10 净力服务开机自启

`la77-net-wrench-a10.service` 只启动双腕净力观测进程。贴合判断、原始录制、RPZ、运控和 RT-Control 独立管理。服务由系统级 systemd 管理，不要求用户登录。节点以部署账户运行。

## 安装

使用已配置 `la77-cpu27.service` 和 `la77admittance.slice` 的工控机。先确认该机 CPU27 已完成分区和验证，旧的净力发布者已停用。准备与当前运行模型匹配的双 A10 档案和 `.work/install`，确认 `stream.json` 使用 `profile`。首次启动、进程重启和换源后均须保证双腕预热完成、静止、空载、无接触，软管固定。

在工控机部署目录中用部署账户生成服务文件。核对路径、用户和校验结果后，再由有权限的人员执行安装。生成文件与该目录绑定，切换版本目录时需要重新生成并安装。

```bash
set -e
systemctl is-enabled la77-cpu27.service
systemctl is-active la77-cpu27.service
unit=la77-net-wrench-a10.service
stage=$(mktemp -d)
python3 -B deploy/render_cpu27.py > "$stage/$unit"
cat "$stage/$unit"
systemd-analyze verify "$stage/$unit"
sudo install -o root -g root -m 0644 "$stage/$unit" "/etc/systemd/system/$unit"
sudo systemctl daemon-reload
sudo systemctl enable --now "$unit"
```

## 检查

```bash
systemctl is-enabled la77-net-wrench-a10.service
systemctl show la77-net-wrench-a10.service -p ActiveState -p SubState -p EffectiveCPUs -p NRestarts
journalctl -u la77-net-wrench-a10.service -b -n 30 --no-pager
source .work/install/setup.bash
export ROS_DOMAIN_ID=77 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=0
if [ -f "$HOME/.config/rt-control/ros-udp.xml" ]; then
  export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/.config/rt-control/ros-udp.xml"
fi
ros2 topic echo --once /la77_net_wrench/diagnostics
```

- `enabled` 表示已加入开机目标，`active/running` 表示进程在运行，`EffectiveCPUs=27` 表示只允许使用 CPU27。分区检查失败时不在其他核启动。
- `WAIT_RUNTIME_LOG` 表示等待数据。首次接入或换源时进入 `ZEROING`，约 12 秒后双腕复核通过才进入 `READY` 并开放租约。无人申请时不发布净力。详见[启动采零](README.md#启动采零)。
- 正常待机和断流由节点内部处理。进程异常退出时 systemd 间隔 15 秒重试。启动脚本持有本部署目录的文件锁，重复启动返回 73，此时排查重复进程。不要删除运行中的锁文件。

## 停用

仅取消下次开机自启，保留当前进程。

```bash
sudo systemctl disable la77-net-wrench-a10.service
```

如需同时停止当前净力服务，先确认没有客户端依赖它，再执行 `sudo systemctl disable --now la77-net-wrench-a10.service`。这不会停用 CPU27 分区。后续恢复使用 `sudo systemctl enable --now la77-net-wrench-a10.service`。手动重启前须重新满足采零条件。
