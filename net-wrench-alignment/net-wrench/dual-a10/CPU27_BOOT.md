# 双 A10 净力服务开机自启

`la77-net-wrench-a10.service` 只启动双腕净力观测进程。贴合判断、原始录制、RPZ、运控和 RT-Control 独立管理。服务由系统级 systemd 管理，不要求用户登录。节点以部署账户运行。

## 安装

在 CPU27 已就绪的主机上，准备匹配的 A10 档案、安装产物和唯一净力发布者。默认使用 profile 物理模型档案。D 仅作为显式配置的手动选择，并需提供对应冻结系数包。两者启动或换源前都必须保证双腕预热、静止、悬空、无接触、泵阀关闭、管线自然。[D 与物理模型的统一接入规则](../../alignment-RPZ/docs/versions/d-a10-contract.md)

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
- WAIT_RUNTIME_LOG 等待数据，ZEROING 执行约 8 秒的估计和复核。原生启动采零模式进入 READY 后自动出流。订阅无需租约。
- 正常待机和断流由节点内部处理。进程异常退出时 systemd 间隔 15 秒重试。启动脚本持有本部署目录的文件锁，重复启动返回 73，此时排查重复进程。不要删除运行中的锁文件。

## 停用

仅取消下次开机自启，保留当前进程。

```bash
sudo systemctl disable la77-net-wrench-a10.service
```

如需同时停止当前净力服务，先确认没有客户端依赖它，再执行 `sudo systemctl disable --now la77-net-wrench-a10.service`。这不会停用 CPU27 分区。后续恢复使用 `sudo systemctl enable --now la77-net-wrench-a10.service`。手动重启前须重新满足采零条件。
