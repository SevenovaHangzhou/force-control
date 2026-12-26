#!/usr/bin/env bash
# One foreground entry point for an installed Cartesian tool. No system service changes.
set -eo pipefail
umask 077
cd -- "$(dirname -- "$(realpath "$0")")/.."
D=$PWD
usage() {
    cat <<'HELP'
用法  ./script/start.sh [--preview | --check | --verify | --live]
  无参数或 --preview   在本机隔离域 221 启动节点和网页，使用模型快照，不接入真机
  --check              只检查安装、版本和 18130 端口
  --verify             运行隔离回归和集成测试，完成后退出
  --live               接入现场 ROS，创建可运动的发布入口。须先确认独占与现场安全
真机网页仅监听 http://127.0.0.1:18130/jog 。前台运行，结束时按 Ctrl+C。
HELP
    if [[ -r script/site.conf ]]; then
        local addr
        read -r _ _ _ _ _ addr < script/site.conf
        printf '默认预览地址  http://%s:18130/jog\n' "$addr"
    fi
}
fail() { echo "$*" >&2; exit 1; }
case "${1:---preview}" in
    --help|-h) usage; exit 0 ;;
    --preview|--verify|--check|--live) [[ $# -le 1 ]] || { usage >&2; exit 2; } ;;
    *) usage >&2; exit 2 ;;
esac
mode=${1:---preview}
[[ -r script/site.conf && -r script/SHA256SUMS ]] || fail '请在已安装的工控机版本目录运行，缺少部署信息'
sha256sum --quiet -c script/SHA256SUMS
read -r account machine version underlay live_domain preview_host < script/site.conf
[[ $(hostname) == "$machine" && $(id -un) == "$account" && $EUID != 0 ]] || fail '主机或账户不匹配'
[[ $(cat REVISION) == "$version" && $(realpath "$HOME/Robot_sev/install") == "$underlay" ]] || fail '制品版本已变化，请重新核对依赖'
[[ "$live_domain" =~ ^[0-9]+$ && "$live_domain" != 221 ]] || fail '现场 ROS 域无效'
if [[ "$mode" == --verify ]]; then
    exec "$D/verify-isolated.sh"
fi
if [[ "$mode" == --preview || "$mode" == --check ]]; then
    [[ "$preview_host" =~ ^[0-9]+(\.[0-9]+){3}$ && "$preview_host" != 0.0.0.0 ]] || fail '预览地址必须是指定的 IPv4 地址'
    ip -o -4 addr show up | awk -v host="$preview_host" '
        { split($4, ip, "/"); if (ip[1] == host) found=1 }
        END { exit !found }
    ' || fail "本机网卡没有配置 $preview_host，请核对工控机地址"
fi
if [[ "$mode" != --check ]] && ! /usr/local/libexec/la77-cpu27-partition inside >/dev/null 2>&1; then
    [[ "$CARTESIAN_SCOPE" != requested ]] || fail '未进入 CPU 27 专用分区'
    /usr/local/libexec/la77-cpu27-partition check
    exec sudo -n /usr/local/sbin/la77-cpu27-run -- /usr/bin/env CARTESIAN_SCOPE=requested /bin/bash "$D/script/start.sh" "$mode"
fi
sha256sum --quiet -c SHA256SUMS
sha256sum --quiet -c logs/config.sha256
sha256sum --quiet -c runtime.sha256
[[ -z $(ss -Htln 'sport = :18130') ]] || fail '18130 已在使用，未停止任何已有服务'
if [[ "$mode" == --check ]]; then
    /usr/local/libexec/la77-cpu27-partition check
    echo "安装、CPU 27、$preview_host 和 18130 端口检查通过，未启动节点或网页"
    exit 0
fi
exec 9>>"$D/.verify.lock"
flock -n 9 || fail '启动或复测已在进行'
if [[ "$mode" == --preview ]]; then
    [[ -z $(ss -Huln | awk '$4 ~ /:62(6[5-9]|7[0-9]|8[0-8])[0-9]$/ {print $4}') ]] || fail '隔离域 221 已被使用'
    domain=221
    local_only=1
    echo "局域网隔离预览  http://$preview_host:18130/jog  使用静态模型，无实机反馈或运动。"
else
    domain=$live_domain
    local_only=0
    echo "注意：现场模式将注册可发送运动目标的节点，ROS Domain $domain。不会自动使能、复位或切换控制器。"
fi
out=$(mktemp -d "$D/logs/launch-XXXXXXXX")
mkdir "$out/ros"
echo "log=$out"
export HOME="$D/.home" TMPDIR="$D/.tmp" ROS_HOME="$D/.home/.ros" ROS_LOG_DIR="$out/ros"
export PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1
export ROS_LOCALHOST_ONLY=$local_only ROS_DOMAIN_ID=$domain RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
unset ROS_DISCOVERY_SERVER FASTDDS_DEFAULT_PROFILES_FILE FASTRTPS_DEFAULT_PROFILES_FILE ROS_NAMESPACE ROS_SECURITY_ENABLE COLCON_WS
source /opt/ros/humble/setup.bash
source "$underlay/local_setup.bash"
source "$D/install/local_setup.bash"
export PYTHONPATH="$D/deps/http:$D/deps/yomk:$D/deps/mink:$PYTHONPATH"
export YOMK_PYTHONPATH="$D/deps/yomk" COLCON_INSTALL="$D/install" FORCE_CONTROL_CPU=27
[[ "$ROS_DOMAIN_ID" == "$domain" && "$ROS_LOCALHOST_ONLY" == "$local_only" ]] || fail 'ROS 环境不一致'
exec python3 -Bu "$D/script/_launch.py" "$mode" "$out"
