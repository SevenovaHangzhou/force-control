#!/usr/bin/env bash
set -euo pipefail

if [[ $# -eq 0 ]]; then
  echo "用法: $0 命令 [参数 ...]" >&2
  exit 2
fi

CPU="${FORCE_CONTROL_CPU:-27}"
if [[ ! "$CPU" =~ ^[0-9]+$ ]]; then
  echo "FORCE_CONTROL_CPU 必须是非负整数，当前为: $CPU" >&2
  exit 2
fi
command -v taskset >/dev/null 2>&1 || { echo "缺少 taskset，请安装 util-linux" >&2; exit 2; }
if ! taskset --cpu-list "$CPU" true >/dev/null 2>&1; then
  echo "CPU $CPU 不在当前进程可用集合中，未启动命令" >&2
  echo "可用集合: $(taskset --cpu-list --pid $$ 2>/dev/null || taskset --pid $$ 2>/dev/null)" >&2
  exit 2
fi

exec taskset --cpu-list "$CPU" "$@"
