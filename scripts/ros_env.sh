#!/usr/bin/env bash
# launch 启动的 Python 节点用 PATH 找到同一个 uv 环境。
piper_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash || return
if [[ -f "$piper_root/.deps/realsense-install/local_setup.bash" ]]; then
    source "$piper_root/.deps/realsense-install/local_setup.bash" || return
fi
source "$piper_root/piper_ws/install/local_setup.bash" || return
source "$piper_root/.venv/bin/activate" || return
export PIPER_CONFIG_DIR="${PIPER_CONFIG_DIR:-$piper_root/config}"
