#!/usr/bin/env bash
# 只切换子进程的解释器和动态库，不影响当前终端已加载的 ROS 2。
set -eu
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
export VIRTUAL_ENV="$root/.deps/lerobot-venv"
ffmpeg="$root/.deps/lr-ffmpeg/usr"
export PATH="$VIRTUAL_ENV/bin:$ffmpeg/bin:$PATH"
export LD_LIBRARY_PATH="$ffmpeg/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
unset PYTHONPATH PYTHONHOME
if [[ ! -x "$VIRTUAL_ENV/bin/python" ]]; then
    echo "未找到独立转换环境，请运行 bash scripts/setup_lerobot_v21.sh" >&2
    exit 1
fi
exec "$VIRTUAL_ENV/bin/python" "$@"
