#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
export PATH="$HOME/.local/bin:$PATH"
source /opt/ros/humble/setup.bash
# Humble 的 rclpy、cv_bridge 由系统 Python 构建，并从系统继承 OpenCV/PyYAML。
if [[ ! -x .venv/bin/python ]]; then
    uv venv --python /usr/bin/python3 --system-site-packages
fi
uv sync --locked --python /usr/bin/python3
cd piper_ws
colcon build --symlink-install --base-paths src --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
