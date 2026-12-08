#!/usr/bin/env bash
set -euo pipefail

tool_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
venv_python="$tool_dir/.venv/bin/python"

# 用工具自己的环境，便于和 ROS 采集项目并存。
if [[ "${1:-}" == "setup" ]]; then
    install_args=(-r "$tool_dir/requirements.txt")
    sdk_dir="$tool_dir/../third_party/pyAgxArm"
    sdk_commit="$(sed -n 's/^pyAgxArm @ .*@//p' "$tool_dir/requirements.txt")"
    # 优先使用工位已有的同版本干净源码，避免重复拉取 SDK。
    if [[ -e "$sdk_dir/.git" && "$(git -C "$sdk_dir" rev-parse HEAD)" == "$sdk_commit" &&
          -z "$(git -C "$sdk_dir" status --porcelain)" ]]; then
        install_args=("$sdk_dir")
    fi

    # 工位的 uv 在用户目录，非交互 SSH 会话不一定把它加入 PATH。
    uv_bin="$(command -v uv || true)"
    if [[ -z "$uv_bin" && -x "${HOME}/.local/bin/uv" ]]; then
        uv_bin="${HOME}/.local/bin/uv"
    fi
    if [[ -n "$uv_bin" ]]; then
        "$uv_bin" venv --allow-existing --python "$(command -v python3)" "$tool_dir/.venv"
        "$uv_bin" pip install --python "$venv_python" "${install_args[@]}"
    else
        python3 -m venv "$tool_dir/.venv"
        "$venv_python" -m pip install "${install_args[@]}"
    fi
    exit
fi

if [[ ! -x "$venv_python" ]]; then
    echo "请先执行 $tool_dir/run.sh setup" >&2
    exit 1
fi
if [[ $# -eq 0 || "${1:-}" == "gui" ]]; then
    exec "$venv_python" "$tool_dir/arm_gui.py"
fi
exec "$venv_python" "$tool_dir/arm_tool.py" "$@"
