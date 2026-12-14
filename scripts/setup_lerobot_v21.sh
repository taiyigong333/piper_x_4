#!/usr/bin/env bash
# Ubuntu 22.04 x86_64，限定数据转换环境，不更新系统库或采集 .venv。
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
export PATH="$HOME/.local/bin:$PATH"
venv="$PWD/.deps/lerobot-venv"
python="$venv/bin/python"
if [[ ! -e lerobot/.git ]]; then
    git submodule update --init lerobot
fi
if [[ "$(git -C lerobot rev-parse HEAD)" != "2b71789e15c35418b1ccecbceb81f4a598bfd883" ]]; then
    echo "LeRobot 子模块与 Dataset v2.1 固定版本不一致，请检查 git submodule status lerobot" >&2
    exit 1
fi
if [[ ! -x "$python" ]]; then
    uv venv --python /usr/bin/python3 "$venv"
fi
# PyTorch 只从官方 CPU 源取对应 wheel，通用依赖在下一步统一安装。
uv pip install --python "$python" --no-deps --index-url https://download.pytorch.org/whl/cpu \
    'torch==2.6.0+cpu' 'torchvision==0.21.0+cpu'
uv pip install --python "$python" --only-binary av -r scripts/lerobot_v21.txt -e ./lerobot
uv pip check --python "$python"
# 由 apt 解析当前工位缺少的库，仅解包到本项目。无需 sudo。
if ! scripts/lerobot_python.sh -c 'import torchcodec' >/dev/null 2>&1; then
    mkdir -p .deps/lr-ffmpeg
    (
        cd .deps
        cache="$(mktemp -d lr-debs.XXXXXX)"
        cd "$cache"
        mapfile -t packages < <(LC_ALL=C apt-get -s install --no-install-recommends ffmpeg | awk '/^Inst /{print $2}')
        if (( ${#packages[@]} )); then
            apt-get download "${packages[@]}"
            for pkg in *.deb; do dpkg-deb -x "$pkg" ../lr-ffmpeg; done
        fi
    )
fi
scripts/lerobot_python.sh - <<'PY'
import av
import torchcodec
from lerobot.common.datasets.lerobot_dataset import CODEBASE_VERSION, LeRobotDataset
if CODEBASE_VERSION != "v2.1":
    raise RuntimeError(CODEBASE_VERSION)
print("LeRobot Dataset", CODEBASE_VERSION, "TorchCodec", torchcodec.__version__, av.codec.Codec("libsvtav1", "w"))
PY
