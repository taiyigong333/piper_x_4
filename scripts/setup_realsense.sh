#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
source /opt/ros/humble/setup.bash

# 与 piperx 上 /usr/local 安装的 librealsense 2.55.1 对应。
revision=8a86cb88a428bdefa204759c899b84adc81606ae
checksum=e9385aa4f61f690df11d532b3a8d6642c6d8a4ac81e1348288457674e245cdc1
camera_src=.deps/realsense-4.55.1
sdk_cmake_dir="${REALSENSE2_CMAKE_DIR:-/usr/local/lib/cmake/realsense2}"
if [[ ! -f "$sdk_cmake_dir/realsense2Config.cmake" ]]; then
    printf '找不到 librealsense 2.55.1 CMake 配置：%s\n' "$sdk_cmake_dir" >&2
    exit 1
fi

if [[ ! -d "$camera_src" ]]; then
    mkdir -p .deps
    temporary_dir="$(mktemp -d .deps/realsense-src.XXXXXX)"
    trap 'rm -rf -- "$temporary_dir"' EXIT
    archive="$temporary_dir/source.tar.gz"
    if [[ $# -eq 1 ]]; then
        cp -- "$1" "$archive"
    else
        curl --fail --location --retry 2 --connect-timeout 10 --max-time 120 \
            "https://codeload.github.com/realsenseai/realsense-ros/tar.gz/$revision" -o "$archive"
    fi
    printf '%s  %s\n' "$checksum" "$archive" | sha256sum --check
    mkdir "$temporary_dir/tree"
    tar -xzf "$archive" --strip-components=1 -C "$temporary_dir/tree"
    mv -- "$temporary_dir/tree" "$camera_src"
fi

colcon --log-base .deps/realsense-log build --executor sequential \
    --base-paths "$camera_src" --packages-up-to realsense2_camera \
    --build-base .deps/realsense-build --install-base .deps/realsense-install \
    --cmake-args -DCMAKE_BUILD_TYPE=Release "-Drealsense2_DIR=$sdk_cmake_dir"
