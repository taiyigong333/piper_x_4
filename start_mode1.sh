#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/scripts/ros_env.sh"
exec ros2 launch piper start_leader_follower.launch.py mode:=1 auto_enable:=true "$@"
