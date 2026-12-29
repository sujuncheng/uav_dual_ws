#!/usr/bin/env bash
# Usable immediately after clone, before Catkin or a ROS master.
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
if (( $# == 0 )) || [[ "$1" == --migrate ]]; then
    # Do not relocate an existing field profile while a launch is using it.
    mkdir -p logs
    exec 8>logs/build.lock
    flock -n 8 || { echo '正在构建或运行任务，请结束后再初始化本地配置' >&2; exit 1; }
fi
exec python3 src/dual_mission/src/dual_mission/config_paths.py "$@"
