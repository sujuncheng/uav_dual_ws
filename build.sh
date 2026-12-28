#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
mkdir -p logs
exec 8>logs/build.lock
flock -n 8 || { echo '有仿真、实机任务或另一轮编译正在运行' >&2; exit 1; }

base="${UAV_BASE_WS:-$HOME/uav_base_ws}"
if [[ ! -r "$base/devel/setup.bash" ]]; then
    echo "请先构建 $base（仿真使用 sim，实机使用 full），或设置 UAV_BASE_WS" >&2
    exit 2
fi
load_base_workspace() {
    # shellcheck disable=SC1090
    source "$base/devel/setup.bash"
}
load_base_workspace
for pkg in uav_client uav_ctrl; do
    rospack find "$pkg" >/dev/null
done
python3 -c 'import cv2, numpy, yaml; assert hasattr(cv2, "aruco"), "缺少 OpenCV ArUco 模块"'
# The four packages are built together. Reconfigure when switching underlays on an existing checkout.
catkin_make --force-cmake -DPYTHON_EXECUTABLE=/usr/bin/python3 "$@"
