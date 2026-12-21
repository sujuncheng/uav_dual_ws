#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
mkdir -p logs
exec 8>logs/build.lock
flock -n 8 || { echo '双机仿真或编译正在运行' >&2; exit 1; }
precision="${UAV_PRECISION_WS:-$HOME/uav_precision_ws}"
if [[ ! -r "$precision/devel/setup.bash" ]]; then
    echo "请先构建 uav_base_ws 和 $precision，或设置 UAV_PRECISION_WS" >&2
    exit 2
fi
# shellcheck disable=SC1090
source "$precision/devel/setup.bash"
for pkg in uav_client uav_ctrl precision_vision precision_bringup precision_mission; do
    rospack find "$pkg" >/dev/null
done
python3 -c 'import cv2; from precision_mission.guidance import LandingGuide; assert hasattr(cv2, "aruco")'
catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3 "$@"
