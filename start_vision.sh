#!/usr/bin/env bash
# One local camera, continuous ArUco detection. No flight or actuator startup.
set -eo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
[[ -r "$root/devel/setup.bash" ]] || { echo "请先在 uav_dual_ws 运行 bash build.sh" >&2; exit 1; }
mkdir -p "$root/logs"
exec 8>"$root/logs/build.lock"
flock -sn 8 || { echo '项目正在编译' >&2; exit 1; }
activate_vision_workspace() {
    # Keep CLI options out of Catkin's setup script.
    # shellcheck disable=SC1090
    source "$root/devel/setup.bash"
}
activate_vision_workspace
exec python3 -u "$root/scripts/vision.py" "$@"
