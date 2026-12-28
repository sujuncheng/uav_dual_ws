#!/usr/bin/env bash
# Same entry point on both computers. Only this process tree gets the selected ROS environment.
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
[[ -r devel/setup.bash ]] || { echo '请先执行 bash build.sh' >&2; exit 1; }
mkdir -p logs
exec 8>logs/build.lock
flock -sn 8 || { echo '项目正在编译' >&2; exit 1; }
activate_dual_workspace() {
    # shellcheck disable=SC1091
    source devel/setup.bash
}
activate_dual_workspace
export PYTHONUNBUFFERED=1
exec python3 scripts/physical.py "$@"
