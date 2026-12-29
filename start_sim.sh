#!/usr/bin/env bash
# A fresh loopback-only ROS graph and PX4 process namespace per session.
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
usage() {
    echo '用法: bash start_sim.sh [--gui|--headless] [--view [raw|debug|both]] [--wait-start|--auto-start] [--check] [--keep-open] [--mission FILE] [--simulation FILE]'
    echo '默认读取 config/local，执行 bash init_local_config.sh --show 可查看路径'
    echo '手动模式下在第二个终端执行 bash start_sim.sh --start'
}
if [[ "${1:-}" == --start ]]; then
    [[ $# == 1 ]] || { usage; exit 2; }
    exec bash scripts/trigger_sim.sh
fi
start_mode=config
gui=false
view=none
keep=false
check=false
# Leave unspecified inputs empty so scene.py resolves both local and package paths together.
mission=""
sim=""
while (( $# )); do
    case "$1" in
        --gui) gui=true ;;
        --headless) gui=false ;;
        --view)
            view=debug
            if [[ "${2:-}" =~ ^(raw|debug|both)$ ]]; then view="$2"; shift; fi ;;
        --wait-start|--auto-start)
            [[ "$start_mode" == config ]] || { usage; exit 2; }
            start_mode="${1#--}" ;;
        --keep-open) keep=true ;;
        --check) check=true ;;
        --mission|--simulation)
            [[ -f "${2:-}" ]] || { usage; exit 2; }
            if [[ "$1" == --mission ]]; then mission="$2"; else sim="$2"; fi
            shift ;;
        --help|-h) usage; exit 0 ;;
        *) usage; exit 2 ;;
    esac
    shift
done
[[ -r devel/setup.bash ]] || { echo '请先执行 bash build.sh' >&2; exit 1; }
if [[ -z "${DISPLAY:-}" ]]; then
    command -v Xvfb >/dev/null || { echo '下视相机需要 WSLg 或 Xvfb 提供 X/GLX' >&2; exit 2; }
    export DUAL_VIRTUAL_SCREEN=1
fi
mkdir -p logs
exec 8>logs/build.lock
flock -sn 8 || { echo '正在构建项目' >&2; exit 1; }
exec 9<>logs/sitl.lock
flock -n 9 || { echo '已有本工作空间仿真在运行' >&2; exit 1; }
run="$(mktemp -d "$PWD/logs/dual_$(date +%Y%m%d_%H%M%S)_XXXX")"
echo "[SITL] $run"
exec python3 scripts/supervise.py "$run" "$gui" "$view" "$keep" "$check" "$mission" "$sim" "$start_mode"
