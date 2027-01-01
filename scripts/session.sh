#!/usr/bin/env bash
set -eo pipefail
[[ $$ == 1 && $# == 8 ]] || { echo '请从 start_sim.sh 启动隔离仿真' >&2; exit 2; }
exec 9>&-  # outer supervisor and unshare retain the lock
ip link set lo up
[[ "$(ip -o link show | wc -l)" == 1 ]] || exit 1
run="$1"
gui="$2"
view="$3"
keep="$4"
check="$5"
mission="$6"
sim="$7"
fault="${DUAL_SIM_FAULT:-none}"
case "$fault" in none|no_pad|no_target_pad|no_ack|link_loss|no_sync|ref_loss|no_health) ;; *) echo "未知测试故障" >&2; exit 2 ;; esac
missing=""
if [[ "$fault" == no_pad ]]; then missing=uav2; fi
if [[ "$fault" == no_target_pad ]]; then missing=uav2_target; fi
px4="${PX4_ROOT:-$HOME/PX4-Autopilot}"
# shellcheck disable=SC1091
source devel/setup.bash
# shellcheck disable=SC1090
source "$px4/Tools/simulation/gazebo-classic/setup_gazebo.bash" "$px4" "$px4/build/px4_sitl_default" >/dev/null
export ROS_PACKAGE_PATH="$ROS_PACKAGE_PATH:$px4:$px4/Tools/simulation/gazebo-classic/sitl_gazebo-classic"
classic="$px4/Tools/simulation/gazebo-classic/sitl_gazebo-classic"
python3 scripts/scene.py "$run" "$classic/models" "$mission" "$sim" --missing "$missing" --start-mode "$8"
read -r auto <"$run/sim_auto_start"
[[ "$auto" == true || "$auto" == false ]] || exit 2
read -r vision <"$run/vision_enabled"
[[ "$vision" == true || "$vision" == false ]] || exit 2
if [[ "$vision" == false && ( "$view" == both || "$view" == debug ) ]]; then
    echo '[SITL] 已关闭视觉识别，仅显示仿真相机原图'
    view=raw
fi
precision=$(ROS_HOME="$run/ros" rospack find precision_bringup)
export GAZEBO_MODEL_PATH="$run/models:$precision/models:$GAZEBO_MODEL_PATH"
unset ROS_HOSTNAME ROS_NAMESPACE
unset http_proxy https_proxy all_proxy HTTP_PROXY HTTPS_PROXY ALL_PROXY
export QT_QPA_PLATFORM=xcb QT_X11_NO_MITSHM=1
if [[ "$view" != none ]] && ! command -v rqt_image_view >/dev/null; then
    echo '请先安装 ros-noetic-rqt-image-view' >&2
    exit 2
fi
export ROS_MASTER_URI=http://127.0.0.1:11321 ROS_IP=127.0.0.1
export GAZEBO_MASTER_URI=http://127.0.0.1:11355 GAZEBO_IP=127.0.0.1 GAZEBO_MODEL_DATABASE_URI=""
export ROS_HOME=/tmp/dual_ros ROS_LOG_DIR="$run/ros/log" OPENBLAS_NUM_THREADS=1 PYTHONUNBUFFERED=1
# Keep PX4 sockets and parameter files away from other SITL sessions.
# Preserve only the local display socket across the private /tmp mount (WSLg or Xvfb).
virtual=${DUAL_VIRTUAL_SCREEN:-0}
if [[ "$virtual" != 1 ]]; then
    mkdir -p "$run/x11"
    mount --bind /tmp/.X11-unix "$run/x11"
fi
if [[ "${XAUTHORITY:-}" == /tmp/* && -r "$XAUTHORITY" ]]; then exec 6<"$XAUTHORITY"; fi
mount -t tmpfs -o mode=1777 tmpfs /tmp
if [[ -r /proc/self/fd/6 && "${XAUTHORITY:-}" == /tmp/* ]]; then
    export XAUTHORITY=/tmp/dual.xauth
    (umask 077; cat <&6 >"$XAUTHORITY")
    exec 6<&-
fi
mkdir -p /tmp/.X11-unix "$ROS_HOME" "$ROS_LOG_DIR" /tmp/dual_config
if [[ "$virtual" == 1 ]]; then
    # Start Xvfb inside the private network namespace. WSLg may expose a read-only socket directory.
    command -v Xvfb >/dev/null || { echo "未安装 Xvfb" >&2; exit 2; }
    unset WAYLAND_DISPLAY XAUTHORITY
    export DISPLAY=:99 LIBGL_ALWAYS_SOFTWARE=1
    Xvfb :99 -screen 0 2200x1440x24 -nolisten tcp >"$run/display.log" 2>&1 &
    for _ in {1..50}; do [[ -S /tmp/.X11-unix/X99 ]] && break; sleep .1; done
else
    mount --bind "$run/x11" /tmp/.X11-unix
fi
export XDG_CONFIG_HOME=/tmp/dual_config XDG_CACHE_HOME=/tmp/dual_cache GAZEBO_LOG_PATH=/tmp/gazebo_logs
if command -v xdpyinfo >/dev/null; then
    xdpyinfo >/dev/null || { echo 'X/GLX 显示不可访问' >&2; exit 2; }
fi
viewers=()
master="" launch="" rosout="" task=""
run_task() {
    # An interruptible wait keeps PID 1 responsive during startup and the foreground mission.
    local code=0
    setsid "$@" &
    task=$!
    wait "$task" || code=$?
    task=""
    return "$code"
}
cleanup() {
    local rc=$?
    trap - EXIT
    trap '' INT TERM HUP
    if [[ -n "$task" ]]; then
        kill -TERM -- "-$task" 2>/dev/null || true
        timeout 8 tail --pid="$task" -f /dev/null >/dev/null 2>&1 || true
    fi
    for app in "${viewers[@]}"; do kill -TERM "$app" 2>/dev/null || true; done
    if [[ -n "$launch" ]]; then
        if [[ "$gui" == true ]]; then
            timeout 3 rosnode kill /gazebo_gui >"$run/gui_close.log" 2>&1 || true
        fi
        kill -INT "$launch" 2>/dev/null || true
        timeout 12 tail --pid="$launch" -f /dev/null >/dev/null 2>&1 || true
    fi
    if [[ -n "$rosout" ]]; then kill -TERM "$rosout" 2>/dev/null || true; fi
    if [[ -n "$master" ]]; then kill -TERM "$master" 2>/dev/null || true; fi
    if [[ "${DUAL_KEEP_ULOG:-0}" == 1 ]]; then
        for name in uav1 uav2; do
            mkdir -p "$run/$name"
            find "$ROS_HOME/sitl_$name" -type f -name '*.ulg' -exec cp -t "$run/$name" -- {} + || true
        done
    fi
    if (( rc && rc != 130 )); then tail -30 "$run/platform.log" 2>/dev/null || true; fi
    echo "[SITL] exit=$rc  $run"
    exit "$rc"
}
trap cleanup EXIT
trap 'exit 130' INT TERM HUP
rosmaster --core -p 11321 >"$run/master.log" 2>&1 &
master=$!
for _ in {1..50}; do
    if ss -ltn | grep -q ':11321 '; then break; fi
    sleep 0.1
done
timeout 5 rosparam list >/dev/null
rosrun rosout rosout __name:=rosout >"$run/rosout.log" 2>&1 &
rosout=$!
export DUAL_SITL_RUN="$run"
roslaunch --sigint-timeout=4 --sigterm-timeout=2 dual_mission field.launch \
    run:="$run" gui:="$gui" vision_enabled:="$vision" >"$run/platform.log" 2>&1 &
launch=$!
run_task python3 scripts/check_field.py "$run" "$launch"
show_image() {
    python3 src/precision_bringup/scripts/dual_image_view.py "/$1/$2" "$1_$3" "$view" >"$run/rqt_$1_$3.log" 2>&1 &
    viewers+=("$!")
}
for name in uav1 uav2; do
    if [[ "$view" == raw || "$view" == both ]]; then show_image "$name" camera/rgb/image_raw raw; fi
    if [[ "$view" == debug || "$view" == both ]]; then show_image "$name" precision/debug_image debug; fi
done
if [[ "${DUAL_CHECK_GUI:-0}" == 1 ]]; then
    [[ "$gui" == true && "$virtual" == 1 && "$view" == both && "$check" == false ]] || exit 2
    python3 tests/capture_gui.py >"$run/gui.log" 2>&1 &
    viewers+=("$!")
fi
if [[ "$check" == true ]]; then
    echo '[SITL] CHECK PASS'
else
    if [[ "$auto" == false ]]; then
        run_task python3 scripts/wait_for_start.py "$launch"
        # Recheck the active topics before creating the two pilots.
        run_task python3 scripts/check_field.py "$run" "$launch"
    fi
    run_task bash scripts/fly.sh "$run" "$fault" "$view"
    python3 tests/check_sitl.py "$run"
    python3 scripts/replay.py "$run"
    if [[ "${DUAL_CHECK_GUI:-0}" == 1 ]]; then
        grep 'GUI PASS' "$run/gui.log"
    fi
fi
if [[ "$keep" == true ]]; then
    echo '[SITL] 保留当前场景，按 Ctrl+C 退出。'
    wait "$launch"
fi
