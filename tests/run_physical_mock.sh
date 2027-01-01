#!/usr/bin/env bash
# Two private LAN interfaces, two ROS masters and two real base controllers. No hardware.
set -eo pipefail
cd "$(dirname "$0")/.."
if (( $# == 0 )) || [[ $# == 1 && ( "$1" == --auto || "$1" == --target-only || "$1" == --no-vision || "$1" == --handover-fault || "$1" == --arm-reject ) ]]; then
    mode="${1:---split}"
    mkdir -p logs
    exec 8>logs/build.lock
    flock -sn 8
    run=$(mktemp -d "$PWD/logs/bench_XXXXXXXX")
    echo "[mock] $run"
    exec unshare --user --map-root-user --net --pid --fork --mount-proc --kill-child bash "$0" "$run" "$mode"
fi
[[ $$ == 1 && $# == 2 && "$(ip -o link show | wc -l)" == 1 ]] || exit 2
run="$1"
mode="$2"
shift 2
mount -t tmpfs -o mode=1777 tmpfs /tmp
# Keep test flight records and locks away from deployed hardware sessions.
mkdir /tmp/mocklogs
exec 7<"$run"
mount --bind /tmp/mocklogs "$PWD/logs"
run=/proc/1/fd/7
ip link set lo up
unshare --net -- sleep 260 &
other=$!
for _ in {1..100}; do [[ /proc/self/ns/net -ef /proc/$other/ns/net ]] || break; sleep .01; done
[[ ! /proc/self/ns/net -ef /proc/$other/ns/net ]] || exit 2
ip link add dual1 type veth peer name dual2
ip link set dual2 netns "$other"
ip addr add 192.0.2.11/24 dev dual1
ip link set dual1 up
nsenter --target "$other" --net -- ip addr add 192.0.2.12/24 dev dual2
nsenter --target "$other" --net -- ip link set dual2 up
nsenter --target "$other" --net -- ip link set lo up
unset ROS_HOSTNAME ROS_NAMESPACE DUAL_SITL_RUN DUAL_SIM_FAULT http_proxy https_proxy all_proxy HTTP_PROXY HTTPS_PROXY ALL_PROXY
export ROS_HOME=/tmp/mock_ros OPENBLAS_NUM_THREADS=1 PYTHONUNBUFFERED=1 RES_OPTIONS="timeout:1 attempts:1"
# shellcheck disable=SC1091
source devel/setup.bash
# Keep the shared base controller wrapper's logs and lock in this private mount namespace.
base="$(cd "$(rospack find uav_ctrl)/../.." && pwd)"
[[ -f "$base/scripts/demo_common.sh" ]] || { echo '请使用已构建的 uav_base_ws 源码工作空间' >&2; exit 2; }
mkdir -p "$base/logs"
mount -t tmpfs -o mode=1777 tmpfs "$base/logs"
if [[ "$mode" != --split ]]; then
    # Substitute the two hardware entry points only inside this private mount namespace.
    export PYTHONPYCACHEPREFIX=/tmp/test_bytecode
    mount --bind "$PWD/tests/mock_platform.py" "$PWD/src/dual_mission/src/dual_mission/lio.py"
    mount --bind "$PWD/tests/mock_platform.py" "$PWD/src/precision_bringup/scripts/peripherals.py"
    # Hide all local field or legacy profiles. Exercise the production default path.
    mkdir -p config
    mount -t tmpfs tmpfs config
    mkdir config/local
    ln -s /tmp/dual_bench config/local/physical
    python3 tests/bench_profile.py /tmp/dual_bench "$base" "$mode"
    if [[ "$mode" == --target-only || "$mode" == --no-vision ]]; then mode=--auto; fi
    save_diagnostics() {
        local directory
        for directory in logs/deploy_*_*; do
            if [[ -d "$directory" ]]; then cp -r "$directory" "$run/"; fi
        done
    }
    trap save_diagnostics EXIT
else
    python3 tests/bench_profile.py /tmp/dual_bench
fi
timeout -k 2 200 python3 tests/check_physical.py "$other" "$run" "$mode"
