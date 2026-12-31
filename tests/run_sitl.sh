#!/usr/bin/env bash
# Every case runs on a fresh private graph. An arbitrary non-zero status never passes a fault test.
set -eo pipefail
cd "$(dirname "$0")/.."
# shellcheck disable=SC1091
source devel/setup.bash
if (( $# == 0 )); then set -- normal link_loss no_ack no_sync no_health no_target_pad no_pad ref_loss; fi
for case_name in "$@"; do
    echo "[suite] $case_name"
    case "$case_name" in
        normal) DUAL_SIM_FAULT=none bash start_sim.sh --auto-start --headless ;;
        gui) DUAL_SIM_FAULT=none DUAL_VIRTUAL_SCREEN=1 DUAL_CHECK_GUI=1 bash start_sim.sh --auto-start --gui --view both ;;
        link_loss|no_ack|no_sync|no_health|no_target_pad|no_pad|ref_loss)
            mkdir -p logs
            transcript=$(mktemp "logs/test_${case_name}_XXXXXX")
            rc=0
            DUAL_SIM_FAULT="$case_name" bash start_sim.sh --auto-start --headless >"$transcript" 2>&1 || rc=$?
            if [[ "$rc" != 1 ]]; then cat "$transcript"; exit 1; fi
            run=$(sed -n '1s/^\[SITL\] //p' "$transcript")
            echo "[suite] $run"
            python3 tests/check_fault.py "$run" "$case_name" ;;
        *) echo "未知工况 $case_name" >&2; exit 2 ;;
    esac
done
