#!/usr/bin/env bash
set -eo pipefail
run="$1"
fault="$2"
view="$3"
[[ "$run" == "$DUAL_SITL_RUN" && -r "$run/field.json" ]] || exit 2
pilots=""
cleanup() {
    local rc=$?
    trap - EXIT
    trap '' INT TERM HUP
    if [[ -n "$pilots" ]]; then
        kill -INT "$pilots" 2>/dev/null || true
        timeout 9 tail --pid="$pilots" -f /dev/null >/dev/null 2>&1 || true
    fi
    if (( rc && rc != 130 )); then tail -40 "$run/pilots.log" || true; fi
    exit "$rc"
}
trap cleanup EXIT
trap 'exit 130' INT TERM HUP
echo "[SITL] dual pilots, view=$view"
roslaunch --wait --sigint-timeout=4 --sigterm-timeout=2 dual_mission pilots.launch fault:="$fault" \
  >"$run/pilots.log" 2>&1 &
pilots=$!
python3 src/dual_mission/scripts/leader.py 2>&1 | tee "$run/mission.log"
