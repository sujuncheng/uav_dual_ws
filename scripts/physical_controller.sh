#!/usr/bin/env bash
# Launched after local FCU and ground checks. Retain the base workspace's independent controller.
set -eo pipefail
SCRIPT_DIR="$(cd "$(rospack find uav_ctrl)/../.." && pwd)"
# Read by start_controller in the base workspace.
# shellcheck disable=SC2034
CONTROL_CONFIG="$1"
cd "$SCRIPT_DIR"
# shellcheck disable=SC1091
source scripts/demo_common.sh
start_controller physical config
