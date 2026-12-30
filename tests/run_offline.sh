#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
# shellcheck disable=SC1091
source devel/setup.bash
for f in build.sh init_local_config.sh start_sim.sh start_physical.sh start_vision.sh scripts/*.sh tests/*.sh; do bash -n "$f"; done
if command -v shellcheck >/dev/null; then shellcheck build.sh init_local_config.sh start_sim.sh start_physical.sh start_vision.sh scripts/*.sh tests/*.sh; fi
python3 -m compileall -q scripts src tests
python3 -m unittest discover -s tests -p 'test_*.py' -v
