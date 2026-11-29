#!/usr/bin/env bash
# Sync the Windows source tree into WSL and build it. Usage: wsl_build.sh [colcon args]
set -eo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
bash "$HERE/wsl_sync.sh"
WS="${BR_WS:-$HOME/br_ws}"
source /opt/ros/jazzy/setup.bash
cd "$WS"
colcon build --symlink-install --event-handlers console_cohesion+ "$@"
