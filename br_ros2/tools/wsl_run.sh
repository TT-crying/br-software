#!/usr/bin/env bash
# Build (quietly) and run the simulation + dashboard in the foreground. Usage: wsl_run.sh [launch args]
set -eo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
bash "$HERE/wsl_build.sh" >/dev/null 2>&1 || { echo "BUILD FAILED, run tools/wsl_build.sh to see why"; exit 1; }
source /opt/ros/jazzy/setup.bash; source "${BR_WS:-$HOME/br_ws}/install/setup.bash"
echo "Dashboard: http://localhost:8080/"
if [ "$1" = "gz" ]; then shift; exec ros2 launch br_gz gz.launch.py "$@"; fi
if [ "$1" = "nav" ]; then shift; exec ros2 launch br_bringup nav.launch.py "$@"; fi
exec ros2 launch br_bringup sim.launch.py "$@"
