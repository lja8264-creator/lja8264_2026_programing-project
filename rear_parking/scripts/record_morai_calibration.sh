#!/usr/bin/env bash
set -e
TASK_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$TASK_ROOT/install/setup.bash"
# Domain 13 was observed in the current MORAI state/command node processes.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-13}"
exec python3 "$TASK_ROOT/rear_parking/src/parking_rl/morai_capture.py" record --output "${1:?Specify a NEW output directory}" --seconds "${2:-30}"
