#!/usr/bin/env bash
set -eo pipefail
workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec 8>"$workspace/.navigation.lock"
exec 9>"$workspace/.lidar.lock"
if ! flock -w 5 8 || ! flock -w 5 9; then
  echo '기존 지도/라이다 세션을 먼저 stop_navigation.sh, stop_lidar.sh로 종료하세요. 통합 화면은 stop_map_obstacles.sh로 종료합니다.' >&2
  exit 1
fi
source /opt/ros/jazzy/setup.bash
source "$workspace/install/setup.bash"
lidar_vendor="$workspace/vendor/velodyne/root/opt/ros/jazzy"
export AMENT_PREFIX_PATH="$lidar_vendor:${AMENT_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="$lidar_vendor/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export PYTHONPATH="$lidar_vendor/lib/python3.12/site-packages${PYTHONPATH:+:$PYTHONPATH}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-13}"
printf '%s\n' "$$" > "$workspace/.map_obstacles.pid"
exec ros2 launch morai_bringup map_obstacles.launch.py "$@"
