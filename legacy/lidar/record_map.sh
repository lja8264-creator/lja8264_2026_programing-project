#!/usr/bin/env bash
set -e
lidar_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$lidar_dir/../autoware_runtime/env.sh"
cd "$lidar_dir/.."
# Discover existing driver nodes to avoid binding UDP 2368 twice.
mapping_driver_pid=""
mapping_nodes="$(ros2 node list --no-daemon 2>/dev/null)"
if ! grep -qx '/velodyne_driver_node' <<< "$mapping_nodes" && ! grep -qx '/velodyne_transform_node' <<< "$mapping_nodes"; then
    bash "$lidar_dir/start.sh" rviz:=false > /tmp/morai_mapping_driver.log 2>&1 &
    mapping_driver_pid=$!
elif ! grep -qx '/velodyne_driver_node' <<< "$mapping_nodes" || ! grep -qx '/velodyne_transform_node' <<< "$mapping_nodes"; then
    echo "LiDAR driver is only partially running. Stop the previous lidar/start.sh and retry." >&2
    exit 1
fi
cleanup_mapping() {
    kill "${mapping_rviz_pid:-}" 2>/dev/null || true
    if [[ -n "$mapping_driver_pid" ]]; then
        kill -INT "$mapping_driver_pid" 2>/dev/null || true
        wait "$mapping_driver_pid" 2>/dev/null || true
    fi
}
trap cleanup_mapping EXIT
/opt/ros/jazzy/lib/rviz2/rviz2 -d "$lidar_dir/map.rviz" > /tmp/morai_mapping_rviz.log 2>&1 &
mapping_rviz_pid=$!
/usr/bin/python3 "$lidar_dir/map_record.py" "$@"
