#!/usr/bin/env bash
# Sample the busiest ROS nodes with py-spy (read-only; does not change behavior).
# Usage: sudo ~/morai_ws/tools/profile_nodes.sh [seconds]
D=${1:-60}
OUT=/home/a/morai_ws/verification/profile/$(date +%Y%m%d_%H%M%S)
mkdir -p "$OUT"
SPY=/home/a/.local/bin/py-spy
for n in lattice_route_planner merge_coordinator map_obstacle_view lidar_obstacle_detector merge_path_executor execution_obstacle_bridge path_tracker; do
  p=$(pgrep -f "lib/.*/$n " | head -1)
  [ -n "$p" ] || { echo "skip $n (not running)"; continue; }
  "$SPY" record -p "$p" -d "$D" -r 50 --nonblocking -f raw -o "$OUT/$n.txt" >/dev/null 2>&1 &
  echo "sampling $n pid=$p"
done
wait
chown -R a:a "$OUT"
echo "done -> $OUT"
