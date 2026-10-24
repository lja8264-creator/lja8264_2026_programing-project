#!/usr/bin/env bash
set -e
lane_view_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec 9>"$lane_view_dir/.viewer.lock"
if ! flock -n 9; then
    echo "MGeo viewer is already running. Close its terminal with Ctrl+C before restarting." >&2
    exit 1
fi
source /opt/ros/jazzy/setup.bash
# RViz may save interactive zoom into its config. Use a disposable copy.
lane_view_config="$(mktemp /tmp/mgeo_lanes_view.XXXXXX.rviz)"
cp "$lane_view_dir/view.rviz" "$lane_view_config"
/opt/ros/jazzy/lib/rviz2/rviz2 -d "$lane_view_config" > /tmp/mgeo_lanes_rviz.log 2>&1 &
lane_view_pid=$!
trap 'kill "$lane_view_pid" 2>/dev/null || true; rm -f "$lane_view_config"' EXIT
/usr/bin/python3 "$lane_view_dir/view.py" "$@"
