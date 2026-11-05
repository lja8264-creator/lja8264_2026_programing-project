#!/usr/bin/env bash
set -eo pipefail
workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
action="${1:-preview}"
[[ $# == 0 ]] || shift
source "$workspace/decision_env.sh"
cd "$workspace"
check_inputs() {
    python3 - <<'PY'
import socket
from pathlib import Path
for port in (9094,2368):
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as probe:
        try:probe.bind(('0.0.0.0',port))
        except OSError:raise SystemExit(f'UDP {port} is already in use. Stop the existing navigation/lidar session before starting another one.')
vendor=Path('vendor/velodyne/root/opt/ros/jazzy')
if not (vendor/'share/velodyne_pointcloud/params/VLP16db.yaml').exists():
    raise SystemExit('Velodyne runtime is missing. Restore vendor/velodyne before launch.')
PY
}
case "$action" in
    preview)
        check_inputs
        exec ./run_lattice_stage1.sh "$@"
        ;;
    drive)
        check_inputs
        # MORAI decision experiments: use the validated-path pipeline without
        # the separate measured-curvature emergency brake/latch. Callers can
        # explicitly restore it with emergency_braking_enabled:=true.
        exec ./run_lattice_follow.sh emergency_braking_enabled:=false "$@"
        ;;
    start|pause)
        service=/mgeo/start
        [[ "$action" != pause ]] || service=/mgeo/stop
        timeout 8s ros2 service call "$service" std_srvs/srv/Trigger '{}' || {
            code=$?
            if [[ $code == 124 ]]; then
                echo 'Service did not respond in 8 seconds. start/pause require drive mode; preview has no vehicle controller.' >&2
            fi
            exit "$code"
        }
        ;;
    stop) exec ./stop_map_obstacles.sh ;;
    status)
        ros2 node list --no-daemon
        timeout 8s ros2 topic echo /planning/decision_status std_msgs/msg/String --once --field data || {
            code=$?
            [[ $code == 124 ]] || exit "$code"
            echo 'No decision status received in 8 seconds.'
        }
        ;;
    build) exec colcon build --symlink-install --packages-up-to morai_bringup "$@" ;;
    rviz) exec rviz2 -d "$workspace/install/morai_bringup/share/morai_bringup/rviz/map_obstacles_3d.rviz" "$@" ;;
    *) echo 'Usage: ./decision.sh [preview|drive|start|pause|stop|status|build|rviz]' >&2; exit 2 ;;
esac
