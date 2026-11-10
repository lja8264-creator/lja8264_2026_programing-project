#!/usr/bin/env bash
# Starts measured inputs and a DISABLED road sender. Never enables parking motion.
set -e
PARKING_TASK_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$PARKING_TASK_ROOT"
exec 9>"$PARKING_TASK_ROOT/.lidar.lock"
if ! flock -n 9; then
  echo 'Navigation/LiDAR inputs already own the pipeline; keep the existing inputs.' >&2
  exit 1
fi
source /opt/ros/jazzy/setup.bash
source "$PARKING_TASK_ROOT/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-13}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
if ! python3 "$PARKING_TASK_ROOT/tools/morai_sensor_cpu.py" --apply; then
  printf 'MORAI sensor CPU budget could not be applied; inspect input timing.\n' >&2
fi
PARKING_DEPS="$PARKING_TASK_ROOT/rear_parking/.ros-deps/root/opt/ros/jazzy"
if [ -d "$PARKING_DEPS" ]; then
  export AMENT_PREFIX_PATH="$PARKING_DEPS:$AMENT_PREFIX_PATH"
  export LD_LIBRARY_PATH="$PARKING_DEPS/lib:$LD_LIBRARY_PATH"
  export PYTHONPATH="$PARKING_DEPS/lib/python3.12/site-packages:$PYTHONPATH"
fi
ros2 pkg prefix velodyne_pointcloud >/dev/null
.venv-parking/bin/python - <<'PY'
import socket
from parking_rl.morai_live import command_processes
if command_processes():raise SystemExit('Existing command sender found; do not start duplicate inputs.')
for port in [9094,2368]:
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        try:sock.bind(('0.0.0.0',port))
        except OSError:raise SystemExit(f'UDP {port} already in use; keep the existing input stack.')
PY
PARKING_INPUT_LOG="${1:?Specify a NEW log directory}"
if [ -e "$PARKING_INPUT_LOG" ]; then echo 'Use a new log directory'; exit 2; fi
mkdir -p "$PARKING_INPUT_LOG"
PARKING_PIDS=()
parking_cleanup() {
  trap - EXIT INT TERM
  for task_pid in "${PARKING_PIDS[@]}"; do kill -INT -- "-$task_pid" 2>/dev/null || true; done
  wait || true
}
trap parking_cleanup EXIT INT TERM
parking_start() {
  local task_label="$1"; shift
  setsid "$@" > "$PARKING_INPUT_LOG/$task_label.log" 2>&1 &
  PARKING_PIDS+=("$!")
}
parking_start vehicle ros2 run morai_vehicle_interface vehicle_state_publisher --ros-args --params-file src/morai_bringup/config/vehicle.yaml
parking_start map ros2 run morai_navigation map_publisher --ros-args -p observed_parking_lines_path:="$PARKING_TASK_ROOT/config/topdown_parking_lines.json"
parking_start disabled_sender ros2 run morai_vehicle_interface vehicle_command_bridge --ros-args --params-file src/morai_bringup/config/vehicle.yaml -p drive_enabled:=false
parking_start lidar ros2 launch morai_lidar_perception lidar.launch.py start_driver:=true morai_bursts:=true rviz:=false x_max:=90.0
parking_start tracked ros2 run morai_lidar_perception map_obstacle_view --ros-args --params-file src/morai_lidar_perception/config/lidar.yaml
parking_start occupancy ros2 run morai_navigation execution_obstacle_bridge --ros-args -p immediate_scan_updates:=true
printf 'Read-only parking inputs started, ROS_DOMAIN_ID=%s. Ctrl+C stops only these processes.\n' "$ROS_DOMAIN_ID"
wait -n "${PARKING_PIDS[@]}"
