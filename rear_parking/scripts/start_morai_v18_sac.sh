#!/usr/bin/env bash
# Launch MORAI ROS 2 live sensor stack + RViz bay selector + Parking v1.8 Pure SAC (Model C 3.0M) operational controller.
set -eo pipefail

WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$WORKSPACE"

export DISPLAY="${DISPLAY:-:1}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-13}"
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=1
export MKL_NUM_THREADS=1

source /opt/ros/jazzy/setup.bash
source "$WORKSPACE/install/setup.bash"

PARKING_DEPS="$WORKSPACE/rear_parking/.ros-deps/root/opt/ros/jazzy"
if [ -d "$PARKING_DEPS" ]; then
  export AMENT_PREFIX_PATH="$PARKING_DEPS:${AMENT_PREFIX_PATH:-}"
  export LD_LIBRARY_PATH="$PARKING_DEPS/lib:${LD_LIBRARY_PATH:-}"
  export PYTHONPATH="$PARKING_DEPS/lib/python3.12/site-packages:${PYTHONPATH:-}"
fi
export PYTHONPATH="$WORKSPACE/rear_parking/src:${PYTHONPATH:-}"

LAUNCH_RVIZ=true
SAC_ARGS=()
while (($#)); do
  case "$1" in
    --no-rviz) LAUNCH_RVIZ=false; shift ;;
    *) SAC_ARGS+=("$1"); shift ;;
  esac
done

SESSION_DIR="$(mktemp -d "$WORKSPACE/rear_parking/reports/v18_morai_session_XXXXXX")"
echo "[v1.8 MORAI] Session logs: $SESSION_DIR"

OWNED_PIDS=()
cleanup() {
  trap - EXIT INT TERM
  for pid in "${OWNED_PIDS[@]}"; do
    kill -INT -- "-$pid" 2>/dev/null || kill -INT "$pid" 2>/dev/null || true
  done
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

# Start MORAI ROS 2 sensor & map publishers if vehicle_state_publisher is not already running
if ! pgrep -f "morai_vehicle_interface/vehicle_state_publisher" >/dev/null 2>&1; then
  echo "[v1.8 MORAI] Starting MORAI ROS 2 sensor & map inputs (UDP 9094 ego status + UDP 2368 3D LiDAR) ..."
  python3 "$WORKSPACE/tools/morai_sensor_cpu.py" --apply 2>/dev/null || true

  start_bg() {
    local name="$1"; shift
    setsid "$@" > "$SESSION_DIR/${name}.log" 2>&1 &
    OWNED_PIDS+=("$!")
  }

  start_bg vehicle ros2 run morai_vehicle_interface vehicle_state_publisher --ros-args --params-file "$WORKSPACE/src/morai_bringup/config/vehicle.yaml"
  start_bg map ros2 run morai_navigation map_publisher --ros-args -p observed_parking_lines_path:="$WORKSPACE/config/topdown_parking_lines.json"
  start_bg lidar ros2 launch morai_lidar_perception lidar.launch.py start_driver:=true morai_bursts:=true rviz:=false x_max:=40.0 sensor_x:=1.07 sensor_y:=-0.01 sensor_z:=1.33
  start_bg tracked ros2 run morai_lidar_perception map_obstacle_view --ros-args --params-file "$WORKSPACE/src/morai_lidar_perception/config/lidar.yaml"
  start_bg occupancy ros2 run morai_navigation execution_obstacle_bridge --ros-args -p immediate_scan_updates:=true
  sleep 2.0
else
  echo "[v1.8 MORAI] Reusing already-running MORAI ROS 2 sensor & map inputs."
fi

if [ "$LAUNCH_RVIZ" = true ] && ! pgrep -f "rviz2.*rl_parking.rviz" >/dev/null 2>&1; then
  echo "[v1.8 MORAI] Opening RViz bay picker (config/rl_parking.rviz) ..."
  setsid rviz2 -d "$WORKSPACE/config/rl_parking.rviz" > "$SESSION_DIR/rviz.log" 2>&1 &
  OWNED_PIDS+=("$!")
fi

"$WORKSPACE/.venv-parking/bin/python" "$WORKSPACE/rear_parking/tools/run_morai_v18_sac.py" \
  --log-dir "$SESSION_DIR/controller" \
  "${SAC_ARGS[@]}"
