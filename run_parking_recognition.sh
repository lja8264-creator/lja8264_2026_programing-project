#!/usr/bin/env bash
set -eo pipefail
workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec 9>"$workspace/.parking_recognition.lock"
flock -n 9 || { echo 'Parking recognition is already running.'; exit 1; }
export FASTRTPS_DEFAULT_PROFILES_FILE="${FASTRTPS_DEFAULT_PROFILES_FILE:-$workspace/config/fastdds_local.xml}"
source /opt/ros/jazzy/setup.bash
source "$workspace/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-13}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
sensor_file="${PARKING_SENSOR_FILE:-/home/a/Applications/MORAI/MoraiLauncher_Lin/MoraiLauncher_Lin_Data/SaveFile/Sensor/26.R1.H3/parking_sensor_last.json}"
[[ -f "$sensor_file" ]] || { echo "Sensor file not found: $sensor_file (set PARKING_SENSOR_FILE)"; exit 1; }
# Reuse a running viewer, or own a headless receiver for this session only.
camera_pid=''
recognition_pid=''
cleanup() {
    trap - EXIT INT TERM
    [[ -z "$recognition_pid" ]] || kill -INT "$recognition_pid" 2>/dev/null || true
    [[ -z "$camera_pid" ]] || kill -INT "$camera_pid" 2>/dev/null || true
    [[ -z "$recognition_pid" ]] || wait "$recognition_pid" 2>/dev/null || true
    [[ -z "$camera_pid" ]] || wait "$camera_pid" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
if flock -n "$workspace/.parking_camera.lock" true; then
    "$workspace/run_parking_camera.sh" --headless 9>&- &
    camera_pid=$!
fi
/usr/bin/python3 -m morai_camera.parking_detector --sensor-file "$sensor_file" "$@" &
recognition_pid=$!
wait "$recognition_pid"
