#!/usr/bin/env bash
set -eo pipefail
workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export FASTRTPS_DEFAULT_PROFILES_FILE="${FASTRTPS_DEFAULT_PROFILES_FILE:-$workspace/config/fastdds_local.xml}"
source /opt/ros/jazzy/setup.bash
source "$workspace/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-13}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
exec 7>"$workspace/.lane_camera1.lock"
if ! flock -n 7; then
  echo '1번 카메라 차선인식이 이미 실행 중입니다.' >&2
  exit 1
fi
start_camera=$(python3 - <<'PY'
import errno,socket
with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as probe:
    try:probe.bind(('0.0.0.0',9092))
    except OSError as error:
        if error.errno!=errno.EADDRINUSE:raise
        print('false')
    else:print('true')
PY
)
if [[ "$start_camera" == false ]]; then
  echo 'UDP 9092가 사용 중이므로 기존 /camera/image_raw 수신 영상을 사용합니다.'
fi
exec ros2 launch morai_camera lane_camera1.launch.py "start_camera:=$start_camera" "$@"
