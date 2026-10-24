#!/usr/bin/env bash
set -eo pipefail
transfer_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$transfer_dir/env.sh"
# Separate from existing MGeo/Autoware sessions. No synthetic odometry here.
export ROS_DOMAIN_ID=87
drive_args=()
show_rviz=true
for arg in "$@"; do
 case "$arg" in
 --drive-enabled) drive_args+=("$arg");;
 --no-rviz) show_rviz=false;;
 *) echo "Unknown argument: $arg" >&2; exit 2;;
 esac
done
# Preserve the run record; close.sh only signals this launcher after checking identity.
printf '{"pid":%s,"drive_enabled":%s}\n' "$$" "$(if (( ${#drive_args[@]} )); then echo true; else echo false; fi)" > "$transfer_dir/running.json"
pids=()
cleanup(){ for pid in "${pids[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done; wait || true; }
trap cleanup EXIT
trap 'exit 130' INT TERM
ros2 launch "$transfer_dir/planning.launch.py" & pids+=("$!")
python3 "$transfer_dir/status_bridge.py" & pids+=("$!")
python3 "$transfer_dir/preview.py" & pids+=("$!")
ros2 launch "$transfer_dir/control.launch.py" & pids+=("$!")
python3 "$transfer_dir/control_bridge.py" "${drive_args[@]}" & pids+=("$!")
if $show_rviz; then rviz2 -d "$transfer_dir/preview.rviz" & pids+=("$!"); fi
wait -n "${pids[@]}"
