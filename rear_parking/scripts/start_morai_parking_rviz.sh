#!/usr/bin/env bash
# Dedicated RViz goal topic. No road /goal_pose input is forwarded.
set -e
PARKING_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$PARKING_ROOT"
source /opt/ros/jazzy/setup.bash
source "$PARKING_ROOT/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-13}" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
PARKING_RVIZ_MODE=(--ppo-only)
case "${1:-}" in
  --active) PARKING_RVIZ_MODE=(--ppo-active) ;;
  --legacy-active) PARKING_RVIZ_MODE=(--legacy-active) ;;
  --pick-only) PARKING_RVIZ_MODE=(--pick-only) ;;
  --ppo-only) PARKING_RVIZ_MODE=(--ppo-only) ;;
  --ppo-active) PARKING_RVIZ_MODE=(--ppo-active) ;;
  --help|-h)
    echo 'Usage: start_morai_parking_rviz.sh [--active|--pick-only|--ppo-only|--ppo-active|--legacy-active]'
    echo 'RViz: 2D Goal Pose, click and drag inside a CYAN bay. GREEN means selected.'
    echo 'Default: PPO-only preview. --active: direct PPO parking attempt with safety guards.'
    echo '--ppo-active attempts MORAI parking with PPO only and keeps stop guards active.'
    echo '--ppo-only previews the latest direct PPO checkpoint from the captured pose; no planner, no vehicle commands.'
    echo 'Ctrl+C closes only this RViz and cancels its own parking job.'; exit 0 ;;
  '') ;;
  *) echo 'Unknown option. Use --help.'; exit 2 ;;
esac
# Reapply after a MORAI restart; the helper validates process/thread identities.
# It never changes vehicle controls, sensor timestamps, or deskew tolerances.
if ! python3 "$PARKING_ROOT/tools/morai_sensor_cpu.py" --apply; then
  printf 'MORAI sensor CPU budget could not be applied; inspect input timing.\n' >&2
fi
PARKING_RVIZ_LOG="$(mktemp -d rear_parking/reports/rviz_parking_XXXXXX)"
echo "RViz parking logs: $PARKING_RVIZ_LOG"
.venv-parking/bin/python -m parking_rl.morai_rviz --output "$PARKING_RVIZ_LOG/selector" "${PARKING_RVIZ_MODE[@]}" > "$PARKING_RVIZ_LOG/selector.log" 2>&1 &
PARKING_SELECTOR_PID=$!
rviz2 -d "$PARKING_ROOT/config/rl_parking.rviz" > "$PARKING_RVIZ_LOG/rviz.log" 2>&1 &
PARKING_RVIZ_PID=$!
parking_rviz_cleanup() {
  trap - EXIT INT TERM
  kill -INT "$PARKING_SELECTOR_PID" 2>/dev/null || true
  kill -INT "$PARKING_RVIZ_PID" 2>/dev/null || true
  wait "$PARKING_SELECTOR_PID" 2>/dev/null || true
  wait "$PARKING_RVIZ_PID" 2>/dev/null || true
}
trap parking_rviz_cleanup EXIT INT TERM
wait -n "$PARKING_SELECTOR_PID" "$PARKING_RVIZ_PID"
