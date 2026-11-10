#!/usr/bin/env bash
# Mapped multi-bay parking. Default mode never commands the vehicle.
set -e
PARKING_ACTIVE=false
PARKING_TARGET=auto
PARKING_LIST=false
PARKING_PAINT_ARGS=()
PARKING_CATALOG=rear_parking/reports/ppo_setup_v1/catalog/catalog.json
while [ "$#" -gt 0 ]; do
  case "$1" in
    --active) PARKING_ACTIVE=true; shift ;;
    --target|--catalog)
      if [ "$#" -lt 2 ]; then echo 'Option requires a value'; exit 2; fi
      if [ "$1" = --target ]; then PARKING_TARGET="$2"; else PARKING_CATALOG="$2"; fi
      shift 2 ;;
    --list-targets) PARKING_LIST=true; shift ;;
    --strict-paint) PARKING_PAINT_ARGS=(--strict-paint); shift ;;
    --help|-h)
      echo 'Usage: run_morai_parking.sh [--target auto|angled_XX] [--active] [--list-targets] [--strict-paint]'
      echo 'Default: nearest validated mapped bay with a feasible clear observed path; no commands.'
      echo '--active: drive only after per-bay policy, full 2D replay and fresh live checks.'
      echo 'Requires measured ROS inputs. Already parked: no commands. Unknown space is not certified free.'
      exit 0 ;;
    *) echo 'Unknown option. Use --help.'; exit 2 ;;
  esac
done
PARKING_TASK_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$PARKING_TASK_ROOT"
source /opt/ros/jazzy/setup.bash
source "$PARKING_TASK_ROOT/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-13}" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
if [ "$PARKING_LIST" = true ]; then
  exec .venv-parking/bin/python -m parking_rl.morai_targets list --catalog "$PARKING_CATALOG"
fi
mkdir -p rear_parking/reports
PARKING_RUN="$(mktemp -d rear_parking/reports/morai_run_XXXXXX)"
printf '지정한 목표: %s\n' "$PARKING_TARGET"
printf 'Run results: %s\n' "$PARKING_TASK_ROOT/$PARKING_RUN"
.venv-parking/bin/python rear_parking/tools/capture_rviz_parking.py --seconds 6 --with-obstacles --output "$PARKING_RUN/snapshot.json"
.venv-parking/bin/python -m parking_rl.morai_target_select --catalog "$PARKING_CATALOG" --target "$PARKING_TARGET" --snapshot "$PARKING_RUN/snapshot.json" --output "$PARKING_RUN/selection" "${PARKING_PAINT_ARGS[@]}"
if [ -f "$PARKING_RUN/selection/already_parked.json" ]; then
  echo '이미 선택된 목표 칸에 정차해 있습니다. 차량 명령을 보내지 않았습니다.'
  exit 0
fi
PARKING_REPORT="$(cat "$PARKING_RUN/selection/selected_report.txt")"
PARKING_TRAJECTORY="$(cat "$PARKING_RUN/selection/selected_trajectory.txt")"
.venv-parking/bin/python -m parking_rl.morai_live --report "$PARKING_REPORT" --trajectory "$PARKING_TRAJECTORY" --seconds 4 --output "$PARKING_RUN/shadow"
if [ "$PARKING_ACTIVE" = false ]; then
  echo '무구동 검증 완료. 실제 주행은 --active 옵션으로 실행합니다.'
  exit 0
fi
exec .venv-parking/bin/python -m parking_rl.morai_live --active --report "$PARKING_REPORT" --trajectory "$PARKING_TRAJECTORY" --seconds 200 --output "$PARKING_RUN/active"
