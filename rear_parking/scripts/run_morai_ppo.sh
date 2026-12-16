#!/usr/bin/env bash
# PPO directly controls steering/speed; no geometric parking path is generated.
set -euo pipefail
PARKING_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$PARKING_ROOT"
# ROS setup scripts may reference unset variables.
set +u
source /opt/ros/jazzy/setup.bash
source "$PARKING_ROOT/install/setup.bash"
set -u
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-13}" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
PARKING_PPO_TARGET=angled_04
read -r PARKING_PPO_BUNDLE PARKING_PPO_CONFIG < <(
  .venv-parking/bin/python -c 'from parking_rl.policy_deployment import DEFAULT_PPO_BUNDLE,DEFAULT_PPO_CONFIG; print(DEFAULT_PPO_BUNDLE,DEFAULT_PPO_CONFIG)'
)
PARKING_PPO_ACTIVE=()
PARKING_PPO_PREPARE=()
PARKING_PPO_CAPTURE=()
PARKING_PPO_LIST=false
PARKING_PPO_LIST_ALL=false
while (($#)); do
  case "$1" in
    --active) PARKING_PPO_ACTIVE=(--active); PARKING_PPO_PREPARE=(--online); PARKING_PPO_CAPTURE=(--until-ready); shift ;;
    --list-targets) PARKING_PPO_LIST=true; shift ;;
    --list-all-targets) PARKING_PPO_LIST=true; PARKING_PPO_LIST_ALL=true; shift ;;
    --target) PARKING_PPO_TARGET="$2"; shift 2 ;;
    --bundle) PARKING_PPO_BUNDLE="$2"; shift 2 ;;
    --config) PARKING_PPO_CONFIG="$2"; shift 2 ;;
    --help|-h)
      echo 'Usage: run_morai_ppo.sh [--active] [--target angled_04] [--bundle CHECKPOINT_OR_RUN] [--config CONFIG] [--list-targets|--list-all-targets]'
      echo 'Default performs a read-only live check. --active attempts MORAI parking with PPO alone.'
      echo 'Experimental: parking success is not guaranteed; boundary/obstacle/freshness/gear guards remain active.'
      exit 0 ;;
    *) echo "Unknown option: $1" >&2; exit 2 ;;
  esac
done
if [ "$PARKING_PPO_LIST" = true ]; then
  .venv-parking/bin/python - "$PARKING_PPO_CONFIG" "$PARKING_PPO_LIST_ALL" <<'PYLIST'
import sys,yaml
c=yaml.safe_load(open(sys.argv[1]))
ids=c['direct_ppo'].get('target_ids',[c['direct_ppo'].get('target_id','angled_04')])
if sys.argv[2]=='true':
    for bay in c['layout']['bays']:print(bay['id'], 'SELECTABLE' if bay['id'] in ids else 'BLOCKED', bay.get('catalog_reason',''))
else:print('\n'.join(ids))
PYLIST
  exit 0
fi
if [ "$PARKING_PPO_TARGET" = auto ]; then
  echo 'PPO direct mode requires a target: use RViz picking or --target angled_XX. --list-targets lists configured bays.' >&2
  exit 2
fi
PARKING_PPO_LOG="$(mktemp -d rear_parking/reports/ppo_morai_XXXXXX)"
echo "PPO trial logs: $PARKING_PPO_LOG"
.venv-parking/bin/python rear_parking/tools/capture_rviz_parking.py --seconds 6 --with-obstacles --output "$PARKING_PPO_LOG/snapshot.json" "${PARKING_PPO_CAPTURE[@]}"
if ((${#PARKING_PPO_ACTIVE[@]})); then
  .venv-parking/bin/python -m parking_rl.direct_session --active --config "$PARKING_PPO_CONFIG" --bundle "$PARKING_PPO_BUNDLE" \
    --snapshot "$PARKING_PPO_LOG/snapshot.json" --target "$PARKING_PPO_TARGET" --output "$PARKING_PPO_LOG/active" --seconds 120
  exit
fi
.venv-parking/bin/python -m parking_rl.direct_live --config "$PARKING_PPO_CONFIG" --bundle "$PARKING_PPO_BUNDLE" \
  --snapshot "$PARKING_PPO_LOG/snapshot.json" --target "$PARKING_PPO_TARGET" --output "$PARKING_PPO_LOG/prepared" "${PARKING_PPO_PREPARE[@]}"
.venv-parking/bin/python -m parking_rl.morai_live --report "$PARKING_PPO_LOG/prepared/report.json" \
  --trajectory "$PARKING_PPO_LOG/prepared/trajectory.json" --seconds 4 --output "$PARKING_PPO_LOG/shadow"
if ((${#PARKING_PPO_ACTIVE[@]})); then
  .venv-parking/bin/python -m parking_rl.morai_live --active --report "$PARKING_PPO_LOG/prepared/report.json" \
    --trajectory "$PARKING_PPO_LOG/prepared/trajectory.json" --seconds 120 --output "$PARKING_PPO_LOG/active"
fi
