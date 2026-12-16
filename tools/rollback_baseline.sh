#!/usr/bin/env bash
# Restore src/ and run_*.sh from a baseline snapshot, then rebuild.
# Usage: rollback [verification/baseline_YYYYMMDD_HHMM]   (default: newest baseline)
set -euo pipefail
cd ~/morai_ws
B=${1:-$(ls -d verification/baseline_* | sort | tail -1)}
[ -f "$B/src.tgz" ] || { echo "no snapshot in $B"; exit 1; }
echo "Restoring from $B"
SAVE=verification/pre_rollback_$(date +%Y%m%d_%H%M%S); mkdir -p "$SAVE"
tar --exclude='__pycache__' -czf "$SAVE/src.tgz" src run_*.sh
echo "Current state saved to $SAVE"
tar -xzf "$B/src.tgz"
source /opt/ros/jazzy/setup.bash
PKGS=$(ls src | grep '^morai_')
colcon build --base-paths src --packages-select $PKGS --allow-overriding $PKGS 2>&1 | tail -3
echo "Rollback done. Now: stop, then run"
