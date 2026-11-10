#!/usr/bin/env bash
# Public parking entry: direct PPO. The historical path follower is opt-in.
set -e
PARKING_SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [ "${1:-}" = --legacy ]; then
  shift
  exec bash "$PARKING_SCRIPT_DIR/run_morai_parking_legacy.sh" "$@"
fi
exec bash "$PARKING_SCRIPT_DIR/run_morai_ppo.sh" "$@"
