#!/usr/bin/env bash
set -euo pipefail
session_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
viewer_pid=''
nav_pid=''
cleanup() {
  trap '' INT TERM
  if [[ -n "$nav_pid" ]]; then
    kill -INT "$nav_pid" 2>/dev/null || true
    wait "$nav_pid" 2>/dev/null || true
  fi
  if [[ -n "$viewer_pid" ]]; then
    kill -INT "$viewer_pid" 2>/dev/null || true
    kill -TERM "$viewer_pid" 2>/dev/null || true
    wait "$viewer_pid" 2>/dev/null || true
  fi
}
trap cleanup EXIT
trap 'exit 0' INT TERM
bash "$session_dir/start.sh" &
viewer_pid=$!
bash "$session_dir/navigate.sh" --drive-enabled --speed 50 --corner-speed 30 &
nav_pid=$!
wait -n "$viewer_pid" "$nav_pid"
