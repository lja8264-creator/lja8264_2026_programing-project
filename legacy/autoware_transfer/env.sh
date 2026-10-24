#!/usr/bin/env bash
transfer_env_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$transfer_env_dir/../autoware_runtime/env.sh"
export LD_LIBRARY_PATH="$transfer_env_dir/../autoware_runtime/root/opt/ros/jazzy/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH"
transfer_control_prefix="$transfer_env_dir/control_runtime/root/opt/ros/jazzy"
if [[ -d "$transfer_control_prefix" ]]; then
 export AMENT_PREFIX_PATH="$transfer_control_prefix:$AMENT_PREFIX_PATH"
 export LD_LIBRARY_PATH="$transfer_control_prefix/lib:$transfer_control_prefix/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH"
 export PYTHONPATH="$transfer_control_prefix/lib/python3.12/site-packages:$PYTHONPATH"
fi
unset transfer_env_dir transfer_control_prefix
