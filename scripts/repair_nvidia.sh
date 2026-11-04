#!/usr/bin/env bash
# Install the missing Ubuntu NVIDIA modules; no reboot or MORAI restart.
set -euo pipefail
kernel_release=$(uname -r)
if [[ "$kernel_release" != "7.0.0-38-generic" ]]; then
  echo "Kernel changed to $kernel_release; recheck package availability before repair." >&2
  exit 1
fi
sudo apt-get install -y \
  linux-modules-nvidia-595-open-7.0.0-38-generic \
  linux-modules-nvidia-595-open-generic-hwe-24.04
sudo modprobe nvidia
sudo modprobe nvidia_uvm
sudo modprobe nvidia_drm
nvidia-smi
printf '\nDriver loaded. Restart MORAI with NVIDIA offload; an already running simulator keeps its original GPU.\n'
