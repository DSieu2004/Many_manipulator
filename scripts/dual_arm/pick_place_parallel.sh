#!/usr/bin/env bash
set -e
workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
source /opt/ros/humble/setup.bash
source "$workspace_dir/install/setup.bash"
source "$workspace_dir/.venv/bin/activate"
export __NV_PRIME_RENDER_OFFLOAD=1
export __GLX_VENDOR_LIBRARY_NAME=nvidia
export PYTHONUNBUFFERED=1
run_dir="$workspace_dir/reports/parallel_signals/$(date +%Y%m%d_%H%M%S_%N)"
mkdir -p "$run_dir"
ln -sfn "$(basename "$run_dir")" "$workspace_dir/reports/parallel_signals/latest"
echo "Recording directory: $run_dir"
exec ros2 launch dual_arm_mujoco parallel.launch.py "output_dir:=$run_dir" "$@"
