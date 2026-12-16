#!/usr/bin/env bash
set -e
workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
source /opt/ros/humble/setup.bash
source "$workspace_dir/install/setup.bash"
source "$workspace_dir/.venv/bin/activate"
export __NV_PRIME_RENDER_OFFLOAD=1
export __GLX_VENDOR_LIBRARY_NAME=nvidia
export PYTHONUNBUFFERED=1
# Each experiment uses a separate DDS domain from the older demonstrations.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-72}"
run_dir="$workspace_dir/reports/assembly/$(date +%Y%m%d_%H%M%S_%N)"
mkdir -p "$run_dir"
export ROS_LOG_DIR="$run_dir/ros"
ln -sfn "$(basename "$run_dir")" "$workspace_dir/reports/assembly/latest"
echo "Assembly recording directory: $run_dir"
exec ros2 launch dual_arm_mujoco assembly.launch.py "output_dir:=$run_dir" "$@" > >(tee "$run_dir/console.log") 2>&1
