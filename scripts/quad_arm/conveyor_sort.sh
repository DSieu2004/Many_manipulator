#!/usr/bin/env bash
# Run the four-arm conveyor sorting cell: belt feeds items, all four arms pick them and drop them into colour bins.
# Options as name:=value: run_seconds:=180  belt_speed:=0.10  spawn_period_s:=3.0  headless:=true  exit_when_done:=true
set -e
workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
source /opt/ros/humble/setup.bash
source "$workspace_dir/install/setup.bash"
source "$workspace_dir/.venv/bin/activate"
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia PYTHONUNBUFFERED=1
run_dir="$workspace_dir/reports/conveyor/$(date +%Y%m%d_%H%M%S)_sorting"
mkdir -p "$run_dir"
ln -sfn "$(basename "$run_dir")" "$workspace_dir/reports/conveyor/latest"
echo "Recording directory: $run_dir"
exec ros2 launch dual_arm_mujoco conveyor_sorting.launch.py "output_dir:=$run_dir" "$@"
