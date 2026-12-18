#!/usr/bin/env bash
# Run the four-arm sorting cell in a window, in real time. Options as name:=value, e.g.
#   belt_speed:=0.2  spawn_period_s:=1.2  seed:=3  headless:=true  run_seconds:=120.0  record_directory:=$PWD/reports/four_arm_sorting/run1
set -e
workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd)"
source /opt/ros/humble/setup.bash
source "$workspace/install/setup.bash"
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
exec ros2 launch four_arm_sorting sorting.launch.py "$@"
