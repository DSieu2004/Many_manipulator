#!/usr/bin/env bash
# Open the four-arm conveyor sorting cell in MuJoCo with the belt running (arms hold HOME).
# Options as name:=value, e.g.  belt_speed:=0.2  spawn_period_s:=2.0  headless:=true  record_directory:=$PWD/reports/conveyor/x
set -e
workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
source /opt/ros/humble/setup.bash
source "$workspace_dir/install/setup.bash"
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
scene="$(ros2 pkg prefix dual_arm_mujoco)/share/dual_arm_mujoco/models/conveyor_scene.xml"
params=()
for arg in "$@"; do params+=(-p "$arg"); done
exec ros2 run dual_arm_mujoco mujoco_viewer --ros-args -p scene_path:="$scene" -p paused:=false \
  -p control_enabled:=true -p parallel_control:=true -p joint_controller:=smc "${params[@]}"
