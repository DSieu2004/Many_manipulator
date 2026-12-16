#!/usr/bin/env bash
set -e
workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
cd "$workspace_dir"
colcon build --symlink-install --packages-select dual_arm_mujoco --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
