#!/usr/bin/env bash
# Build this package (and the scene package it needs, when that is not installed yet).
set -e
workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd)"
source /opt/ros/humble/setup.bash
cd "$workspace"
[ -f install/dual_arm_mujoco/share/dual_arm_mujoco/models/conveyor_scene.xml ] || ./scripts/build.sh
source install/setup.bash
colcon build --symlink-install --packages-select four_arm_sorting --cmake-args -DCMAKE_BUILD_TYPE=Release
