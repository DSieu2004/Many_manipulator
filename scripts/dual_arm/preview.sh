#!/usr/bin/env bash
set -e
workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
source /opt/ros/humble/setup.bash
if [[ ! -f "$workspace_dir/install/setup.bash" ]]; then
  echo "Build the workspace first: ./scripts/build.sh" >&2
  exit 1
fi
source "$workspace_dir/install/setup.bash"
export __NV_PRIME_RENDER_OFFLOAD=1
export __GLX_VENDOR_LIBRARY_NAME=nvidia
exec ros2 launch dual_arm_mujoco preview.launch.xml "$@"
