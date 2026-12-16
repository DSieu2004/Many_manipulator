#!/usr/bin/env bash
set -e
workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
source /opt/ros/humble/setup.bash
source "$workspace_dir/install/setup.bash"
if [[ ! -f "$workspace_dir/.venv/bin/activate" ]]; then
  echo "Install cuRobo first: ./scripts/setup_curobo.sh" >&2
  exit 1
fi
source "$workspace_dir/.venv/bin/activate"
export __NV_PRIME_RENDER_OFFLOAD=1
export __GLX_VENDOR_LIBRARY_NAME=nvidia
export PYTHONUNBUFFERED=1
exec ros2 launch dual_arm_mujoco sequential.launch.py "report_path:=$workspace_dir/reports/rear_to_front/report.json" "$@"
