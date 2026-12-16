#!/usr/bin/env bash
set -euo pipefail
workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
engine="$workspace_dir/.deps/tectonic-0.17.0/tectonic"
if [[ ! -x "$engine" ]]; then
  echo 'Thiếu Tectonic. Xem papers/dual_arm_assembly/README.md để cài hoặc chọn XeLaTeX.' >&2
  exit 1
fi
mkdir -p "$workspace_dir/papers/dual_arm_assembly/build"
cd "$workspace_dir/papers/dual_arm_assembly"
exec "$engine" --synctex --keep-logs --outdir build dual_arm_report.tex
