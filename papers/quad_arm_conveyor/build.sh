#!/usr/bin/env bash
# Build both versions of the conveyor paper: conveyor_report.tex (vi) and conveyor_report_en.tex (en).
set -euo pipefail
workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
engine="$workspace_dir/.deps/tectonic-0.17.0/tectonic"
mkdir -p "$workspace_dir/papers/quad_arm_conveyor/build"
cd "$workspace_dir/papers/quad_arm_conveyor"
for doc in conveyor_report.tex conveyor_report_en.tex; do
  "$engine" --synctex --keep-logs --outdir build "$doc"
done
