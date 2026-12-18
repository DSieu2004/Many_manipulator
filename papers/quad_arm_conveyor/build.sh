#!/usr/bin/env bash
# Build the international four-arm conveyor sorting research paper.
set -euo pipefail
workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
engine="$workspace_dir/.deps/tectonic-0.17.0/tectonic"
mkdir -p "$workspace_dir/papers/quad_arm_conveyor/build"
cd "$workspace_dir/papers/quad_arm_conveyor"
"$engine" --synctex --keep-logs --outdir build four_arm_conveyor_sorting_paper.tex
