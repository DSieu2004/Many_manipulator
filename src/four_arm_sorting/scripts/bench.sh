#!/usr/bin/env bash
# Headless runs, faster than real time, several at once:
#   bench.sh SECONDS OUTPUT_DIR speed:period:seed [speed:period:seed ...]
#   bench.sh 600 reports/four_arm_sorting/acceptance 0.15:1.5:1 0.15:1.5:2 0.15:1.5:3
set -e
[ $# -ge 3 ] || { sed -n 2,4p "$0"; exit 2; }
workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd)"
install="$workspace/install"
scene="$install/dual_arm_mujoco/share/dual_arm_mujoco/models/conveyor_scene.xml"
seconds=$1 out=$2; shift 2
mkdir -p "$out"
pids=()
for run in "$@"; do
  IFS=: read -r speed period seed <<<"$run"
  "$install/four_arm_sorting/lib/four_arm_sorting/sorting_bench" --scene "$scene" --seconds "$seconds" --belt-speed "$speed" \
    --spawn-period "$period" --seed "$seed" --summary "$out/v${speed}_p${period}_s${seed}.json" >/dev/null &
  pids+=($!)
done
for pid in "${pids[@]}"; do wait "$pid"; done
python3 - "$out" <<'P'
import glob, json, os, sys
print(f"{'run':24}{'spawned':>8}{'right':>7}{'wrong':>7}{'reject':>7}{'dropped':>8}{'missed':>7}{'contact':>8}{'items/min':>10}  per arm")
for f in sorted(glob.glob(os.path.join(sys.argv[1], 'v*.json'))):
    s = json.load(open(f))
    print(f"{os.path.basename(f)[:-5]:24}{s['spawned']:8}{s['sorted_right']:7}{s['sorted_wrong']:7}{s['rejected']:7}{s['dropped']:8}"
          f"{s['missed']:7}{s['robot_contact_steps']:8}{s['items_per_min']:10.1f}  {s['per_arm']}")
P
