#!/usr/bin/env bash
set -euo pipefail
workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
mujoco_version=3.17.0
menagerie_commit=f3b6013629c7b94f8ee93fd977b161fa8350f9bc
archive="mujoco-${mujoco_version}-linux-x86_64.tar.gz"
release_url="https://github.com/google-deepmind/mujoco/releases/download/${mujoco_version}"
mkdir -p "$workspace_dir/.deps"
cd "$workspace_dir/.deps"
if [[ ! -f "mujoco-${mujoco_version}/include/mujoco/mujoco.h" ]]; then
  curl -fLsS --retry 3 "$release_url/$archive" -o "$archive"
  curl -fLsS --retry 3 "$release_url/$archive.sha256" -o "$archive.sha256"
  sha256sum -c "$archive.sha256"
  tar -xzf "$archive"
fi
vendor_dir="$workspace_dir/src/dual_arm_mujoco/models/vendor"
mkdir -p "$vendor_dir"
while IFS= read -r model_file; do
  if [[ ! -f "$vendor_dir/$model_file" ]]; then
    mkdir -p "$vendor_dir/$(dirname "$model_file")"
    curl -fLsS --retry 3 "https://raw.githubusercontent.com/google-deepmind/mujoco_menagerie/$menagerie_commit/$model_file" -o "$vendor_dir/$model_file.part"
    mv "$vendor_dir/$model_file.part" "$vendor_dir/$model_file"
  fi
done < "$workspace_dir/scripts/model_files.txt"
cd "$vendor_dir"
sha256sum -c "$workspace_dir/scripts/model_sha256.txt"
echo "MuJoCo SDK and original Menagerie models are ready."
