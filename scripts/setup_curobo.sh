#!/usr/bin/env bash
set -euo pipefail
workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$workspace_dir"
if [[ ! -f .venv/bin/python ]]; then
  /usr/bin/python3 -m venv --system-site-packages .venv
fi
env_python="$workspace_dir/.venv/bin/python"
"$env_python" -m pip install 'pip==26.2.2' 'setuptools==79.0.1' 'setuptools_scm==8.3.1' 'packaging==26.3' wheel
"$env_python" -m pip install 'numpy==1.26.4' 'torch==2.5.1' 'mujoco==3.17.0' ninja 'warp-lang==1.18.0' 'cuda-core[cu12]==0.7.0' 'pyqtgraph==0.13.7'
if [[ ! -f .deps/curobo-0.8.0/pyproject.toml ]]; then
  mkdir -p .deps
  curl -fLsS --retry 3 https://codeload.github.com/NVlabs/curobo/tar.gz/refs/tags/v0.8.0 -o .deps/curobo-v0.8.0.tar.gz
  tar -xzf .deps/curobo-v0.8.0.tar.gz -C .deps
fi
# Editable installation is needed because the upstream wheel omits YAML task configs.
# GitHub release archives have no .git metadata for setuptools_scm.
SETUPTOOLS_SCM_PRETEND_VERSION_FOR_NVIDIA_CUROBO=0.8.0 "$env_python" -m pip install --no-build-isolation -e '.deps/curobo-0.8.0[cu12]'
"$env_python" -c 'import curobo, torch; assert torch.cuda.is_available(); print("cuRobo", curobo.__version__, "GPU:", torch.cuda.get_device_name(0))'
