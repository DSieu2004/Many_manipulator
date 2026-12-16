#!/usr/bin/env python3
"""Remove old workspace experiment/build logs, preserving the latest assembly run."""
from pathlib import Path
import json
import sys
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/dual_arm_mujoco/planner'))
from run_retention import prune_old_runs
if __name__=='__main__':
    current=(ROOT/'reports/assembly/latest').resolve()
    print(json.dumps(prune_old_runs(current),indent=2))
