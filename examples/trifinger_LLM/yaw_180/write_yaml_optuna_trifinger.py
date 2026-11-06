#!/usr/bin/env python3
"""Task entry point; implementation is shared by both Trifinger examples."""
from pathlib import Path
import runpy
import sys

shared = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(shared))
sys.argv[1:1] = ["--task=yaw_180"]
runpy.run_path(str(shared / "write_yaml_optuna_trifinger.py"), run_name="__main__")
