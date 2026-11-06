#!/usr/bin/env python3

# python3 examples/trifinger_LLM/pivot/optuna_trifinger.py

"""Task entry point; implementation is shared by both Trifinger examples."""
from pathlib import Path
import runpy
import sys

shared = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(shared))
sys.argv[1:1] = ["--task=pivot"]
runpy.run_path(str(shared / "optuna_trifinger.py"), run_name="__main__")
