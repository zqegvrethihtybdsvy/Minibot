"""Paths and loaders for the existing Raspberry Pi project."""

from pathlib import Path
import importlib.util
import sys


ROOT = Path(__file__).resolve().parent.parent
# Support the Pi folder layout, including the EKF's top-level PID import.
if (ROOT / "motion" / "PID.py").is_file():
    sys.path.insert(0, str(ROOT / "motion"))


def load_project_module(name, relative):
    path = ROOT / relative
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module
