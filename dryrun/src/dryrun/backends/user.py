"""A driver of your own: a class around the robot's SDK in a .py file (spec `hardware: {driver: python, module, cls,
args}`), with connect, read, command, damp and close as in backends/base.py.
"""

from __future__ import annotations

import importlib.util
from pathlib import Path

from dryrun.backends.base import DriverError


def python_driver(module: str, cls: str, args: dict, folder: Path):
    """An instance of your driver class, from a .py file (relative to the spec's folder)."""
    path = (folder / module).expanduser()
    spec = importlib.util.spec_from_file_location(f"dryrun_driver_{path.stem}", path)
    if spec is None or spec.loader is None:
        raise DriverError(f"cannot load the driver {path}")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return getattr(mod, cls)(**(args or {}))
