"""The NVIDIA driver a CUDA program finds in WSL. Windows' driver is in /usr/lib/wsl/lib; a Linux driver package installed beside it puts its
own libcuda.so on the system's path, which sees no card, and Warp (Steel, MuJoCo Warp) opens that one. The loader reads LD_LIBRARY_PATH only
when a program starts: a child is given driver_env(), and a program already running starts itself again (use_wsl_driver)."""

from __future__ import annotations

import os
import sys
from pathlib import Path

WSL = "/usr/lib/wsl/lib"


def driver_env(env=None) -> dict:
    """env (default: this program's) with Windows' driver first, in WSL; elsewhere as it is."""
    env = dict(os.environ if env is None else env)
    paths = [x for x in env.get("LD_LIBRARY_PATH", "").split(os.pathsep) if x]
    if Path(WSL, "libcuda.so.1").exists() and WSL not in paths:
        env["LD_LIBRARY_PATH"] = os.pathsep.join([WSL, *paths])
    return env


def use_wsl_driver() -> None:
    """Called by a command that needs the card, before it opens anything: the same command again (the same process id) with driver_env(),
    when that differs. Once: the new one finds nothing to change."""
    env = driver_env()
    if env.get("LD_LIBRARY_PATH") != os.environ.get("LD_LIBRARY_PATH"):
        sys.stdout.flush()
        sys.stderr.flush()
        os.execve(sys.executable, [sys.executable, *sys.orig_argv[1:]], env)
