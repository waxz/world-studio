"""The robots the run loop can drive. A driver is picked by the spec's `hardware.driver`:

  tcp, emulator   backends/tcp.py: a bridge on the robot speaking JSON lines over TCP (the emulator speaks it too)
  python          backends/user.py: a class of yours around the robot's SDK

backends/base.py: the Driver interface and Paced, the run loop's backend on a driver (calibration, joint map,
one tick per dt on the wall clock).
"""

from __future__ import annotations

from pathlib import Path

from dryrun.backends.base import DriverError, HardwareBackend, Paced
from dryrun.backends.tcp import TcpDriver
from dryrun.backends.user import python_driver

__all__ = ["DriverError", "HardwareBackend", "Paced", "TcpDriver", "make_driver", "python_driver"]


def make_driver(hw, folder: Path):
    if hw.driver in ("tcp", "emulator"):
        return TcpDriver(hw.host, hw.port, hw.timeout)
    if not hw.module or not hw.cls:
        raise DriverError("hardware.driver python needs module (a .py file) and cls (the class in it)")
    return python_driver(hw.module, hw.cls, hw.args, folder)
