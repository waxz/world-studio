"""Starts the hardware emulator (dryrun/src/dryrun/backends/emulator.py) from the MuJoCo venv, where neither the
studio nor the dryrun package is installed: both are put on the path from this repository.

    python -I robot_emulator.py --config emulator.json --port 5555
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))  # the studio package (it puts dryrun/src on the path)

import studio  # noqa: E402,F401
from dryrun.backends.emulator import main  # noqa: E402

if __name__ == "__main__":
    main()
