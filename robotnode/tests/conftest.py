import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))  # the package, uninstalled
os.environ.setdefault("ROBOTNODE_GPU", "0")   # the simulations on the processor; the graphics card has a test of its own
