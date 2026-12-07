"""Robot Studio."""

import sys as _sys
from pathlib import Path as _Path

__version__ = "0.0.1"

# The standalone dry-run package (dryrun/ in this repository): used from here without installing it, as the workers
# use the studio package from their own venvs. An installed `dryrun` of another version is shadowed by this one.
_DRYRUN = _Path(__file__).resolve().parents[1] / "dryrun" / "src"
if _DRYRUN.is_dir() and str(_DRYRUN) not in _sys.path:
    _sys.path.insert(1, str(_DRYRUN))
