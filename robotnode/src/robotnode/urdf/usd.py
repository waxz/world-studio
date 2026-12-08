"""A URDF as USD for Isaac Sim, through NVIDIA's urdf-usd-converter (the engine of Isaac Sim 6's URDF importer),
converted once per URDF and mesh files and cached in ~/.cache/robotnode/isaac/.
"""

from __future__ import annotations

import hashlib
import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

from robotnode.urdf.uri import referenced_packages, resolve_uri

CACHE = Path(os.environ.get("XDG_CACHE_HOME", "~/.cache")).expanduser() / "robotnode" / "isaac"
CONVERTER_VERSION = 1


def convert_urdf(path: Path) -> Path:
    """USD entry file of a URDF, converted once per URDF and mesh files. The converter runs as a subprocess: its
    USD library (usd-exchange) must not meet Isaac Sim's in this process."""
    import subprocess
    from importlib.metadata import version as v

    packages = referenced_packages(path)
    files = [path]
    for m in ET.parse(path).getroot().iter("mesh"):
        try:
            files.append(resolve_uri(m.get("filename", ""), path.parent, packages))
        except FileNotFoundError:
            pass
    h = hashlib.sha1(f"v{CONVERTER_VERSION}:{v('urdf-usd-converter')}".encode())
    for f in sorted(set(files)):
        st = f.stat() if f.exists() else None
        h.update(f"{f}:{st.st_size if st else -1}:{st.st_mtime_ns if st else -1}".encode())
    out = CACHE / h.hexdigest()[:16]
    entries = sorted(out.glob("*.usda")) if out.exists() else []
    if entries:
        return entries[0]
    out.mkdir(parents=True, exist_ok=True)
    cmd = [sys.executable, "-m", "urdf_usd_converter", str(path), str(out)]
    for n, p in packages.items():
        cmd += ["--package", f"{n}={p}"]
    r = subprocess.run(cmd, capture_output=True, text=True)
    entries = sorted(out.glob("*.usda"))
    if r.returncode != 0 or not entries:
        raise RuntimeError(f"urdf-usd-converter failed on {path}: {(r.stderr or r.stdout).strip()[-800:]}")
    return entries[0]
