"""Fetch SolidCraft's web build for the studio's Model tab: worldstudio/vendor/solidcraft (276 MB, not in the repository).

    python tools/get_solidcraft.py            download the pinned release, check it, unpack it
    python tools/get_solidcraft.py --zip F    unpack a zip you downloaded yourself (checked the same way)

The release is pinned: its SHA-256 is below (taken from the release's SHA256SUMS.txt, and equal to the file that was
checked by hand). The releases are not signed, so the pin and the release's list are the check: a download that does
not match is refused and nothing is unpacked. The zip is unpacked with every path checked (no absolute path, no ..).
WS_SOLIDCRAFT chooses another folder (the studio reads the same variable).
"""
from __future__ import annotations

import argparse
import hashlib
import os
import shutil
import sys
import tempfile
import urllib.request
import zipfile
from pathlib import Path

VERSION = "0.62.0"
BASE = f"https://github.com/tangency-labs/solidcraft/releases/download/v{VERSION}/"
ZIP = f"solidcraft-web-{VERSION}.zip"
SHA256 = "7b001200cafa7a9c2b7227c6cbebaf0ca48876e858c1766d51d06ec6e7cdeb8e"


def sha256(p: Path) -> str:
    h = hashlib.sha256()
    with p.open("rb") as f:
        while chunk := f.read(1 << 20):
            h.update(chunk)
    return h.hexdigest()


def fetch(url: str, to: Path) -> None:
    with urllib.request.urlopen(url, timeout=60) as r, to.open("wb") as f:  # noqa: S310  (a pinned https URL)
        shutil.copyfileobj(r, f, 1 << 20)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--zip", help="a zip already downloaded")
    a = ap.parse_args()
    dest = Path(os.environ.get("WS_SOLIDCRAFT") or Path(__file__).resolve().parents[1] / "worldstudio" / "vendor" / "solidcraft")
    with tempfile.TemporaryDirectory() as tmp:
        z = Path(a.zip) if a.zip else Path(tmp) / ZIP
        if not a.zip:
            print(f"downloading {BASE + ZIP} (about 107 MB) ...")
            fetch(BASE + ZIP, z)
            sums = Path(tmp) / "SHA256SUMS.txt"
            fetch(BASE + "SHA256SUMS.txt", sums)
            listed = {ln.split()[1].lstrip("*"): ln.split()[0] for ln in sums.read_text().splitlines() if len(ln.split()) == 2}
            if listed.get(ZIP) != SHA256:
                print(f"the release's list says {listed.get(ZIP)} for {ZIP}, this script pins {SHA256}: refusing", file=sys.stderr)
                return 1
        got = sha256(z)
        if got != SHA256:
            print(f"SHA-256 {got} is not the pinned {SHA256}: refusing, nothing unpacked", file=sys.stderr)
            return 1
        print("SHA-256 matches the release's list")
        zf = zipfile.ZipFile(z)
        names = zf.namelist()
        tops = {n.split("/")[0] for n in names}
        strip = f"{next(iter(tops))}/" if len(tops) == 1 and all(n.startswith(next(iter(tops)) + "/") for n in names) else ""
        out = Path(tmp) / "site"
        for info in zf.infolist():
            rel = info.filename[len(strip):] if strip else info.filename
            if not rel or rel.endswith("/"):
                continue
            target = (out / rel).resolve()
            if out.resolve() not in target.parents:
                print(f"unsafe path in the zip: {info.filename}: refusing", file=sys.stderr)
                return 1
            target.parent.mkdir(parents=True, exist_ok=True)
            with zf.open(info) as src, target.open("wb") as dst:
                shutil.copyfileobj(src, dst, 1 << 20)
        if not (out / "index.html").is_file():
            print("no index.html in the zip: refusing", file=sys.stderr)
            return 1
        if dest.exists():
            shutil.rmtree(dest)
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.move(str(out), str(dest))
    print(f"SolidCraft {VERSION} is in {dest}: reload the studio's Model tab")
    return 0


if __name__ == "__main__":
    sys.exit(main())
