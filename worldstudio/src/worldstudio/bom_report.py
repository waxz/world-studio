"""The BOM check as a page: the assembly exploded in 3D, each part coloured by what the BOM says of it, a click on a part (or its
line in the list) showing its BOM row. One self-contained HTML file (its own WebGL viewer, the meshes inside it): opens offline,
can be mailed or published as it is.

    python -m worldstudio bom-check ASSEMBLY.step README.md --rules R.yaml --html report.html

The meshes: step_parts' scan (meshes.npz beside parts.json), each part simplified by vertex clustering to a share of BUDGET
triangles (small parts kept whole), packed as 16-bit positions in the part's box and 16- or 32-bit indices.
"""

from __future__ import annotations

import base64
import json
import re
from pathlib import Path

import numpy as np

BUDGET = 300_000      # triangles in the page, all parts
MIN_TRIS = 400        # a part keeps at least this many (or all it has)
TEMPLATE = Path(__file__).parent / "web" / "bom_report.html"


def simplify(V: np.ndarray, F: np.ndarray, target: int) -> tuple[np.ndarray, np.ndarray]:
    """Vertex clustering to about `target` triangles (finer grids first: the first that is small enough)."""
    if len(F) <= target:
        return V, F
    lo, hi = V.min(0), V.max(0)
    diag = float(np.linalg.norm(hi - lo)) or 1.0
    best = (V, F)
    for n in (400, 260, 180, 120, 80, 56, 40, 28, 20, 14, 10):
        q = np.floor((V - lo) / (diag / n)).astype(np.int64)
        _, inv, cnt = np.unique(q, axis=0, return_inverse=True, return_counts=True)
        inv = inv.ravel()
        Vn = np.zeros((cnt.size, 3))
        np.add.at(Vn, inv, V)
        Vn /= cnt[:, None]
        Fk = inv[F]
        keep = (Fk[:, 0] != Fk[:, 1]) & (Fk[:, 1] != Fk[:, 2]) & (Fk[:, 0] != Fk[:, 2])
        Fk = Fk[keep]
        _, first = np.unique(np.sort(Fk, axis=1), axis=0, return_index=True)
        Fk = Fk[np.sort(first)]        # each triangle once, its winding kept
        best = (Vn, Fk)
        if len(Fk) <= target:
            break
    return best


def _sub(group: str) -> str:
    """The part's sub-assembly: the assembly path's second level (the first is the product)."""
    g = [x.strip() for x in group.split("/") if x.strip()]
    return g[1] if len(g) > 1 else (g[0] if g else "(top)")


def build(parts: list[dict], meshes: Path | None, res: dict, title: str, source: str = "", bom: str = "") -> str:
    from worldstudio.bom_check import to_json

    j = to_json(res)
    # each assembly part name: its BOM line (or none: not in the BOM)
    line_of: dict[str, int] = {}
    for k, ln in enumerate(j["lines"]):
        for n in ln["parts"]:
            line_of.setdefault(n, k)
    notes_unacc = {u["name"]: u["note"] for u in j["unaccounted"]}

    def status(name: str) -> str:
        k = line_of.get(name)
        if k is None:
            return "extra"
        ln = j["lines"][k]
        if ln["status"] in ("differs", "more"):
            return "differs"
        if ln["note"].startswith("found as"):
            return "variant"
        return "agree"

    z = np.load(meshes) if meshes and Path(meshes).is_file() else None
    total = sum(int(p.get("tris", 0)) for p in parts) or 1
    blobs, out_parts, offset = [], [], 0
    for p in parts:
        pid = p["id"]
        entry = {"id": pid, "name": p["name"], "group": p.get("group", ""), "sub": _sub(p.get("group", "")),
                 "bbox": p.get("bbox_mm"), "ext": p.get("ext_mm"), "vol": p.get("vol_cm3"), "kind": p.get("kind", ""),
                 "status": status(p["name"]), "line": line_of.get(p["name"])}
        if z is not None and f"v{pid}" in z:
            V = z[f"v{pid}"].astype(np.float64) * 1e3   # m -> mm
            F = z[f"f{pid}"].astype(np.int64)
            target = max(MIN_TRIS, int(BUDGET * len(F) / total))
            V, F = simplify(V, F, target)
            lo, hi = V.min(0), V.max(0)
            span = np.maximum(hi - lo, 1e-6)
            q = np.round((V - lo) / span * 65535).astype(np.uint16)
            idx = F.astype(np.uint16 if len(V) < 65536 else np.uint32)
            vb, ib = q.tobytes(), idx.tobytes()
            pad = (-len(vb)) % 4
            entry["mesh"] = {"vo": offset, "vn": len(V), "io": offset + len(vb) + pad, "in": int(idx.size),
                             "i32": bool(idx.dtype == np.uint32), "lo": lo.round(4).tolist(), "span": span.round(4).tolist()}
            blobs += [vb, b"\0" * pad, ib, b"\0" * ((-len(ib)) % 4)]
            offset += len(vb) + pad + len(ib) + (-len(ib)) % 4
        out_parts.append(entry)
    data = {"title": title, "source": source, "bom": bom, "summary": j["summary"], "lines": j["lines"],
            "unaccounted": j["unaccounted"], "notes": notes_unacc, "parts": out_parts,
            "skipped_sections": sorted({r.section for r in res.get("skipped", [])})}
    html = TEMPLATE.read_text()
    payload = json.dumps(data, separators=(",", ":")).replace("</", "<\\/")
    return (html.replace("/*__DATA__*/null", payload)
                .replace("__MESH_B64__", base64.b64encode(b"".join(blobs)).decode())
                .replace("__TITLE__", re.sub(r"[<>&]", "", title)))
