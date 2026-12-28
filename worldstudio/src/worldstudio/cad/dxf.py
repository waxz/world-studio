"""2D CAD drawings (DXF; DWG through the ODA File Converter, else LibreDWG) as a layout on the floor: line segments in metres to place
robots and equipment by, the block references in it as placement points, and walls (boxes) for the layers given a
height. Read with ezdxf; 2D only: Z and 3D solids are ignored.

    read(path, units="auto", skip=DEFAULT_SKIP, origin="lower_left") -> Drawing        cached per file version
    walls(drawing, heights={"WALL": 3.0}, thickness=0.1, hidden=()) -> [(size, centre, quat)]

Units: "auto" takes $INSUNITS from the drawing header; a unitless drawing is taken as millimetres (the usual unit of
plant layouts) with a warning. Origin: "lower_left" puts the drawing's lower-left corner at the element's pose (plant
drawings often sit far from their own 0,0); "drawing" keeps the drawing's own 0,0.
"""

from __future__ import annotations

import math
import threading
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

UNITS = {"m": 1.0, "cm": 0.01, "mm": 0.001, "inch": 0.0254, "ft": 0.3048}
DEFAULT_SKIP = ("DIMENSION", "HATCH", "LEADER", "MLEADER")  # annotation, not geometry
SKIP_ALWAYS = {"TEXT", "MTEXT", "ATTRIB", "ATTDEF", "POINT", "VIEWPORT", "IMAGE", "WIPEOUT", "OLE2FRAME"}
SOLIDS_3D = {"3DSOLID", "BODY", "REGION", "SURFACE", "MESH", "POLYFACE", "3DFACE"}
CHORD_M = 0.005  # curves are flattened to straight pieces this close to the true curve (5 mm)
MAX_WALLS = 3000


@dataclass
class Drawing:
    file: str
    segments: np.ndarray            # (N, 2, 2) metres, after the origin shift
    layer_of: np.ndarray            # (N,) index into layers
    layers: list[str]
    colors: dict[str, tuple]        # layer -> rgb 0..255 (the drawing's layer colour)
    scale: float                    # metres per drawing unit
    units: str                      # how the scale was found, e.g. "mm ($INSUNITS)"
    shift: tuple[float, float]      # metres subtracted from drawing coordinates (the origin)
    size: tuple[float, float]       # metres
    inserts: list[dict] = field(default_factory=list)  # {"block", "layer", "pos": [x, y] m, "rot_deg"}
    counts: dict[str, int] = field(default_factory=dict)  # entity types read, after the blocks are expanded
    warnings: list[str] = field(default_factory=list)

    def layer_counts(self) -> dict[str, int]:
        n = np.bincount(self.layer_of, minlength=len(self.layers)) if len(self.layer_of) else np.zeros(len(self.layers), int)
        return {name: int(c) for name, c in zip(self.layers, n)}

    def visible(self, hidden=()) -> tuple[np.ndarray, np.ndarray]:
        """Segments and their layer indices without the hidden layers."""
        hide = [k for k, name in enumerate(self.layers) if name in set(hidden)]
        keep = ~np.isin(self.layer_of, hide) if hide else np.ones(len(self.layer_of), bool)
        return self.segments[keep], self.layer_of[keep]


_CACHE: dict[tuple, Drawing] = {}

# ---- DWG: a closed format, turned into a DXF by a converter of its own process first ----------------------------------
# 1. the ODA File Converter (free, closed source; ezdxf's odafc finds it: on the PATH as ODAFileConverter, or its
#    unix_exec_path / win_exec_path option): the reliable one, every DWG version;
# 2. LibreDWG's dwg2dxf (GPL-3, run as a program, never linked): WORLDSTUDIO_DWG2DXF, the PATH, ~/.local/opt/libredwg/bin.
#    It reads every version, but a drawing can come out with errors (a factory plan's block drawn out of place), said
#    in the drawing's warnings.
# Each runs in a session of its own with a time limit (the whole group killed after it); LibreDWG also with a memory
# limit: both parse an uploaded file in native code.
DWG_VERSIONS = {"AC1012": "R13", "AC1014": "R14", "AC1015": "2000", "AC1018": "2004", "AC1021": "2007", "AC1024": "2010",
                "AC1027": "2013", "AC1032": "2018"}
CONVERT_S = 180.0          # s: a converter that takes longer is stopped
LIBREDWG_MEMORY = 4 << 30  # bytes of address space for dwg2dxf


def dwg_version(path: Path) -> str:
    """The DWG release a file was saved as (its first 6 bytes, e.g. AC1018: 2004); ValueError: not a DWG file."""
    with open(path, "rb") as f:
        head = f.read(6)
    tag = head.decode("ascii", "replace")
    if not (len(tag) == 6 and tag.startswith("AC") and tag[2:].isdigit()):
        raise ValueError(f"{path.name}: not a DWG file (it starts with {head!r})")
    return DWG_VERSIONS.get(tag, tag)


def libredwg_path() -> str | None:
    import os
    import shutil

    for p in (os.environ.get("WORLDSTUDIO_DWG2DXF"), shutil.which("dwg2dxf"), str(Path.home() / ".local/opt/libredwg/bin/dwg2dxf")):
        if p and Path(p).is_file() and os.access(p, os.X_OK):
            return p
    return None


def dwg_converter() -> str | None:
    """Which converter a DWG goes through: "oda", "libredwg" or None (neither installed)."""
    from ezdxf.addons import odafc

    if odafc.is_installed():
        return "oda"
    return "libredwg" if libredwg_path() else None


# ---- an import the page cancels: by its id (the page's), from another request while this one reads ----
class Cancelled(Exception):
    """The import was cancelled from the page."""


_CANCELLED: set[str] = set()   # ids the page cancelled (kept until their import ends, or comes: a cancel can arrive first)
_CURRENT = threading.local()   # the id of the import this thread reads, if any


MAX_PIECES = 5_000_000   # pieces a drawing's blocks may expand to


class TooBig(ValueError):
    """A drawing whose blocks expand past MAX_PIECES."""


def cancel(upload_id: str) -> None:
    """Cancel the import with this id: its converter stopped now, its reading at the next check (between its stages, every
    few thousand entities; ezdxf's parse of the converted file is one call: after it)."""
    if upload_id:
        if len(_CANCELLED) > 100:
            _CANCELLED.clear()
        _CANCELLED.add(str(upload_id))


def importing(upload_id: str | None):
    """`with importing(id):` the reads in it can be cancelled by cancel(id)."""
    import contextlib

    @contextlib.contextmanager
    def ctx():
        _CURRENT.id = upload_id
        try:
            yield
        finally:
            _CURRENT.id = None
            _CANCELLED.discard(upload_id)
    return ctx()


def _cancelled() -> bool:
    i = getattr(_CURRENT, "id", None)
    return bool(i) and i in _CANCELLED


def _check() -> None:
    if _cancelled():
        raise Cancelled("import cancelled")


def _run(cmd: list[str], what: str, memory: int | None = None) -> None:
    """A converter's run: its own session (on a time out the group goes, an ODA's Xvfb with it), at most CONVERT_S."""
    import os
    import signal
    import subprocess

    def limits():  # (in the child, before it starts)
        import resource

        resource.setrlimit(resource.RLIMIT_AS, (memory, memory))
    posix = os.name == "posix"
    p = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                         start_new_session=posix, preexec_fn=limits if posix and memory else None)
    import time

    def stop():
        if posix:
            os.killpg(p.pid, signal.SIGKILL)
        else:
            p.kill()
        p.communicate()

    t_end = time.monotonic() + CONVERT_S
    while True:   # (in steps: a cancel from the page stops the converter within half a second)
        try:
            out, _ = p.communicate(timeout=0.5)
            break
        except subprocess.TimeoutExpired:
            if _cancelled():
                stop()
                raise Cancelled("import cancelled") from None
            if time.monotonic() > t_end:
                stop()
                raise ValueError(f"{what} took over {CONVERT_S:g} s: stopped") from None
    if p.returncode != 0:
        last = (out or b"").decode(errors="replace").strip().splitlines()[-1:] or ["no message"]
        raise ValueError(f"{what} failed (exit {p.returncode}): {last[0][:300]}")


def _dwg_to_dxf(path: Path, out: Path, notes: list[str]) -> None:
    """The DWG converted into the DXF file `out` by the first converter installed; what the reader should know in notes."""
    import sys

    version = dwg_version(path)
    how = dwg_converter()
    if how is None:
        raise ValueError(f"{path.name} (DWG {version}): DWG needs a converter, and none is installed: the ODA File Converter "
                         f"(free, from opendesign.com) or LibreDWG's dwg2dxf; or save the drawing as DXF in the CAD program")
    if how == "oda":
        code = "import sys; from ezdxf.addons import odafc; odafc.convert(sys.argv[1], sys.argv[2], version='R2018', audit=True)"
        _run([sys.executable, "-c", code, str(path), str(out)], "the ODA File Converter")
    else:
        _run([libredwg_path(), "-y", "-o", str(out), str(path)], "LibreDWG's dwg2dxf", LIBREDWG_MEMORY)
        notes.append(f"read through LibreDWG (DWG {version}; the ODA File Converter is not installed): its drawings can "
                     f"come out with errors, such as a block drawn out of place; compare with the CAD program, or install "
                     f"the ODA File Converter")
    if not out.is_file():
        raise ValueError(f"{path.name}: the converter wrote no DXF")


def _open(path: Path, notes: list[str] | None = None):
    """The drawing as an ezdxf document (a DWG converted first); what the reader should know goes into notes."""
    import ezdxf

    notes = [] if notes is None else notes
    if path.suffix.lower() == ".dwg":
        import tempfile

        with tempfile.TemporaryDirectory(prefix="worldstudio-dwg-") as tmp:
            out = Path(tmp) / (path.stem + ".dxf")
            _dwg_to_dxf(path, out, notes)
            _check()
            try:
                return _open(out, notes)
            except (OSError, ezdxf.DXFError) as e:   # (the converter ran, but what it wrote is not a drawing)
                raise ValueError(f"{path.name}: the DWG converter could not convert it (a damaged file, or not a DWG; "
                                 f"its DWG version: {dwg_version(path)}). Open it in the CAD program and save it again, "
                                 f"or save it as DXF") from e
    try:
        return ezdxf.readfile(str(path))
    except ezdxf.DXFStructureError:  # a damaged file: ezdxf's recover module reads what it can
        from ezdxf import recover

        doc, auditor = recover.readfile(str(path))
        return doc


def _scale(doc, units: str, warnings: list[str]) -> tuple[float, str]:
    if units != "auto":
        return UNITS[units], f"{units} (set in the project)"
    from ezdxf import units as u

    code = int(doc.header.get("$INSUNITS", 0) or 0)
    if code == 0:
        warnings.append("the drawing has no unit ($INSUNITS = 0): taken as millimetres; set the units if it is not")
        return 0.001, "mm (assumed: no unit in the drawing)"
    try:
        return float(u.conversion_factor(code, u.M)), f"{u.unit_name(code)} ($INSUNITS)"
    except (KeyError, ValueError, ZeroDivisionError):
        warnings.append(f"unknown $INSUNITS {code}: taken as millimetres")
        return 0.001, "mm (assumed)"


def _aci_rgb(aci: int) -> tuple:
    from ezdxf import colors

    if aci in (7, 255, 0, 256) or aci < 0:  # white/black follows the background: dark on the light floor
        return (60, 64, 72)
    r, g, b = colors.aci2rgb(aci)
    if 0.299 * r + 0.587 * g + 0.114 * b > 200:  # too pale for the floor
        r, g, b = int(r * 0.6), int(g * 0.6), int(b * 0.6)
    return (int(r), int(g), int(b))


MAX_CURVE_PIECES = 96  # a circle in at most this many straight pieces (a big plan's circles: enough for a layout)


def _curve(c, r: float, a0: float, a1: float, tol: float) -> np.ndarray:
    """An arc (centre c, radius r, degrees a0 -> a1 counter-clockwise) as points, the chord within tol."""
    sweep = (a1 - a0) % 360.0 or 360.0
    step = 2 * math.degrees(math.acos(max(-1.0, min(1.0, 1 - tol / r)))) if r > tol else 90.0
    n = int(min(max(math.ceil(sweep / max(step, 1e-3)), 2), MAX_CURVE_PIECES * sweep / 360 + 2))
    a = np.radians(a0 + np.linspace(0.0, sweep, n + 1))
    return np.stack([c[0] + r * np.cos(a), c[1] + r * np.sin(a)], 1)


def _ocs(d) -> int:
    """An entity's plane (its extrusion): 1 the drawing's (+z), -1 mirrored (-z: x flipped), 0 another (tilted)."""
    try:
        ex = d.get("extrusion", None)
    except Exception:  # noqa: BLE001  (an entity without one: a proxy, an XLINE: ezdxf raises rather than give the default)
        ex = None
    if ex is None or (abs(ex[0]) < 1e-6 and abs(ex[1]) < 1e-6 and ex[2] > 0):
        return 1
    return -1 if abs(ex[0]) < 1e-6 and abs(ex[1]) < 1e-6 else 0


def _fast_points(e, t: str, tol: float):
    """[point arrays] of the common flat entities, without ezdxf's path machinery; None: not one of them (or not
    flat, or tilted: ezdxf's paths handle it)."""
    if t == "LINE":  # (its points are the world's, whatever its extrusion)
        a, b = e.dxf.start, e.dxf.end
        return [np.array([[a[0], a[1]], [b[0], b[1]]], float)]
    if t not in ("CIRCLE", "ARC", "LWPOLYLINE"):
        return None
    o = _ocs(e.dxf)
    if o == 0:
        return None  # an entity in another plane: ezdxf's paths transform it
    if o == -1:  # seen from below: x flipped (AutoCAD's arbitrary axis for -z)
        pts = _fast_points_ocs(e, t, tol)
        return None if pts is None else [P * np.array([-1.0, 1.0]) for P in pts]
    return _fast_points_ocs(e, t, tol)


def _fast_points_ocs(e, t: str, tol: float):
    if t == "CIRCLE":
        c = e.dxf.center
        return [_curve(c, float(e.dxf.radius), 0.0, 360.0, tol)]
    if t == "ARC":
        c = e.dxf.center
        return [_curve(c, float(e.dxf.radius), float(e.dxf.start_angle), float(e.dxf.end_angle), tol)]
    if t == "LWPOLYLINE":
        pts = np.asarray(list(e.get_points("xyb")), float)
        if not len(pts) or np.any(np.abs(pts[:, 2]) > 1e-12):
            return None  # bulges (arcs in it): ezdxf's paths
        P = pts[:, :2]
        if e.closed and len(P) > 2:
            P = np.vstack([P, P[:1]])
        return [P]
    return None


def _placed(ins, geo):
    """A block's pieces placed by its reference (base point, scale, rotation, position): None when the block needs
    ezdxf's own expansion, or the reference is an array (MINSERT) or out of the plane (extruded)."""
    if geo is None:
        return None
    d = ins.dxf
    o = _ocs(d)
    if o == 0 or d.get("row_count", 1) > 1 or d.get("column_count", 1) > 1:
        return None
    base = ins.block().block.dxf.base_point if ins.block() is not None else (0, 0, 0)
    sx, sy = float(d.get("xscale", 1.0)), float(d.get("yscale", 1.0))
    a = math.radians(float(d.get("rotation", 0.0)))
    R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]]) @ np.diag([sx, sy])
    t = np.array([d.insert[0], d.insert[1]], float)
    b = np.array([base[0], base[1]], float)
    m = np.array([float(o), 1.0])  # a mirrored reference (-z): x flipped after its placement in its plane
    return [(L, ((P - b) @ R.T + t) * m) for L, P in geo]


def read(path: Path | str, units: str = "auto", skip=DEFAULT_SKIP, origin: str = "lower_left") -> Drawing:
    path = Path(path).expanduser().resolve()
    if not path.exists():
        raise FileNotFoundError(f"no drawing {path}")
    st = path.stat()
    key = (str(path), st.st_mtime_ns, st.st_size, units, tuple(sorted(skip)), origin)
    if path.suffix.lower() == ".dwg":  # (read again when another converter is installed: ODA's after LibreDWG's)
        key += (dwg_converter(),)
    if key in _CACHE:
        return _CACHE[key]
    disk = _disk_path(path, key)
    d = _disk_load(disk, path)
    if d is not None:
        _CACHE[key] = d
        return d
    from ezdxf import path as ezpath

    warnings: list[str] = []
    _check()
    doc = _open(path, warnings)
    _check()
    scale, units_name = _scale(doc, units, warnings)
    tol = CHORD_M / scale  # drawing units
    skip = {s.upper() for s in skip} | SKIP_ALWAYS
    layer_ids: dict[str, int] = {}
    segs: list[np.ndarray] = []
    seg_layer: list[np.ndarray] = []
    inserts: list[dict] = []
    counts: dict[str, int] = {}
    left_out: dict[str, int] = {}   # entity type -> how many were not drawn (said in the warnings)

    def add(entity, layer: str) -> None:
        t = entity.dxftype()
        if t in skip:
            return
        if t == "POLYLINE" and (entity.is_poly_face_mesh or entity.is_polygon_mesh):
            t = "POLYFACE"   # a 3D mesh in a POLYLINE: no 2D lines from it, left out with the other 3D entities
        if t in SOLIDS_3D:
            counts[t] = counts.get(t, 0) + 1
            return
        k = layer_ids.setdefault(layer, len(layer_ids))
        pts = _fast_points(entity, t, tol)  # the common entities straight (ezdxf's paths: ~50 us an entity)
        if pts is not None:
            counts[t] = counts.get(t, 0) + 1
            for P in pts:
                if len(P) >= 2:
                    segs.append(np.stack([P[:-1], P[1:]], axis=1))
                    seg_layer.append(np.full(len(P) - 1, k))
            return
        try:
            p = ezpath.make_path(entity)
        except Exception:  # noqa: BLE001  (no path for it: an XLINE, a RAY, a proxy entity, text, a broken one)
            left_out[t] = left_out.get(t, 0) + 1
            return
        counts[t] = counts.get(t, 0) + 1
        for sub in p.sub_paths():
            pts = np.array([(v.x, v.y) for v in sub.flattening(tol)], float)
            if len(pts) >= 2:
                segs.append(np.stack([pts[:-1], pts[1:]], axis=1))
                seg_layer.append(np.full(len(pts) - 1, k))

    blocks: dict[str, list | None] = {}  # a block's pieces in its own coordinates: [(layer or None, points)]

    def block_geometry(name: str, depth: int):
        """A block's pieces once (layer None: on layer 0, the reference's layer), nested blocks placed in it; None:
        something in it needs ezdxf's own expansion (an array, an extruded or non-flat reference)."""
        if name in blocks:
            return blocks[name]
        blocks[name] = None  # (a block in itself: ezdxf's way)
        if depth > 8 or name not in doc.blocks:
            return None
        out = []
        for e in doc.blocks[name]:
            seen[0] += 1
            if seen[0] % 4000 == 0:
                _check()
            t = e.dxftype()
            lay = e.dxf.get("layer", "0")
            lay = None if lay == "0" else lay
            if t == "INSERT":
                inner = block_geometry(e.dxf.name, depth + 1)
                grown(len(inner or ()))   # (before they are made)
                sub = _placed(e, inner)
                if sub is None:
                    return None
                out += [(lay if L is None else L, P) for L, P in sub]
                continue
            if t == "DIMENSION" and "DIMENSION" not in skip:  # its own block (lines, arrows), where it stands
                sub = block_geometry(e.dxf.get("geometry", ""), depth + 1)
                if sub is None:
                    return None
                out += [(lay if L is None else L, P) for L, P in sub]
                continue
            if t == "POLYLINE" and (e.is_poly_face_mesh or e.is_polygon_mesh):
                counts["POLYFACE"] = counts.get("POLYFACE", 0) + 1   # a 3D mesh (as in add)
                continue
            if t in skip or t in SOLIDS_3D or t == "DIMENSION":
                continue
            pts = _fast_points(e, t, tol)
            if pts is None:
                try:
                    pts = [np.array([(v.x, v.y) for v in sub.flattening(tol)], float) for sub in ezpath.make_path(e).sub_paths()]
                except Exception:  # noqa: BLE001  (as in add: left out, counted)
                    left_out[t] = left_out.get(t, 0) + 1
                    continue
            counts[t] = counts.get(t, 0) + 1
            out += [(lay, P) for P in pts if len(P) >= 2]
        blocks[name] = out
        return out

    seen, made = [0], [0]

    def grown(n: int) -> None:
        """n more pieces made: blocks of blocks multiply (a 20 kB file can ask for a hundred million lines), so there is an end."""
        made[0] += n
        if made[0] > MAX_PIECES:
            raise TooBig(f"the drawing's blocks expand to more than {MAX_PIECES / 1e6:g} million pieces (blocks placed inside blocks): "
                         "explode or simplify it first")
        _check()

    def walk(entities, parent_layer: str | None, depth: int) -> None:
        for e in entities:
            seen[0] += 1
            if depth:   # (an array's or an extruded block's own expansion)
                made[0] += 1
                if made[0] > MAX_PIECES:
                    grown(0)
            if seen[0] % 4000 == 0:
                _check()
            layer = e.dxf.get("layer", "0")
            if parent_layer is not None and layer == "0":
                layer = parent_layer  # as in AutoCAD: a block's layer-0 entities take the reference's layer
            t = e.dxftype()
            if t == "INSERT":
                if depth == 0:
                    ins = e.dxf.insert
                    inserts.append({"block": e.dxf.name, "layer": layer, "pos": [ins.x, ins.y],
                                    "rot_deg": float(e.dxf.get("rotation", 0.0))})
                if depth < 8:
                    try:  # the block's pieces once, each reference placed by a matrix; else ezdxf's expansion
                        geo = _placed(e, block_geometry(e.dxf.name, depth + 1))
                        if geo is not None:
                            grown(len(geo))
                            for L, P in geo:
                                k = layer_ids.setdefault(L or layer, len(layer_ids))
                                segs.append(np.stack([P[:-1], P[1:]], axis=1))
                                seg_layer.append(np.full(len(P) - 1, k))
                        else:
                            walk(e.virtual_entities(), layer, depth + 1)
                    except (Cancelled, TooBig):
                        raise
                    except Exception as ex:  # a broken block definition: skip it, say so
                        warnings.append(f"block {e.dxf.name}: {ex}")
                continue
            if t == "DIMENSION" and "DIMENSION" not in skip:  # the dimension's own block: lines, arrows
                geo = block_geometry(e.dxf.get("geometry", ""), depth + 1) if depth < 8 else None
                if geo is not None:
                    for L, P in geo:
                        k = layer_ids.setdefault(L or layer, len(layer_ids))
                        segs.append(np.stack([P[:-1], P[1:]], axis=1))
                        seg_layer.append(np.full(len(P) - 1, k))
                else:
                    walk(e.virtual_entities(), layer, depth + 1)
                continue
            try:
                add(e, layer)
            except (Cancelled, TooBig):
                raise
            except Exception:  # noqa: BLE001  (one entity ezdxf cannot read: left out, the rest of the drawing kept)
                left_out[t] = left_out.get(t, 0) + 1

    walk(doc.modelspace(), None, 0)
    if left_out:
        warnings.append("left out (no lines to draw from them, or unreadable): "
                        + ", ".join(f"{n} {t}" for t, n in sorted(left_out.items(), key=lambda x: -x[1])))
    segments = np.concatenate(segs) * scale if segs else np.zeros((0, 2, 2))
    layer_of = np.concatenate(seg_layer) if seg_layer else np.zeros(0, int)
    if len(segments):
        lo, hi = segments.reshape(-1, 2).min(0), segments.reshape(-1, 2).max(0)
    else:
        lo = hi = np.zeros(2)
        warnings.append("nothing to draw: no lines, arcs, circles or polylines in modelspace")
    shift = lo if origin == "lower_left" else np.zeros(2)
    segments = segments - shift
    for ins in inserts:
        ins["pos"] = [float(ins["pos"][0] * scale - shift[0]), float(ins["pos"][1] * scale - shift[1])]
    size = (float(hi[0] - lo[0]), float(hi[1] - lo[1]))
    if max(size) > 3000:
        warnings.append(f"the drawing is {max(size) / 1000:.1f} km across: check its units")
    elif len(segments) and max(size) < 0.5:
        warnings.append(f"the drawing is only {max(size) * 100:.0f} cm across: check its units")
    solids = {t: n for t, n in counts.items() if t in SOLIDS_3D}
    if solids:
        warnings.append("3D entities left out (2D layout only): " + ", ".join(f"{n} {t}" for t, n in solids.items()))
    layers = list(layer_ids)
    colors = {}
    for name in layers:
        lay = doc.layers.get(name) if doc.layers.has_entry(name) else None
        colors[name] = _aci_rgb(abs(lay.color) if lay is not None else 7)
    d = Drawing(str(path), segments.astype(np.float32), layer_of.astype(np.int32), layers, colors, scale, units_name,
                (float(shift[0]), float(shift[1])), size, inserts, counts, warnings)
    if len(_CACHE) > 8:
        _CACHE.clear()
    _CACHE[key] = d
    _disk_save(disk, d)
    return d


# ---- a drawing read once: kept beside it (.cache/: its pieces as numpy, the rest as JSON), as long as the file is
# the same (its size, its time) and so are the units, the origin and what is skipped ----
def _disk_path(path: Path, key: tuple) -> Path:
    import hashlib

    h = hashlib.sha1(repr(key[1:]).encode()).hexdigest()[:16]
    return path.parent / ".cache" / f"{path.name}.{h}.npz"


def _disk_load(f: Path, path: Path):
    import json

    if not f.exists():
        return None
    try:
        z = np.load(f, allow_pickle=False)
        m = json.loads(str(z["meta"]))
        return Drawing(str(path), z["segments"], z["layer_of"], m["layers"], {k: tuple(v) for k, v in m["colors"].items()},
                       m["scale"], m["units"], tuple(m["shift"]), tuple(m["size"]), m["inserts"], m["counts"], m["warnings"])
    except Exception:  # noqa: BLE001  (a cache that does not read: read the drawing again)
        return None


def _disk_save(f: Path, d) -> None:
    import json

    try:
        f.parent.mkdir(exist_ok=True)
        meta = {"layers": d.layers, "colors": {k: list(v) for k, v in d.colors.items()}, "scale": d.scale, "units": d.units,
                "shift": list(d.shift), "size": list(d.size), "inserts": d.inserts, "counts": d.counts, "warnings": d.warnings}
        tmp = f.with_suffix(".tmp.npz")
        np.savez_compressed(tmp, segments=d.segments, layer_of=d.layer_of, meta=np.array(json.dumps(meta)))
        tmp.replace(f)
        for old in f.parent.glob(f"{d.file and Path(d.file).name}.*.npz"):  # the older versions of this drawing
            if old != f:
                old.unlink(missing_ok=True)
    except OSError:
        pass


def crop(d: Drawing, box, rebase: bool = True) -> Drawing:
    """The drawing cut to a rectangle [x0, y0, x1, y1] (metres, in the drawing as read): line pieces clipped to it
    (Liang-Barsky), block references outside it left out. `rebase`: the rectangle's lower-left corner becomes 0,0 (the
    layout's "lower_left" origin then puts the crop's corner at the pose)."""
    from dataclasses import replace

    x0, x1 = sorted((float(box[0]), float(box[2])))
    y0, y1 = sorted((float(box[1]), float(box[3])))
    if x1 - x0 < 1e-6 or y1 - y0 < 1e-6:
        raise ValueError("the crop rectangle has no area")
    seg = d.segments.astype(float).reshape(-1, 2, 2)
    p, dvec = seg[:, 0], seg[:, 1] - seg[:, 0]
    t0, t1 = np.zeros(len(seg)), np.ones(len(seg))
    ok = np.ones(len(seg), bool)
    for pk, qk in ((-dvec[:, 0], p[:, 0] - x0), (dvec[:, 0], x1 - p[:, 0]), (-dvec[:, 1], p[:, 1] - y0), (dvec[:, 1], y1 - p[:, 1])):
        par = np.abs(pk) < 1e-12
        ok &= ~(par & (qk < 0))  # parallel to this edge and outside it
        with np.errstate(divide="ignore", invalid="ignore"):
            r = np.where(par, 0.0, qk / np.where(par, 1.0, pk))
        t0 = np.where(~par & (pk < 0), np.maximum(t0, r), t0)
        t1 = np.where(~par & (pk > 0), np.minimum(t1, r), t1)
    ok &= t0 <= t1
    out = np.stack([p + t0[:, None] * dvec, p + t1[:, None] * dvec], axis=1)[ok]
    keep_len = np.linalg.norm(out[:, 1] - out[:, 0], axis=1) > 1e-9
    out, layer_of = out[keep_len], d.layer_of[ok][keep_len]
    inserts = [i for i in d.inserts if x0 <= i["pos"][0] <= x1 and y0 <= i["pos"][1] <= y1]
    shift = d.shift
    if rebase:
        out = out - [x0, y0]
        inserts = [{**i, "pos": [i["pos"][0] - x0, i["pos"][1] - y0]} for i in inserts]
        shift = (d.shift[0] + x0, d.shift[1] + y0)
    return replace(d, segments=out.astype(np.float32), layer_of=layer_of.astype(np.int32), inserts=inserts,
                   size=(x1 - x0, y1 - y0), shift=shift)


def from_lines(lines, arcs=(), layer: str = "SKETCH") -> Drawing:
    """A drawing made in the studio (a sketch): line pieces [x0, y0, x1, y1] and arcs [cx, cy, r, a0, a1] in metres,
    the layout's own frame (arcs drawn as short pieces)."""
    from worldstudio.cad.sketch import flatten

    lines = [*lines, *flatten(arcs)]
    segs = np.asarray(lines, np.float32).reshape(-1, 2, 2) if len(lines) else np.zeros((0, 2, 2), np.float32)
    lo = segs.reshape(-1, 2).min(0) if len(segs) else np.zeros(2)
    hi = segs.reshape(-1, 2).max(0) if len(segs) else np.zeros(2)
    return Drawing("", segs, np.zeros(len(segs), np.int32), [layer], {layer: (37, 99, 235)}, 1.0, "m (sketch)",
                   (0.0, 0.0), (float(hi[0] - lo[0]), float(hi[1] - lo[1])))


def walls(d: Drawing, heights: dict[str, float], thickness: float = 0.1, hidden=()) -> tuple[list, list[str]]:
    """A box per segment on the layers with a height: [(full extents, centre, quat w-x-y-z)] in the layout's frame,
    standing on z = 0, and warnings."""
    out, warnings = [], []
    hidden = set(hidden)
    for name, h in heights.items():
        if h <= 0 or name in hidden or name not in d.layers:
            if name not in d.layers:
                warnings.append(f"walls: no layer '{name}' in the drawing")
            continue
        k = d.layers.index(name)
        for (a, b) in d.segments[d.layer_of == k]:
            v = b - a
            length = float(math.hypot(*v))
            if length < 1e-3:
                continue
            yaw = math.atan2(v[1], v[0])
            mid = (a + b) / 2
            out.append(([length, thickness, float(h)], [float(mid[0]), float(mid[1]), float(h) / 2],
                        [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]))
    if len(out) > MAX_WALLS:
        warnings.append(f"walls: {len(out)} segments, only the first {MAX_WALLS} made into walls (pick fewer layers)")
        out = out[:MAX_WALLS]
    return out, warnings


def summary(d: Drawing, hidden=(), heights: dict[str, float] | None = None) -> dict:
    """What the panel shows: units, size, layers (count, colour, hidden, wall height), blocks and their inserts."""
    counts = d.layer_counts()
    blocks: dict[str, list] = {}
    for i, ins in enumerate(d.inserts):
        blocks.setdefault(ins["block"], []).append({"index": i, **ins})
    return {"file": d.file, "units": d.units, "scale": d.scale, "size": list(d.size), "segments": int(len(d.segments)),
            "shift": list(d.shift),
            "layers": [{"name": n, "count": counts[n], "color": list(d.colors[n]), "hidden": n in set(hidden),
                        "wall": (heights or {}).get(n)} for n in d.layers],
            "blocks": [{"name": k, "inserts": v[:200], "count": len(v)} for k, v in sorted(blocks.items())],
            "entities": d.counts, "warnings": d.warnings}
