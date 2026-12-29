"""The Layout tab: the floor plan and placing equipment on it, as the main studio's Layout tab does (studio/app.py's
tools, studio/cad: copied), and drawn the way CAD draws: drawings (DXF) on the floor, cropped and placed; a sketch;
the asset library placed by clicks in the 3D view; every point snapped, with the snap's mark, tracking guides, a
preview of what the next click makes and its dimensions, live as the pointer moves.

The project file keeps it (layout:): drawings [{file, units, origin, pos: [x, y], yaw_deg, hidden_layers, crop}],
the sketch {lines: [[x0, y0, x1, y1]], arcs: [[cx, cy, r, a0, a1]]} (m, degrees counter-clockwise; a circle 0 -> 360).

Tools (layout_tool {mode, asset?, yaw?, index?}; a click in the 3D view, or a typed point layout_input {text}: "x,y",
"@dx,dy" from the last point, "length<angle", a bare number: a length along the pointer's direction (the last one's
without a pointer), or a radius):

  sketch   line (a chain: U takes its last segment back, C closes it to its start, Enter or Esc ends it), rect (two
           corners), circle (centre, a point on it), arc (centre, start, end), trim, extend, erase (click the piece)
  place    the chosen asset, by its kind:
             a straight conveyor (belt, roller, diverter, wheel sorter): its start, its end (its length and heading);
               the next starts at that end
             a curved conveyor: the circle's centre, where it starts (the radius), where it ends
             along: click a line (a straight conveyor along it, the way it was drawn) or an arc (a curved one) of the
               sketch or a drawing
             a sensor or a source: a click on a conveyor puts it across the conveyor there (its heading, its height and
               width); elsewhere where clicked
             anything else (a chute, an elevator): where clicked, turned by yaw
  point    a click: its coordinates and what it snapped to
  drawing  (index) a click: where the drawing's anchor goes (its crop's lower-left corner, or its own 0,0)

Snaps (layout_snaps {snaps, grid, ortho, on}): object snaps (endpoint, midpoint, center, intersection, nearest), grid,
tracking (align: x or y lined up with a point; polar: the direction from the last point at a multiple of 15 degrees),
ortho (the direction from the last point horizontal or vertical), on (all of them on or off: CAD's F3).

The plan editor (web/plan.js: the Layout tab's 2D view) draws the plan (layout_plan: the geometry), snaps and previews
in the browser as the pointer moves, and sends each point snapped (layout_point {x, y, snap, radius}); this keeps the
tools' steps and the project. A click in the 3D view still works (viser reports clicks only: no live preview there).
"""

from __future__ import annotations

import math
import time
from pathlib import Path

import numpy as np

SKETCH_MODES = ("line", "rect", "rect3", "circle", "arc", "trim", "extend", "erase")
OBJECT_SNAPS = ("endpoint", "midpoint", "center", "intersection", "nearest")
SNAPS = (*OBJECT_SNAPS, "grid", "align", "polar")
LINEAR = ("belt", "roller", "diverter", "wheel_sorter")
CURVED = ("curved_belt", "curved_roller")
ON_CONVEYOR = ("ir_sensor", "laser_banner", "source")
CONVEYOR_KINDS = (*LINEAR, *CURVED, "elevator")
Z_DRAWING, Z_SKETCH, Z_TOOL = 0.015, 0.02, 0.03  # m above the floor (far away a few mm fight the ground for depth)
SKETCH_COLOR, TOOL_COLOR, SNAP_COLOR, TRACK_COLOR = (234, 88, 12), (37, 99, 235), (22, 163, 74), (217, 119, 6)


def _quat_mat(wxyz) -> np.ndarray:
    w, x, y, z = (float(v) for v in wxyz)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def snap_glyph(snap: str, r: float) -> np.ndarray | None:
    """A snap's mark as CAD draws it, around 0,0 (line segments, z 0): a square on an endpoint, a triangle on a
    midpoint, a circle on a centre, an X on an intersection, an hourglass on the nearest point of a line; None for
    the grid, a free point and tracking."""
    kind = "endpoint" if snap in ("first point", "block") or snap.startswith("end of") else snap
    if kind == "endpoint":
        pts = [(-r, -r), (r, -r), (r, r), (-r, r)]
    elif kind == "midpoint":
        pts = [(-r, -0.7 * r), (r, -0.7 * r), (0, r)]
    elif kind == "center":
        pts = [(r * math.cos(a), r * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 20, endpoint=False)]
    elif kind == "intersection":
        return np.array([[[-r, -r, 0], [r, r, 0]], [[-r, r, 0], [r, -r, 0]]], np.float32)
    elif kind == "on a line":
        pts = [(-r, r), (r, r), (-r, -r), (r, -r)]
    else:
        return None
    return np.array([[[*pts[i], 0], [*pts[(i + 1) % len(pts)], 0]] for i in range(len(pts))], np.float32)


def _footprint(part: dict) -> np.ndarray | None:
    """A part's outline on the floor (its convex hull, x y): a box's 8 corners, a cylinder's two rims, a sphere's
    circle, projected down. None: a part that does not collide or is not drawn (a sensor's beam)."""
    if not part.get("collide", True) and part.get("type") != "box":
        return None
    R = _quat_mat(part["quat"])
    c = np.asarray(part["pos"], float)
    sz = part["size"]
    if part["type"] == "box":
        h = np.asarray(sz[:3], float) / 2
        P = np.array([[sx * h[0], sy * h[1], sz_ * h[2]] for sx in (-1, 1) for sy in (-1, 1) for sz_ in (-1, 1)])
    elif part["type"] in ("cylinder", "capsule"):
        r, hl = float(sz[0]), float(sz[1]) / 2 if part["type"] == "cylinder" else float(sz[1])
        a = np.linspace(0, 2 * np.pi, 12, endpoint=False)
        ring = np.stack([r * np.cos(a), r * np.sin(a)], 1)
        P = np.concatenate([np.c_[ring, np.full(12, z)] for z in (-hl, hl)])
    elif part["type"] == "sphere":
        a = np.linspace(0, 2 * np.pi, 12, endpoint=False)
        return np.stack([c[0] + sz[0] * np.cos(a), c[1] + sz[0] * np.sin(a)], 1)
    elif part["type"] == "mesh":
        P = part["mesh"][0]
    else:
        return None
    Q = (P @ R.T + c)[:, :2]
    return _hull(Q)


def _hull(P: np.ndarray) -> np.ndarray:
    """The convex hull of 2D points (Andrew's monotone chain), counter-clockwise."""
    pts = sorted(set(map(tuple, np.round(P, 6))))
    if len(pts) <= 2:
        return np.array(pts)
    cross = lambda o, a, b: (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])  # noqa: E731
    lo, hi = [], []
    for p in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(hi) >= 2 and cross(hi[-2], hi[-1], p) <= 0:
            hi.pop()
        hi.append(p)
    return np.array(lo[:-1] + hi[:-1])


def rect_corners(mode: str, pts, angle_deg: float = 0.0):
    """A rectangle's corners in order: `rect` from two opposite corners, its sides turned angle_deg (0: along x, y);
    `rect3` from a corner, its first side's end (its direction and length) and a point setting its width."""
    p = [np.asarray(x, float) for x in pts]
    if mode == "rect":
        a = math.radians(angle_deg)
        u, n = np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])
        d = p[1] - p[0]
        w, h = float(d @ u), float(d @ n)
        if abs(w) < 1e-6 or abs(h) < 1e-6:
            return None
        return [p[0].tolist(), (p[0] + w * u).tolist(), (p[0] + w * u + h * n).tolist(), (p[0] + h * n).tolist()]
    e = p[1] - p[0]
    L = float(np.linalg.norm(e))
    if L < 1e-6:
        return None
    n = np.array([-e[1], e[0]]) / L
    h = float((p[2] - p[0]) @ n)
    if abs(h) < 1e-6:
        return None
    return [p[0].tolist(), p[1].tolist(), (p[1] + h * n).tolist(), (p[0] + h * n).tolist()]


def _arc_points(cx, cy, r, a0, a1, step_deg: float = 4.0) -> np.ndarray:
    sweep = (a1 - a0) % 360 or 360.0
    n = max(2, int(math.ceil(sweep / step_deg)) + 1)
    a = np.radians(a0 + np.linspace(0, sweep, n))
    return np.stack([cx + r * np.cos(a), cy + r * np.sin(a)], 1)


MAX_DRAWINGS_BYTES = 200 * 2**20   # the DXF files one project keeps

class Layout:
    def __init__(self, app):
        self.app = app
        self.data = app.project.layout  # the project's layout: (the same dict, saved with the project)
        self.data.setdefault("drawings", [])
        old = self.data.pop("sketch", None)  # (one sketch, earlier: the first of the sketches now)
        if not self.data.get("sketches"):
            self.data["sketches"] = [{"name": "sketch", "z": 0.0, "visible": True,
                                      "lines": list((old or {}).get("lines") or []), "arcs": list((old or {}).get("arcs") or [])}]
        self.active = 0  # the sketch drawn into (its height: where placed equipment goes)
        self._info: dict[int, tuple] = {}  # a drawing's summary, kept (its settings, the summary)
        self.drawings: dict[int, object] = {}  # index -> dxf.Drawing (cropped), or the error reading it
        self.tool = None
        self.last_tool = None  # (mode, asset, yaw): Enter with no tool starts it again (CAD's repeat)
        self.snaps = [s for s in SNAPS]
        self.on = True  # every snap on or off at once (F3)
        self.ortho = False  # F8
        self.grid = 0.05
        self._click_on = False
        self._sketches_sent = ("", 0)  # the page's last sending of sketches (its id, the version it made)
        self.versions = {"drawings": 0, "sketches": 0}  # the plan's parts (the equipment: its own signature)
        self.read_drawings()
        self.draw()

    # ---- the sketches ----
    @property
    def sk(self) -> dict:
        """The active sketch."""
        self.active = min(max(self.active, 0), len(self.data["sketches"]) - 1)
        return self.data["sketches"][self.active]

    def z(self) -> float:
        """The active sketch's height (m): its drawing, and the equipment placed on it."""
        return float(self.sk.get("z", 0.0))

    def sketch_lines_arcs(self, visible_only: bool = True):
        """Every visible sketch's lines and arcs, together (what snaps and "along" use)."""
        lines, arcs = [], []
        for x in self.data["sketches"]:
            if x.get("visible", True) or not visible_only:
                lines += [list(v) for v in x["lines"]]
                arcs += [list(v) for v in x["arcs"]]
        return lines, arcs

    def set_sketches(self, sketches: list, active: int = 0, base: int | None = None, sent: str = "", after: list = ()) -> dict:
        """The plan editor's sketches, all at once (it edits them in the browser and sends them when an edit is
        done): one undo step, the 3D view drawn again. base: the sketches' version the page started from; another
        page's change since then refuses this one (the page reads them again). sent: this sending's id; after: the ids
        of the page's sendings that got no answer. The same sending again changes nothing, and an edit made on top of
        one whose answer was lost is taken."""
        last, version = self._sketches_sent
        here = bool(last) and version == self.versions["sketches"]   # the sketches are as that sending left them
        if here and sent == last:
            return {"versions": self.plan_versions(), "active": self.active}
        if here and last in after:
            base = version
        if base is not None and int(base) != self.versions["sketches"]:
            raise ValueError("the sketches changed meanwhile (another page, an undo): read again, edit again")
        clean = []
        names = set()
        for k, x in enumerate(sketches or []):
            n = str(x.get("name") or f"sketch_{k + 1}").strip()
            if n in names:
                raise ValueError(f"two sketches named {n}")
            names.add(n)
            lines = [[round(float(v), 6) for v in ln] for ln in x.get("lines") or []]
            arcs = [[round(float(v), 6) for v in a] for a in x.get("arcs") or []]
            if any(len(ln) != 4 for ln in lines) or any(len(a) != 5 or a[2] <= 0 for a in arcs):
                raise ValueError(f"sketch {n}: lines [x0, y0, x1, y1], arcs [cx, cy, r > 0, a0, a1]")
            clean.append({"name": n, "z": float(x.get("z", 0.0)), "visible": bool(x.get("visible", True)),
                          "lines": lines, "arcs": arcs})
        if not clean:
            clean = [{"name": "sketch", "z": 0.0, "visible": True, "lines": [], "arcs": []}]
        self.app._snapshot()
        self.data["sketches"] = clean
        self.active = min(max(int(active), 0), len(clean) - 1)
        self.app.dirty = True
        self.draw_sketches()
        self._sketches_sent = (sent, self.versions["sketches"])
        return {"versions": self.plan_versions(), "active": self.active}

    # ---- the drawings ----
    def base(self) -> Path:
        return Path(self.app.project.path).parent if self.app.project.path else Path.cwd()

    def _file(self, dr: dict) -> Path:
        f = Path(dr["file"])
        return f if f.is_absolute() else self.base() / f

    def read_drawings(self) -> None:
        from worldstudio.cad import dxf

        self.drawings = {}
        self._info = {}
        for k, dr in enumerate(self.data["drawings"]):
            try:
                d = dxf.read(self._file(dr), dr.get("units", "auto"), origin=dr.get("origin", "lower_left"))
                if dr.get("crop"):
                    d = dxf.crop(d, dr["crop"], dr.get("origin", "lower_left") == "lower_left")
                self.drawings[k] = d
            except Exception as e:  # noqa: BLE001  (a drawing that cannot be read: said in its card)
                self.drawings[k] = e

    def _T(self, dr: dict) -> tuple[np.ndarray, np.ndarray]:
        a = math.radians(float(dr.get("yaw_deg", 0.0)))
        R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
        return R, np.asarray(dr.get("pos", [0.0, 0.0]), float)[:2]

    def drawing_segments(self, k: int) -> np.ndarray:
        """A drawing's visible segments in the world (N, 2, 2)."""
        d = self.drawings.get(k)
        if d is None or isinstance(d, Exception):
            return np.zeros((0, 2, 2))
        dr = self.data["drawings"][k]
        segs, _ = d.visible(dr.get("hidden_layers", []))
        R, t = self._T(dr)
        return (np.asarray(segs, float).reshape(-1, 2) @ R.T + t).reshape(-1, 2, 2)

    def add_drawing(self, name: str, data: bytes, units: str = "auto", upload_id: str | None = None) -> dict:
        """A DXF or DWG uploaded: saved beside the project (drawings/; a different file of the same name gets _1 ...), read
        (a DWG through a converter: cad/dxf.py), put on the floor at 0, 0 (the page then opens its crop and placement)."""
        name = Path(name).name
        ext = Path(name).suffix.lower()
        if ext not in (".dxf", ".dwg"):
            raise ValueError("a drawing: a .dxf or .dwg file")
        folder = self.base() / "drawings"
        folder.mkdir(parents=True, exist_ok=True)
        if sum(f.stat().st_size for f in folder.iterdir() if f.is_file() and f.suffix.lower() in (".dxf", ".dwg")) + len(data) > MAX_DRAWINGS_BYTES:
            raise ValueError(f"the project's drawings folder is full ({MAX_DRAWINGS_BYTES // 2**20} MB): remove a drawing first")
        stem, k = Path(name).stem, 1
        while (folder / name).exists() and (folder / name).read_bytes() != data:
            name, k = f"{stem}_{k}{ext}", k + 1
        fresh = not (folder / name).exists()   # (the same file already there, used by the project: kept whatever happens)
        (folder / name).write_bytes(data)
        self.app._snapshot()
        self.data["drawings"].append({"file": f"drawings/{name}", "units": units, "origin": "lower_left",
                                      "pos": [0.0, 0.0], "yaw_deg": 0.0, "hidden_layers": [], "crop": None})
        from worldstudio.cad import dxf

        with dxf.importing(upload_id):   # (the page's Cancel: dxf.cancel(upload_id), from another request)
            self.read_drawings()
        d = self.drawings[len(self.data["drawings"]) - 1]
        if isinstance(d, Exception):
            self.data["drawings"].pop()
            self.read_drawings()
            if fresh and not any(x.get("file") == f"drawings/{name}" for x in self.data["drawings"]):
                (folder / name).unlink(missing_ok=True)   # not imported: not left in the project's folder either
            if isinstance(d, dxf.Cancelled):
                print(f"[studio] drawing {name}: import cancelled", flush=True)
                raise ValueError(f"{name}: import cancelled")
            print(f"[studio] drawing {name} not imported: {type(d).__name__}: {d}", flush=True)   # (the terminal too, not only the page)
            raise ValueError(str(d) if str(d).startswith(name) else f"{name}: {d}")
        self.app.dirty = True
        self.draw()
        return {"index": len(self.data["drawings"]) - 1}

    def update_drawing(self, index: int, fields: dict) -> None:
        bad = set(fields) - {"pos", "yaw_deg", "units", "origin", "hidden_layers", "crop", "z"}
        if bad:
            raise ValueError(f"a drawing: no {', '.join(sorted(bad))}")
        if fields.get("crop") is not None:
            c = [float(v) for v in fields["crop"]]
            if len(c) != 4 or abs(c[2] - c[0]) < 1e-6 or abs(c[3] - c[1]) < 1e-6:
                raise ValueError("crop: [x0, y0, x1, y1] with an area (m, the drawing as read)")
            fields["crop"] = [min(c[0], c[2]), min(c[1], c[3]), max(c[0], c[2]), max(c[1], c[3])]
        self.app._snapshot()
        dr = self.data["drawings"][int(index)]
        reread = any(k in fields and fields[k] != dr.get(k) for k in ("units", "origin", "crop"))
        dr.update({k: v for k, v in fields.items()})
        if reread:
            self.read_drawings()
        self.app.dirty = True
        self.draw_drawings()

    def remove_drawing(self, index: int) -> None:
        self.app._snapshot()
        self.data["drawings"].pop(int(index))
        self.read_drawings()
        self.app.dirty = True
        self.draw_drawings()

    def preview(self, index: int, units: str | None = None, limit: int = 40000) -> dict:
        """The whole drawing, uncropped, for its crop and placement dialog: its line pieces in metres as read (at most
        `limit`, the longest kept), the layer colours, its extents, the crop and the placement now."""
        from worldstudio.cad import dxf

        dr = self.data["drawings"][int(index)]
        d = dxf.read(self._file(dr), units or dr.get("units", "auto"), origin=dr.get("origin", "lower_left"))
        vis, lay = d.visible(dr.get("hidden_layers", []))
        segs = np.asarray(vis, float).reshape(-1, 2, 2)
        lay = np.asarray(lay)
        if len(segs) > limit:  # a huge plan: the longest pieces carry its shape
            keep = np.argsort(-np.linalg.norm(segs[:, 1] - segs[:, 0], axis=1))[:limit]
            segs, lay = segs[keep], lay[keep]
        lo = segs.reshape(-1, 2).min(axis=0) if len(segs) else np.zeros(2)
        hi = segs.reshape(-1, 2).max(axis=0) if len(segs) else np.ones(2)
        return {"index": int(index), "file": dr["file"], "units": d.units, "units_setting": units or dr.get("units", "auto"),
                "segments": np.round(segs.reshape(-1, 4), 4).tolist(), "layer": lay.tolist(),
                "colors": [list(d.colors.get(n, (90, 90, 90))) for n in d.layers], "bounds": [*lo.tolist(), *hi.tolist()],
                "crop": dr.get("crop"), "origin": dr.get("origin", "lower_left"), "pos": list(dr.get("pos", [0, 0])),
                "yaw_deg": float(dr.get("yaw_deg", 0.0)), "count": int(len(vis)), "shown": int(len(segs)),
                "inserts": len(d.inserts)}

    def drawing_info(self) -> list[dict]:
        from worldstudio.cad import dxf

        out = []
        for k, dr in enumerate(self.data["drawings"]):
            d = self.drawings.get(k)
            if isinstance(d, Exception) or d is None:
                out.append({**dr, "index": k, "error": str(d)})
                continue
            key = repr(sorted(dr.items()))
            if self._info.get(k, (None,))[0] != key:
                self._info[k] = (key, dxf.summary(d, dr.get("hidden_layers", [])))
            s = self._info[k][1]
            out.append({**dr, "index": k, "units_found": s["units"], "size": s["size"], "segments": s["segments"],
                        "layers": [{k2: x[k2] for k2 in ("name", "count", "color", "hidden")} for x in s["layers"]],
                        "blocks": [{"name": b["name"], "count": b["count"]} for b in s["blocks"]][:50],
                        "warnings": s["warnings"][:5]})
        return out

    def extent(self) -> tuple[np.ndarray, np.ndarray] | None:
        """The floor plan's extent (the drawings, the sketch, the assets): (lo, hi) in x, y, or None (nothing)."""
        pts = [self.drawing_segments(k).reshape(-1, 2) for k in range(len(self.data["drawings"]))]
        lines, arcs = self.sketch_lines_arcs(visible_only=False)
        if lines:
            pts.append(np.asarray(lines, float).reshape(-1, 2))
        for cx, cy, r, *_ in arcs:
            pts.append(np.array([[cx - r, cy - r], [cx + r, cy + r]]))
        for a in self.app.world.assets:
            ends, centre = self._asset_ends(a)
            pts.append(np.asarray([*ends, *([centre] if centre is not None else [])] or [a.pos[:2]], float).reshape(-1, 2))
        pts = [p for p in pts if len(p)]
        if not pts:
            return None
        P = np.concatenate(pts)
        return P.min(axis=0), P.max(axis=0)

    # ---- the plan editor's (web/plan.js): the floor plan as geometry; its points, snapped there ----
    def plan(self, limit: int = 60000, parts=None) -> dict:
        """Everything the plan editor draws and snaps to, in the world (m): the drawings' visible lines (their layers'
        colours; the longest `limit` of a huge plan), the sketch, each asset's footprint (its parts' outlines on the
        floor) with its snap points (a conveyor's ends, a curve's centre), the robots' bases, the extent."""
        from robotnode.assets import placed

        parts = set(parts or ("drawings", "sketches", "assets"))
        drawings = []
        for k, dr in enumerate(self.data["drawings"] if "drawings" in parts else []):
            d = self.drawings.get(k)
            if d is None or isinstance(d, Exception):
                continue
            segs, lay = d.visible(dr.get("hidden_layers", []))
            w = self.drawing_segments(k)
            lay = np.asarray(lay)
            if len(w) > limit:
                keep = np.argsort(-np.linalg.norm(w[:, 1] - w[:, 0], axis=1))[:limit]
                w, lay = w[keep], lay[keep]
            cols = [list(d.colors.get(n, (90, 90, 90))) for n in d.layers]
            ins = []
            if d.inserts:
                R, t = self._T(dr)
                ins = (np.array([i["pos"] for i in d.inserts], float) @ R.T + t).round(4).tolist()
            drawings.append({"index": k, "segments": np.round(w.reshape(-1, 4), 4).tolist(), "layer": lay.tolist(),
                             "colors": cols, "inserts": ins, "z": float(dr.get("z", 0.0))})
        assets = []
        for a, pa in zip(*((self.app.world.assets, placed(self.app.world)) if "assets" in parts else ((), ()))):
            outlines = []
            for part in pa["parts"]:
                hull = _footprint(part)
                if hull is not None:
                    outlines.append(np.round(hull, 4).tolist())
            ends, centre = self._asset_ends(a)
            assets.append({"name": a.name, "asset": a.asset, "pos": [float(v) for v in a.pos[:2]], "z": float(a.pos[2]),
                           "yaw": float(a.rpy[2]), "outlines": outlines, "ends": ends, "centre": centre})
        robots = [{"name": n, "pos": [float(v) for v in np.asarray(rv.cfg.robot.base_pos, float)[:2]]}
                  for n, rv in self.app.robots.items()]
        e = self.extent()
        out = {"versions": self.plan_versions(), "robots": robots, "extent": None if e is None else [*e[0].tolist(), *e[1].tolist()],
               "active": self.active}
        if "drawings" in parts:
            out["drawings"] = drawings
        if "sketches" in parts:
            out["sketches"] = self.data["sketches"]
        if "assets" in parts:
            out["assets"] = assets
        return out

    def plan_versions(self) -> dict:
        """The plan's parts' versions: the page reads again only the parts that changed."""
        return {"drawings": self.versions["drawings"], "sketches": self.versions["sketches"], "assets": self._assets_sig()}

    def point_at(self, x: float, y: float, snap: str = "plan", radius: float = 0.05) -> dict:
        """A point from the plan editor, snapped there (its snap's name, the pick radius in m for trim, erase, along)."""
        if self.tool is None:
            raise ValueError("no tool: pick one first")
        p = [float(x), float(y)]
        self.point({"point": p, "snap": str(snap), "raw": p, "radius": max(float(radius), 1e-4)})
        return self.state_tool()

    # ---- drawing it: the drawings (their layers' colours), the sketch (with its points), the tool ----
    def _scale(self) -> float:
        """A mark's size in metres: about the same on screen whatever the plan's size."""
        e = self.extent()
        size = float(np.max(e[1] - e[0])) if e is not None else 4.0
        return float(np.clip(size / 250.0, 0.02, 0.4))

    MAX_3D = 60000  # a drawing's lines in the 3D view (the longest: a huge plan's shape; the plan editor has more)

    def draw(self) -> None:
        self.draw_drawings()
        self.draw_sketches()

    def draw_drawings(self) -> None:
        """The drawings in the 3D view, each at its height (z), in its layers' colours."""
        self.versions["drawings"] += 1
        s = self.app.scene.server.scene
        if hasattr(self.app.scene, "fit_ground"):
            self.app.scene.fit_ground(self.extent())
        for h in getattr(self, "_drawing_nodes", []):
            h.remove()
        self._drawing_nodes = []
        for k, dr in enumerate(self.data["drawings"]):
            d = self.drawings.get(k)
            if d is None or isinstance(d, Exception):
                continue
            segs, lay = d.visible(dr.get("hidden_layers", []))
            if not len(segs):
                continue
            R, t = self._T(dr)
            w = (np.asarray(segs, float).reshape(-1, 2) @ R.T + t).reshape(-1, 2, 2)
            lay = np.asarray(lay)
            if len(w) > self.MAX_3D:
                keep = np.argsort(-np.linalg.norm(w[:, 1] - w[:, 0], axis=1))[:self.MAX_3D]
                w, lay = w[keep], lay[keep]
            z = float(dr.get("z", 0.0)) + Z_DRAWING
            pts = np.concatenate([w, np.full((len(w), 2, 1), z)], axis=2).astype(np.float32)
            pal = np.array([d.colors[n] for n in d.layers], np.uint8).reshape(-1, 3)
            cols = pal[lay]
            cols = np.where(cols.astype(int).sum(axis=1, keepdims=True) > 600, 90, cols).astype(np.uint8)  # white on white: grey
            cols = np.repeat(cols[:, None, :], 2, axis=1)
            self._drawing_nodes.append(s.add_line_segments(f"/layout/drawing{k}", pts, colors=cols, thickness=1.5,
                                                           thickness_units="screen"))

    def draw_sketches(self) -> None:
        """The visible sketches in the 3D view, each at its height, with its grips (the ends, the arcs' centres)."""
        self.versions["sketches"] += 1
        s = self.app.scene.server.scene
        for h in getattr(self, "_sketch_nodes", []):
            h.remove()
        self._sketch_nodes = []
        r = self._scale() * 0.5
        for k, x in enumerate(self.data["sketches"]):
            if not x.get("visible", True):
                continue
            z = float(x.get("z", 0.0)) + Z_SKETCH
            lines, arcs = [list(v) for v in x["lines"]], [list(a) for a in x["arcs"]]
            segs = [[[x0, y0], [x1, y1]] for x0, y0, x1, y1 in lines]
            for a in arcs:
                P = _arc_points(*a)
                segs += [[P[i].tolist(), P[i + 1].tolist()] for i in range(len(P) - 1)]
            if not segs:
                continue
            pts = np.array([[[*a, z], [*b, z]] for a, b in segs], np.float32)
            color = SKETCH_COLOR if k == self.active else (161, 98, 7)
            self._sketch_nodes.append(s.add_line_segments(f"/layout/sketch{k}", pts, colors=color, thickness=2.5,
                                                          thickness_units="screen"))
            ends = [(x0, y0) for x0, y0, *_ in lines] + [(x1, y1) for *_, x1, y1 in lines]
            for cx, cy, rad, a0, a1 in arcs:
                if (a1 - a0) % 360 > 1e-6:
                    ends += [(cx + rad * math.cos(math.radians(a)), cy + rad * math.sin(math.radians(a))) for a in (a0, a1)]
            sq = snap_glyph("endpoint", r)
            marks = [sq + np.array([px, py, z], np.float32) for px, py in {(round(a, 6), round(b, 6)) for a, b in ends}]
            marks += [np.array([[[cx - r, cy, z], [cx + r, cy, z]], [[cx, cy - r, z], [cx, cy + r, z]]], np.float32)
                      for cx, cy, *_ in arcs]
            if marks:
                self._sketch_nodes.append(s.add_line_segments(f"/layout/sketch{k}_points", np.concatenate(marks),
                                                              colors=(124, 45, 18), thickness=1.5, thickness_units="screen"))
        self._draw_tool()

    def _draw_tool(self) -> None:
        """The tool's points so far (blue squares), in the 3D view (the plan editor draws the rest)."""
        s = self.app.scene.server.scene
        for h in getattr(self, "_tool_nodes", []):
            h.remove()
        self._tool_nodes = []
        t = self.tool
        if not t:
            return
        r = self._scale()
        for k, p in enumerate(t["points"]):
            self._tool_nodes.append(s.add_line_segments(
                f"/layout/tool/p{k}", snap_glyph("endpoint", 0.5 * r), colors=TOOL_COLOR, thickness=2.0,
                thickness_units="screen", position=(p[0], p[1], self.z() + Z_TOOL)))

    # ---- snapping ----
    def _targets(self):
        """Points to snap to (by kind) and every line piece (world)."""
        pts, kinds, segs = [], [], []
        for k, dr in enumerate(self.data["drawings"]):
            w = self.drawing_segments(k)
            if len(w):
                segs.append(w)
                pts += [w[:, 0], w[:, 1], w.mean(axis=1)]
                kinds += ["endpoint", "endpoint", "midpoint"]
            d = self.drawings.get(k)
            if d is not None and not isinstance(d, Exception) and d.inserts:
                R, t = self._T(dr)
                pts.append(np.array([i["pos"] for i in d.inserts], float) @ R.T + t)
                kinds.append("block")
        lines, arcs = self.sketch_lines_arcs()
        if lines:
            L = np.array(lines, float)
            pts += [L[:, :2], L[:, 2:], (L[:, :2] + L[:, 2:]) / 2]
            kinds += ["endpoint", "endpoint", "midpoint"]
            segs.append(L.reshape(-1, 2, 2))
        for cx, cy, r, a0, a1 in arcs:
            if (a1 - a0) % 360 > 1e-6:
                pts.append(np.array([[cx + r * math.cos(math.radians(a)), cy + r * math.sin(math.radians(a))] for a in (a0, a1)]))
                kinds.append("endpoint")
                mid = math.radians(a0 + ((a1 - a0) % 360) / 2)
                pts.append(np.array([[cx + r * math.cos(mid), cy + r * math.sin(mid)]]))
                kinds.append("midpoint")
            pts.append(np.array([[cx, cy]]))
            kinds.append("center")
            P = _arc_points(cx, cy, r, a0, a1)
            segs.append(np.stack([P[:-1], P[1:]], 1))
        for a in self.app.world.assets:  # the conveyors' ends, a curve's centre
            ends, centre = self._asset_ends(a)
            if ends:
                pts.append(np.array(ends, float))
                kinds.append("endpoint")
            if centre is not None:
                pts.append(np.array([centre], float))
                kinds.append("center")
        if self.tool and self.tool.get("start") is not None:  # the chain's first point (to close it)
            pts.append(np.array([self.tool["start"]], float))
            kinds.append("first point")
        return pts, kinds, (np.concatenate(segs) if segs else np.zeros((0, 2, 2)))

    def _asset_ends(self, a):
        from robotnode.assets.library import CATALOG, params_of

        if a.asset not in CATALOG:
            return [], None
        kind, p = params_of(a.asset, a.params)
        x, y, yaw = float(a.pos[0]), float(a.pos[1]), float(a.rpy[2])
        if kind in CURVED:
            rc = max(float(p["radius"]), float(p["width"]) / 2 + 0.05)
            return [[x + rc * math.cos(yaw + math.radians(d)), y + rc * math.sin(yaw + math.radians(d))]
                    for d in (p["start_deg"], p["end_deg"])], [x, y]
        if "length" in p and kind in (*LINEAR, "elevator"):
            return [[x, y], [x + float(p["length"]) * math.cos(yaw), y + float(p["length"]) * math.sin(yaw)]], None
        return [[x, y]], None

    @staticmethod
    def _kind_on(kind: str, on: set) -> bool:
        return (("endpoint" if kind in ("block", "first point") else kind) in on)

    def snap(self, p, radius: float) -> dict:
        """p snapped (CAD's order): an object snap (endpoint, block, intersection, centre: first; then a midpoint), the
        nearest point on a line, tracking (aligned with a point, a polar angle), the grid; ortho holds the direction
        from the last point horizontal or vertical. All off (F3): the point as it is (ortho still holds)."""
        from worldstudio.cad.sketch import intersections

        p = np.asarray(p, float)
        raw = [float(p[0]), float(p[1])]
        out = {"raw": raw, "radius": radius}
        last = np.array(self.tool["points"][-1], float) if self.tool and self.tool["points"] else None
        if self.ortho and last is not None:  # F8: the direction from the last point square to the axes
            d = p - last
            p = last + (np.array([d[0], 0.0]) if abs(d[0]) >= abs(d[1]) else np.array([0.0, d[1]]))
        on = set(self.snaps) if self.on else set()
        pts, kinds, segs = self._targets()
        if "intersection" in on and len(segs):
            a, b = segs[:, 0], segs[:, 1]
            ab = b - a
            u = np.clip(np.einsum("ij,ij->i", p - a, ab) / np.maximum(np.einsum("ij,ij->i", ab, ab), 1e-12), 0, 1)
            near = segs[np.linalg.norm(a + ab * u[:, None] - p, axis=1) < max(radius * 4, 0.2)][:200]
            cross = intersections([list(s.ravel()) for s in near], [])
            if cross:
                pts.append(np.array(cross, float))
                kinds.append("intersection")
        best = None
        for arr, kind in zip(pts, kinds):
            if not len(arr) or not self._kind_on(kind, on):
                continue
            dist = np.linalg.norm(arr - p, axis=1)
            k = int(np.argmin(dist))
            rank = 1 if kind == "midpoint" else 0.5 if kind == "intersection" else 0
            if dist[k] < radius and (best is None or (rank, dist[k]) < (best[0], best[1])):
                best = (rank, float(dist[k]), arr[k], kind)
        if best is not None:
            return {**out, "point": [float(best[2][0]), float(best[2][1])], "snap": best[3]}
        if "nearest" in on and len(segs):
            a, b = segs[:, 0], segs[:, 1]
            ab = b - a
            u = np.clip(np.einsum("ij,ij->i", p - a, ab) / np.maximum(np.einsum("ij,ij->i", ab, ab), 1e-12), 0, 1)
            q = a + ab * u[:, None]
            dist = np.linalg.norm(q - p, axis=1)
            k = int(np.argmin(dist))
            if dist[k] < radius:
                return {**out, "point": [float(q[k, 0]), float(q[k, 1])], "snap": "on a line"}
        tracked = self._track(p, radius, on, pts, kinds, last)
        if tracked is not None:
            return {**out, **tracked}
        if "grid" in on:
            g = self.grid
            if self.ortho and last is not None:  # the length along the held direction on the grid
                d = p - last
                L = float(np.hypot(*d))
                q = last + (round(L / g) * g / L) * d if L > 1e-12 else last
                return {**out, "point": [float(q[0]), float(q[1])], "snap": "ortho"}
            return {**out, "point": [float(round(p[0] / g) * g), float(round(p[1] / g) * g)], "snap": "grid"}
        return {**out, "point": [float(p[0]), float(p[1])], "snap": "ortho" if self.ortho and last is not None else "free"}

    def _track(self, p, radius: float, on: set, pts: list, kinds: list, last) -> dict | None:
        """CAD's object tracking: x or y lined up with a point of the drawings, the sketch, the equipment or the last
        point (align), the direction from the last point at a multiple of 15° (polar); the free coordinate (or the
        length) on the grid. "track" holds the guide lines (orange) to draw."""
        g = self.grid
        snap_grid = (lambda v: float(round(v / g) * g)) if "grid" in on else float  # noqa: E731
        ax = ay = None
        if "align" in on:
            feats = [np.asarray(a, float).reshape(-1, 2) for a, k in zip(pts, kinds) if len(a) and k != "intersection"]
            if last is not None:
                feats.append(last[None])
            F = np.concatenate(feats) if feats else np.zeros((0, 2))
            if len(F) > 20000:  # a big drawing: the points around the pointer
                F = F[np.abs(F - p).min(axis=1) < 20 * radius]
            d = np.linalg.norm(F - p, axis=1)
            tol = 0.6 * radius
            for axis in (0, 1):
                m = (np.abs(F[:, axis] - p[axis]) < tol) & (d > 1e-9)
                if m.any():
                    k = np.flatnonzero(m)[np.argmin(d[m])]
                    if axis == 0:
                        ax = F[k]
                    else:
                        ay = F[k]
        polar = None
        if "polar" in on and last is not None and not self.ortho:
            v = p - last
            length = float(np.hypot(*v))
            if length > radius:
                ang = math.degrees(math.atan2(v[1], v[0]))
                t = round(ang / 15.0) * 15.0
                if abs(length * math.sin(math.radians(ang - t))) < 0.6 * radius:
                    polar = (t, np.array([math.cos(math.radians(t)), math.sin(math.radians(t))]))
        q, snap, track = None, None, []
        if ax is not None and ay is not None:
            q, snap, track = np.array([ax[0], ay[1]]), "aligned x and y", [ax, ay]
        elif (ax is not None or ay is not None) and polar is not None:
            f, axis = (ax, 0) if ax is not None else (ay, 1)
            if abs(polar[1][axis]) > 0.05:
                s_ = (f[axis] - last[axis]) / polar[1][axis]
                if s_ > 0:
                    q, snap, track = last + s_ * polar[1], f"polar {polar[0] % 360:.0f}° and aligned", [f, last]
        if q is None and ax is not None:
            q, snap, track = np.array([ax[0], snap_grid(p[1])]), "aligned x", [ax]
        elif q is None and ay is not None:
            q, snap, track = np.array([snap_grid(p[0]), ay[1]]), "aligned y", [ay]
        elif q is None and polar is not None:
            q = last + max(snap_grid(float((p - last) @ polar[1])), 0.0) * polar[1]
            snap, track = f"polar {polar[0] % 360:.0f}°", [last]
        if q is None:
            return None
        return {"point": [float(q[0]), float(q[1])], "snap": snap,
                "track": [[[float(a[0]), float(a[1])], [float(q[0]), float(q[1])]] for a in track]}

    def _click(self, event) -> None:
        """A click in the 3D view while a tool is on (the plan editor is the main way): its floor point, snapped."""
        if self.tool is None:
            return
        o, d = np.asarray(event.ray_origin, float), np.asarray(event.ray_direction, float)
        if d[2] > -1e-6:
            return  # looking up: no floor there
        t = -o[2] / d[2]
        p, dist = (o + t * d)[:2], t * float(np.linalg.norm(d))
        with self.app.lock:
            try:
                self.point(self.snap(p, max(0.04, 0.012 * dist)))
            except Exception as e:  # noqa: BLE001  (a bad placement: said, the tool goes on)
                self.tool["note"] = str(e)
        self.app.changed()

    # ---- the tools ----
    def start(self, mode: str, asset: str | None = None, yaw_deg: float = 0.0, index: int | None = None) -> dict:
        from robotnode.assets.library import CATALOG, found

        modes = (*SKETCH_MODES, "place", "along", "point", "drawing", "robot")
        if mode not in modes:
            raise ValueError(f"a tool: {', '.join(modes)}")
        kind = None
        if mode in ("place", "along"):
            if asset not in CATALOG and asset not in found():
                raise ValueError("pick an asset of the library to place")
            kind = CATALOG[asset]["kind"] if asset in CATALOG else "file"   # (one from files has no length to draw: one click)
            if mode == "along" and kind not in (*LINEAR, *CURVED):
                raise ValueError(f"along a line: a conveyor (not a {kind})")
        if mode == "drawing" and not (index is not None and 0 <= int(index) < len(self.data["drawings"])):
            raise ValueError("which drawing (index)")
        if not self._click_on:
            self.app.scene.server.scene.on_click()(self._click)
            self._click_on = True
        self.tool = {"mode": mode, "asset": asset, "kind": kind, "yaw_deg": float(yaw_deg), "points": [], "last": None,
                     "note": "", "start": None, "chain": [], "index": None if index is None else int(index)}
        if mode not in ("drawing", "robot"):
            self.last_tool = (mode, asset, float(yaw_deg))
        self.tool["hint"] = self.hint()
        self._draw_tool()
        return self.state_tool()

    def repeat(self) -> dict | None:
        """CAD's Enter with no command: the last tool again."""
        if self.tool is None and self.last_tool is not None:
            mode, asset, yaw = self.last_tool
            return self.start(mode, asset, yaw)
        return self.state_tool()

    def stop(self) -> None:
        if self._click_on:
            try:
                self.app.scene.server.scene.remove_click_callback(self._click)
            except Exception:  # noqa: BLE001
                pass
            self._click_on = False
        self.tool = None
        self._draw_tool()

    def cancel(self) -> bool:
        """Esc: the piece in progress dropped (the tool stays); with none, False (the page then stops the tool)."""
        t = self.tool
        if not t or not t["points"]:
            return False
        t.update(points=[], start=None, chain=[], note="cancelled")
        t["hint"] = self.hint()
        self._draw_tool()
        return True

    def undo_point(self) -> None:
        """U (CAD's Undo inside a command): a line chain's last segment taken back, its point the current one; else
        the last point dropped."""
        t = self.tool
        if not t:
            return
        if t["mode"] == "line" and t["chain"]:
            k = t["chain"].pop()
            lines = [list(x) for x in self.sk["lines"]]
            if 0 <= k < len(lines):
                x0, y0, *_ = lines.pop(k)
                self._sketch_set(lines=lines)
                t["points"] = [[x0, y0]]
            if not t["chain"]:
                t["start"] = t["points"][0] if t["points"] else None
        elif t["points"]:
            t["points"].pop()
            if not t["points"]:
                t["start"] = None
        t["hint"] = self.hint()
        self._draw_tool()

    def close_chain(self) -> None:
        """C in a line chain (CAD's Close): a last segment back to the chain's start, the chain ended."""
        t = self.tool
        if not t or t["mode"] != "line" or not t["points"] or t["start"] is None or len(t["chain"]) < 2:
            raise ValueError("close: a line chain of two segments or more")
        self.point({"point": list(t["start"]), "snap": "first point", "raw": list(t["start"]), "radius": 0.05})
        self.finish()

    def hint(self) -> str:
        t = self.tool
        if not t:
            return ""
        n, mode, kind = len(t["points"]), t["mode"], t["kind"]
        what = (t["asset"] or "").replace("_", " ")
        if mode == "place":
            if kind in LINEAR:
                return [f"{what}: its start", f"{what}: its end (the next one starts there)"][min(n, 1)]
            if kind in CURVED:
                return [f"{what}: the circle's centre", f"{what}: where it starts (the radius)", f"{what}: where it ends"][min(n, 2)]
            if kind in ON_CONVEYOR:
                return f"{what}: click a conveyor (it goes across it there), or anywhere"
            return f"{what}: where it goes (turned {t['yaw_deg']:g}°)"
        hints = {"along": [f"{what}: click a line or an arc of the sketch or a drawing"],
                 "line": ["line: its first point", "line: the next point · U undo · C close · Enter or Esc: done"],
                 "rect": [f"rectangle (turned {t['yaw_deg']:g}°): a corner", "rectangle: the opposite corner (or @width,height)"],
                 "rect3": ["rectangle by 3 points: a corner", "rectangle: its first side's end (its direction, its length)",
                           "rectangle: its width (a point, or type it)"],
                 "circle": ["circle: its centre", "circle: a point on it (or type the radius)"],
                 "arc": ["arc: its centre", "arc: where it starts (or type the radius)", "arc: where it ends (the shorter way)"],
                 "trim": ["trim: click the piece to cut away"], "extend": ["extend: click near the end of a line"],
                 "erase": ["erase: click a line or arc"], "point": ["measure: click a point"],
                 "robot": [f"{Path(what).name}: click where it stands (on the floor or a bench)",
                           f"{Path(what).name}: Add it here, or click another place"],
                 "drawing": ["drawing: click where its anchor goes (its crop's lower-left corner)"]}[mode]
        return hints[min(n, len(hints) - 1)]

    def state_tool(self) -> dict | None:
        t = self.tool
        if not t:
            return None
        return {**{k: t[k] for k in ("mode", "asset", "kind", "yaw_deg", "points", "last", "note", "hint", "index")},
                "segments": len(t["chain"])}

    def type_point(self, text: str, toward=None) -> dict:
        t = self.tool
        if t is None:
            raise ValueError("no tool: pick one first")
        text = text.strip().replace(" ", "")
        last = np.array(t["points"][-1], float) if t["points"] else None
        try:
            if "<" in text:
                length, angle = (float(v) for v in text.split("<"))
                if last is None:
                    raise ValueError("length<angle needs a last point")
                q = last + length * np.array([math.cos(math.radians(angle)), math.sin(math.radians(angle))])
            elif text.startswith("@"):
                dx, dy = (float(v) for v in text[1:].split(","))
                if last is None:
                    raise ValueError("@dx,dy needs a last point")
                q = last + [dx, dy]
            elif "," in text:
                x, y = (float(v) for v in text.split(","))
                q = np.array([x, y])
            else:
                v = float(text)
                if last is None:
                    raise ValueError("a bare number needs a last point")
                if len(t["points"]) == 1 and (t["mode"] in ("circle", "arc") or t["kind"] in CURVED):
                    q = last + [v, 0.0]  # a radius
                elif t["mode"] == "rect3" and len(t["points"]) == 2:  # the width, to the left of the first side
                    e = last - np.array(t["points"][0], float)
                    q = last + v * np.array([-e[1], e[0]]) / max(float(np.linalg.norm(e)), 1e-12)
                else:  # a length: towards the pointer (CAD's direct distance), else along the last direction
                    if toward is not None and np.linalg.norm(np.subtract(toward, last)) > 1e-9:
                        d = np.subtract(toward, last)
                    else:
                        prev = np.array(t["points"][-2], float) if len(t["points"]) > 1 else last - [1.0, 0.0]
                        d = last - prev
                    q = last + v * d / max(float(np.linalg.norm(d)), 1e-12)
        except ValueError as e:
            raise ValueError(f"'{text}': {e}" if "needs" in str(e) else f"'{text}': type x,y · @dx,dy · length<angle")
        self.point({"point": [float(q[0]), float(q[1])], "snap": "typed", "raw": [float(q[0]), float(q[1])], "radius": 0.05})
        return self.state_tool()

    def _sketch_set(self, lines=None, arcs=None, index: int | None = None) -> None:
        """A sketch's lines or arcs (the active one's by default) set: one undo step, its 3D drawing again."""
        clean = lambda xs: [[round(float(v), 6) for v in x] for x in xs]  # noqa: E731
        x = self.sk if index is None else self.data["sketches"][int(index)]
        self.app._snapshot()
        if lines is not None:
            x["lines"] = clean(lines)
        if arcs is not None:
            x["arcs"] = clean(arcs)
        self.app.dirty = True
        self.draw_sketches()

    def point(self, hit: dict) -> None:
        """A point for the tool (a click, snapped; or typed)."""
        from worldstudio.cad import sketch as cad

        t = self.tool
        t["last"] = hit
        t["note"] = ""
        pts = t["points"]
        pts.append(hit["point"])
        mode = t["mode"]
        sk = self.sk
        lines, arcs = [list(x) for x in sk["lines"]], [list(a) for a in sk["arcs"]]
        if mode == "point":
            t["note"] = f"{hit['point'][0]:.4f}, {hit['point'][1]:.4f} m ({hit['snap']})"
            if len(pts) == 2:
                d = np.subtract(pts[1], pts[0])
                t["note"] += f" · from the last: {float(np.hypot(*d)):.4f} m < {math.degrees(math.atan2(d[1], d[0])) % 360:.1f}°"
            t["points"] = [hit["point"]]
        elif mode == "drawing":
            k = t["index"]
            self.update_drawing(k, {"pos": [round(hit["point"][0], 6), round(hit["point"][1], 6)]})
            t["note"] = f"{Path(self.data['drawings'][k]['file']).name} placed at {hit['point'][0]:.3f}, {hit['point'][1]:.3f}"
            self.stop()
            return
        elif mode == "line":
            if t["start"] is None:
                t["start"] = list(hit["point"])
            if len(pts) >= 2:
                (x0, y0), (x1, y1) = pts[-2:]
                if math.hypot(x1 - x0, y1 - y0) > 1e-4:
                    self._sketch_set(lines=lines + [[x0, y0, x1, y1]])
                    t["chain"].append(len(lines))
                t["points"] = [pts[-1]]
        elif mode in ("rect", "rect3") and len(pts) == (2 if mode == "rect" else 3):
            c = rect_corners(mode, pts, t["yaw_deg"])
            if c is not None:
                self._sketch_set(lines=lines + [[*c[i], *c[(i + 1) % 4]] for i in range(4)])
            t["points"] = []
        elif mode == "circle" and len(pts) == 2:
            r = float(np.linalg.norm(np.subtract(pts[1], pts[0])))
            if r > 1e-3:
                self._sketch_set(arcs=arcs + [[pts[0][0], pts[0][1], r, 0.0, 0.0]])
            t["points"] = []
        elif mode == "arc" and len(pts) == 3:
            c, a, b = (np.array(x) for x in pts)
            r = float(np.linalg.norm(a - c))
            a0 = math.degrees(math.atan2(*(a - c)[::-1]))
            sweep = (math.degrees(math.atan2(*(b - c)[::-1])) - a0 + 180) % 360 - 180
            if r > 1e-3 and abs(sweep) > 0.5:
                s0, s1 = (a0, a0 + sweep) if sweep > 0 else (a0 + sweep, a0)
                self._sketch_set(arcs=arcs + [[c[0], c[1], r, s0 % 360, s1 % 360]])
            t["points"] = []
        elif mode in ("trim", "extend", "erase"):
            t["points"] = []
            op = {"trim": cad.trim, "extend": cad.extend, "erase": cad.erase}[mode]
            nl, na, note = op(lines, arcs, hit["raw"], max(hit.get("radius", 0.05), 0.05))
            t["note"] = note
            if nl != lines or na != arcs:
                self._sketch_set(lines=nl, arcs=na)
        elif mode == "along":
            t["points"] = []
            self._along(hit)
        elif mode == "robot":  # the place only: the page then asks for the robot there (robots.py), which opens the project again
            t["points"] = [hit["point"]]
            t["note"] = f"at {hit['point'][0]:.3f}, {hit['point'][1]:.3f} m"
        elif mode == "place":
            self._place(hit)
        t["hint"] = self.hint()
        self._draw_tool()

    def finish(self) -> None:
        if self.tool:
            self.tool.update(points=[], start=None, chain=[])
            self.tool["hint"] = self.hint()
            self._draw_tool()

    # ---- placing the library's assets ----
    def _add(self, params: dict, pos, yaw: float) -> str:
        """The tool's asset at pos (on the floor), turned by yaw, its numbers; one edit (one undo step)."""
        t, app = self.tool, self.app
        name = app._new_name(Path(t["asset"]).stem if t["asset"].endswith(".urdf") else t["asset"])
        entry = {"name": name, "asset": t["asset"], "pos": [round(float(pos[0]), 6), round(float(pos[1]), 6), round(self.z(), 6)]}
        if abs(yaw) > 1e-9:
            entry["rpy"] = [0.0, 0.0, round(float(yaw), 6)]
        if params:
            entry["params"] = {k: (round(v, 4) if isinstance(v, float) else v) for k, v in params.items()}
        app._set_objects(app._objects(), assets=app._assets() + [entry])
        app._a_select("asset", name)
        t["note"] = f"{name} placed"
        return name

    def _place(self, hit: dict) -> None:
        t = self.tool
        pts, kind = t["points"], t["kind"]
        if kind in LINEAR:
            if len(pts) == 2:
                (x0, y0), (x1, y1) = pts
                L = math.hypot(x1 - x0, y1 - y0)
                if L > 0.05:
                    self._add({"length": L}, [x0, y0], math.atan2(y1 - y0, x1 - x0))
                t["points"] = [pts[1]]  # the next one starts at this end
            return
        if kind in CURVED:
            if len(pts) == 3:
                c, a, b = (np.array(x) for x in pts)
                rc = float(np.linalg.norm(a - c))
                a0 = math.degrees(math.atan2(*(a - c)[::-1]))
                sweep = (math.degrees(math.atan2(*(b - c)[::-1])) - a0 + 180) % 360 - 180
                if rc > 0.1 and abs(sweep) > 1:
                    self._add({"radius": rc, "start_deg": a0, "end_deg": a0 + sweep}, c, 0.0)
                t["points"] = []
            return
        t["points"] = []
        if kind in ON_CONVEYOR:
            on = self.on_conveyor(hit["point"])
            if on is not None:
                h, w = on["height"], on["width"]
                params = {"source": {"height": h, "width": w},
                          "ir_sensor": {"span": w + 0.3, "beam_height": h + 0.1},
                          "laser_banner": {"span": w + 0.3, "beam_bottom": h + 0.05, "beam_top": h + 0.35}}[kind]
                self._add(params, on["point"], on["yaw"])
                t["note"] = f"{t['note']} on {on['id']}"
                return
        self._add({}, hit["point"], math.radians(t["yaw_deg"]))

    def on_conveyor(self, xy) -> dict | None:
        """The conveyor under a point: the point on its axis, its heading there, its height and width."""
        from robotnode.assets.library import CATALOG, params_of

        xy = np.asarray(xy, float)
        for a in self.app.world.assets:
            if a.asset not in CATALOG:
                continue
            kind, p = params_of(a.asset, a.params)
            if kind not in CONVEYOR_KINDS:
                continue
            yaw = float(a.rpy[2])
            rel = xy - np.asarray(a.pos[:2], float)
            loc = np.array([[math.cos(yaw), math.sin(yaw)], [-math.sin(yaw), math.cos(yaw)]]) @ rel
            if kind in CURVED:
                rc = max(float(p["radius"]), float(p["width"]) / 2 + 0.05)
                r, ang = float(np.hypot(*loc)), math.degrees(math.atan2(loc[1], loc[0]))
                lo, hi = sorted((p["start_deg"], p["end_deg"]))
                ang = ang if lo <= ang <= hi else ang + 360 if lo <= ang + 360 <= hi else ang - 360
                if abs(r - rc) <= p["width"] / 2 + 0.05 and lo - 1 <= ang <= hi + 1:
                    turn = 90 if p["end_deg"] > p["start_deg"] else -90
                    th = yaw + math.radians(ang)
                    return {"id": a.name, "point": [a.pos[0] + rc * math.cos(th), a.pos[1] + rc * math.sin(th)],
                            "yaw": th + math.radians(turn), "height": float(p["height"]), "width": float(p["width"])}
            elif -0.05 <= loc[0] <= float(p["length"]) + 0.05 and abs(loc[1]) <= float(p["width"]) / 2 + 0.05:
                pt = np.asarray(a.pos[:2], float) + loc[0] * np.array([math.cos(yaw), math.sin(yaw)])
                return {"id": a.name, "point": pt.tolist(), "yaw": yaw, "height": float(p["height"]),
                        "width": float(p["width"])}
        return None

    def _along(self, hit: dict) -> None:
        """A conveyor along the sketch's or a drawing's line (an arc: a curved one) nearest the click."""
        from worldstudio.cad.sketch import nearest

        t = self.tool
        L, A = self.sketch_lines_arcs()
        sk = {"lines": L, "arcs": A}
        r = max(hit.get("radius", 0.05), 0.08)
        n = nearest(L, A, hit["raw"], r)
        if n and n[0] == "arc" and t["kind"] in CURVED:
            cx, cy, rad, a0, a1 = sk["arcs"][n[1]]
            sweep = (a1 - a0) % 360 or 360.0
            self._add({"radius": rad, "start_deg": a0, "end_deg": a0 + sweep}, [cx, cy], 0.0)
            return
        seg = None
        if n and n[0] == "line":
            seg = sk["lines"][n[1]]
        else:  # a drawing's piece
            p = np.asarray(hit["raw"], float)
            for k in range(len(self.data["drawings"])):
                w = self.drawing_segments(k)
                if not len(w):
                    continue
                a, b = w[:, 0], w[:, 1]
                ab = b - a
                u = np.clip(np.einsum("ij,ij->i", p - a, ab) / np.maximum(np.einsum("ij,ij->i", ab, ab), 1e-12), 0, 1)
                dist = np.linalg.norm(a + ab * u[:, None] - p, axis=1)
                j = int(np.argmin(dist))
                if dist[j] < r:
                    seg = [*w[j, 0], *w[j, 1]]
                    break
        if seg is None:
            t["note"] = "no line there"
            return
        if t["kind"] not in LINEAR:
            t["note"] = "a curved conveyor goes along an arc"
            return
        x0, y0, x1, y1 = seg
        self._add({"length": math.hypot(x1 - x0, y1 - y0)}, [x0, y0], math.atan2(y1 - y0, x1 - x0))

    def state(self) -> dict:
        return {"drawings": self.drawing_info(), "sketch": {"lines": len(self.sk["lines"]), "arcs": len(self.sk["arcs"])},
                "sketches": [{"name": x["name"], "z": float(x.get("z", 0.0)), "visible": bool(x.get("visible", True)),
                              "lines": len(x["lines"]), "arcs": len(x["arcs"])} for x in self.data["sketches"]],
                "active": self.active,
                "tool": self.state_tool(), "snaps": list(self.snaps), "grid": self.grid, "on": self.on,
                "ortho": self.ortho, "repeat": None if self.last_tool is None else self.last_tool[0],
                "versions": self.plan_versions()}

    def _assets_sig(self) -> int:
        """Changes when the equipment does (the plan editor then reads the plan again)."""
        return hash(tuple((a.name, a.asset, tuple(np.round(a.pos, 4)), tuple(np.round(a.rpy, 4)), repr(sorted((a.params or {}).items())))
                          for a in self.app.world.assets)) & 0xFFFFFFF
