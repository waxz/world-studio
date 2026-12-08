"""The Layout tab: the floor plan and placing equipment on it, as the main studio's Layout tab does (studio/app.py's
tools, studio/cad: copied): drawings (DXF) on the floor, a sketch drawn like CAD, the asset library placed by clicks in
the 3D view, every click snapped.

The project file keeps it (layout:): drawings [{file, units, origin, pos: [x, y], yaw_deg, hidden_layers}], the sketch
{lines: [[x0, y0, x1, y1]], arcs: [[cx, cy, r, a0, a1]]} (m, degrees counter-clockwise; a circle 0 -> 360).

Tools (layout_tool {mode, asset?, yaw?}; a click in the 3D view, or a typed point layout_input {text}: "x,y",
"@dx,dy" from the last point, "length<angle", a bare number: a length along the last direction, or a radius):

  sketch   line (a chain; Finish ends it), rect (two corners), circle (centre, a point on it), arc (centre, start, end),
           trim, extend, erase (click the line or arc)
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

Snaps (layout_snaps {snaps, grid}): endpoint (sketch and drawing ends, block inserts, conveyors' ends), midpoint,
center (arcs, curved conveyors), intersection, nearest (on a line), grid.
"""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np

SKETCH_MODES = ("line", "rect", "circle", "arc", "trim", "extend", "erase")
SNAPS = ("endpoint", "midpoint", "center", "intersection", "nearest", "grid")
LINEAR = ("belt", "roller", "diverter", "wheel_sorter")
CURVED = ("curved_belt", "curved_roller")
ON_CONVEYOR = ("ir_sensor", "laser_banner", "source")
CONVEYOR_KINDS = (*LINEAR, *CURVED, "elevator")


class Layout:
    def __init__(self, app):
        self.app = app
        self.data = app.project.layout  # the project's layout: (the same dict, saved with the project)
        self.data.setdefault("drawings", [])
        self.data.setdefault("sketch", {"lines": [], "arcs": []})
        self.drawings: dict[int, object] = {}  # index -> dxf.Drawing, or the error reading it
        self.tool = None
        self.snaps = list(SNAPS)
        self.grid = 0.05
        self._click_on = False
        self.read_drawings()
        self.draw()

    # ---- the drawings ----
    def base(self) -> Path:
        return Path(self.app.project.path).parent if self.app.project.path else Path.cwd()

    def read_drawings(self) -> None:
        from worldstudio.cad import dxf

        self.drawings = {}
        for k, dr in enumerate(self.data["drawings"]):
            f = Path(dr["file"])
            f = f if f.is_absolute() else self.base() / f
            try:
                self.drawings[k] = dxf.read(f, dr.get("units", "auto"), origin=dr.get("origin", "lower_left"))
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
        return (segs.reshape(-1, 2) @ R.T + t).reshape(-1, 2, 2)

    def add_drawing(self, name: str, data: bytes, units: str = "auto") -> dict:
        """A DXF uploaded: saved beside the project (drawings/), read, put on the floor at 0, 0."""
        name = Path(name).name
        if Path(name).suffix.lower() != ".dxf":
            raise ValueError("a drawing: a .dxf file (DWG: save it as DXF first)")
        folder = self.base() / "drawings"
        folder.mkdir(parents=True, exist_ok=True)
        (folder / name).write_bytes(data)
        self.app._snapshot()
        self.data["drawings"].append({"file": f"drawings/{name}", "units": units, "origin": "lower_left",
                                      "pos": [0.0, 0.0], "yaw_deg": 0.0, "hidden_layers": []})
        self.read_drawings()
        d = self.drawings[len(self.data["drawings"]) - 1]
        if isinstance(d, Exception):
            self.data["drawings"].pop()
            self.read_drawings()
            raise ValueError(f"{name}: {d}")
        self.app.dirty = True
        self.draw()
        return {"index": len(self.data["drawings"]) - 1}

    def update_drawing(self, index: int, fields: dict) -> None:
        bad = set(fields) - {"pos", "yaw_deg", "units", "origin", "hidden_layers"}
        if bad:
            raise ValueError(f"a drawing: no {', '.join(sorted(bad))}")
        self.app._snapshot()
        dr = self.data["drawings"][int(index)]
        reread = any(k in fields and fields[k] != dr.get(k) for k in ("units", "origin"))
        dr.update({k: v for k, v in fields.items()})
        if reread:
            self.read_drawings()
        self.app.dirty = True
        self.draw()

    def remove_drawing(self, index: int) -> None:
        self.app._snapshot()
        self.data["drawings"].pop(int(index))
        self.read_drawings()
        self.app.dirty = True
        self.draw()

    def drawing_info(self) -> list[dict]:
        from worldstudio.cad import dxf

        out = []
        for k, dr in enumerate(self.data["drawings"]):
            d = self.drawings.get(k)
            if isinstance(d, Exception) or d is None:
                out.append({**dr, "index": k, "error": str(d)})
                continue
            s = dxf.summary(d, dr.get("hidden_layers", []))
            out.append({**dr, "index": k, "units_found": s["units"], "size": s["size"], "segments": s["segments"],
                        "layers": [{k2: x[k2] for k2 in ("name", "count", "color", "hidden")} for x in s["layers"]],
                        "blocks": [{"name": b["name"], "count": b["count"]} for b in s["blocks"]][:50],
                        "warnings": s["warnings"][:5]})
        return out

    # ---- drawing it: the drawings (their layers' colours), the sketch (orange), the tool's points ----
    def draw(self) -> None:
        from worldstudio.cad.sketch import flatten

        s = self.app.scene.server.scene
        for h in getattr(self, "_nodes", []):
            h.remove()
        self._nodes = []
        for k, dr in enumerate(self.data["drawings"]):
            d = self.drawings.get(k)
            if d is None or isinstance(d, Exception):
                continue
            segs, lay = d.visible(dr.get("hidden_layers", []))
            if not len(segs):
                continue
            R, t = self._T(dr)
            w = (segs.reshape(-1, 2) @ R.T + t).reshape(-1, 2, 2)
            pts = np.concatenate([w, np.full((len(w), 2, 1), 0.004)], axis=2).astype(np.float32)
            cols = np.array([d.colors[d.layers[i]] for i in lay], np.uint8)
            cols = np.repeat(cols[:, None, :], 2, axis=1)
            self._nodes.append(s.add_line_segments(f"/layout/drawing{k}", pts, colors=cols, line_width=1.5))
        sk = self.data["sketch"]
        segs = [list(x) for x in sk["lines"]] + flatten([list(a) for a in sk["arcs"]])
        if segs:
            pts = np.array([[[x0, y0, 0.006], [x1, y1, 0.006]] for x0, y0, x1, y1 in segs], np.float32)
            self._nodes.append(s.add_line_segments("/layout/sketch", pts, colors=(249, 115, 22), line_width=2.5))
        self._draw_tool()

    def _draw_tool(self) -> None:
        s = self.app.scene.server.scene
        for h in getattr(self, "_tool_nodes", []):
            h.remove()
        self._tool_nodes = []
        t = self.tool
        if not t:
            return
        for k, p in enumerate(t["points"]):
            self._tool_nodes.append(s.add_icosphere(f"/layout/tool/p{k}", radius=0.025, color=(37, 99, 235),
                                                    position=(p[0], p[1], 0.01)))
        if len(t["points"]) >= 2:
            P = np.array([[*p, 0.01] for p in t["points"]], np.float32)
            self._tool_nodes.append(s.add_line_segments("/layout/tool/path", np.stack([P[:-1], P[1:]], 1),
                                                         colors=(37, 99, 235), line_width=2.0))
        last = t.get("last")
        if last:  # where the last click snapped
            self._tool_nodes.append(s.add_icosphere("/layout/tool/snap", radius=0.035, color=(22, 163, 74),
                                                    position=(last["point"][0], last["point"][1], 0.012)))

    # ---- snapping ----
    def _targets(self):
        """Points to snap to (by kind) and every line piece (world)."""
        from worldstudio.cad.sketch import flatten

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
                kinds.append("endpoint")
        sk = self.data["sketch"]
        lines, arcs = [list(x) for x in sk["lines"]], [list(a) for a in sk["arcs"]]
        if lines:
            L = np.array(lines, float)
            pts += [L[:, :2], L[:, 2:], (L[:, :2] + L[:, 2:]) / 2]
            kinds += ["endpoint", "endpoint", "midpoint"]
            segs.append(L.reshape(-1, 2, 2))
        for cx, cy, r, a0, a1 in arcs:
            full = (a1 - a0) % 360 < 1e-6
            if not full:
                pts.append(np.array([[cx + r * math.cos(math.radians(a)), cy + r * math.sin(math.radians(a))] for a in (a0, a1)]))
                kinds.append("endpoint")
            pts.append(np.array([[cx, cy]]))
            kinds.append("center")
        if arcs:
            segs.append(np.array(flatten(arcs), float).reshape(-1, 2, 2))
        for a in self.app.world.assets:  # the conveyors' ends, a curve's centre
            ends, centre = self._asset_ends(a)
            if ends:
                pts.append(np.array(ends, float))
                kinds.append("endpoint")
            if centre is not None:
                pts.append(np.array([centre], float))
                kinds.append("center")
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

    def snap(self, p, radius: float) -> dict:
        """p snapped: an endpoint, intersection or centre (first), a midpoint, the nearest point on a line, the grid."""
        from worldstudio.cad.sketch import intersections

        p = np.asarray(p, float)
        on = set(self.snaps)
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
            if not len(arr) or kind not in on:
                continue
            dist = np.linalg.norm(arr - p, axis=1)
            k = int(np.argmin(dist))
            rank = 1 if kind == "midpoint" else 0.5 if kind == "intersection" else 0
            if dist[k] < radius and (best is None or (rank, dist[k]) < (best[0], best[1])):
                best = (rank, float(dist[k]), arr[k], kind)
        raw = [float(p[0]), float(p[1])]
        if best is not None:
            return {"point": [float(best[2][0]), float(best[2][1])], "snap": best[3], "raw": raw, "radius": radius}
        if "nearest" in on and len(segs):
            a, b = segs[:, 0], segs[:, 1]
            ab = b - a
            u = np.clip(np.einsum("ij,ij->i", p - a, ab) / np.maximum(np.einsum("ij,ij->i", ab, ab), 1e-12), 0, 1)
            q = a + ab * u[:, None]
            dist = np.linalg.norm(q - p, axis=1)
            k = int(np.argmin(dist))
            if dist[k] < radius:
                return {"point": [float(q[k, 0]), float(q[k, 1])], "snap": "on a line", "raw": raw, "radius": radius}
        if "grid" in on:
            g = self.grid
            return {"point": [float(round(p[0] / g) * g), float(round(p[1] / g) * g)], "snap": "grid", "raw": raw,
                    "radius": radius}
        return {"point": raw, "snap": "free", "raw": raw, "radius": radius}

    # ---- the tools ----
    def start(self, mode: str, asset: str | None = None, yaw_deg: float = 0.0) -> dict:
        from robotnode.assets.library import CATALOG

        if mode not in (*SKETCH_MODES, "place", "along", "point"):
            raise ValueError(f"a tool: {', '.join((*SKETCH_MODES, 'place', 'along', 'point'))}")
        kind = None
        if mode in ("place", "along"):
            if asset not in CATALOG:
                raise ValueError("pick an asset of the library to place")
            kind = CATALOG[asset]["kind"]
            if mode == "along" and kind not in (*LINEAR, *CURVED):
                raise ValueError(f"along a line: a conveyor (not a {kind})")
        if not self._click_on:
            self.app.scene.server.scene.on_click()(self._click)
            self._click_on = True
        self.tool = {"mode": mode, "asset": asset, "kind": kind, "yaw_deg": float(yaw_deg), "points": [], "last": None,
                     "note": ""}
        self.tool["hint"] = self.hint()
        self._draw_tool()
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
                 "line": ["line: its start", "line: the next point (Finish ends the chain)"],
                 "rect": ["rectangle: a corner", "rectangle: the opposite corner"],
                 "circle": ["circle: its centre", "circle: a point on it (or type the radius)"],
                 "arc": ["arc: its centre", "arc: where it starts", "arc: where it ends (the shorter way)"],
                 "trim": ["trim: click the piece to cut away"], "extend": ["extend: click near the end of a line"],
                 "erase": ["erase: click a line or arc"], "point": ["click a point: its coordinates"]}[mode]
        return hints[min(n, len(hints) - 1)]

    def state_tool(self) -> dict | None:
        t = self.tool
        if not t:
            return None
        return {k: t[k] for k in ("mode", "asset", "kind", "yaw_deg", "points", "last", "note", "hint")}

    def _click(self, event) -> None:
        if self.tool is None:
            return
        o, d = np.asarray(event.ray_origin, float), np.asarray(event.ray_direction, float)
        if d[2] > -1e-6:
            return  # looking up: no floor there
        t = -o[2] / d[2]
        p = (o + t * d)[:2]
        with self.app.lock:
            try:
                self.point(self.snap(p, max(0.04, 0.012 * t)))
            except Exception as e:  # noqa: BLE001  (a bad placement: said, the tool goes on)
                self.tool["note"] = str(e)
        self.app.changed()

    def type_point(self, text: str) -> dict:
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
                else:
                    prev = np.array(t["points"][-2], float) if len(t["points"]) > 1 else last - [1.0, 0.0]
                    dvec = (last - prev) / max(np.linalg.norm(last - prev), 1e-12)
                    q = last + v * dvec
        except ValueError as e:
            raise ValueError(f"'{text}': {e}" if "needs" in str(e) else f"'{text}': type x,y · @dx,dy · length<angle")
        self.point({"point": [float(q[0]), float(q[1])], "snap": "typed", "raw": [float(q[0]), float(q[1])], "radius": 0.05})
        return self.state_tool()

    def _sketch_set(self, lines=None, arcs=None) -> None:
        clean = lambda xs: [[round(float(v), 6) for v in x] for x in xs]  # noqa: E731
        self.app._snapshot()
        if lines is not None:
            self.data["sketch"]["lines"] = clean(lines)
        if arcs is not None:
            self.data["sketch"]["arcs"] = clean(arcs)
        self.app.dirty = True
        self.draw()

    def point(self, hit: dict) -> None:
        """A point for the tool (a click, snapped; or typed)."""
        from worldstudio.cad import sketch as cad

        t = self.tool
        t["last"] = hit
        t["note"] = ""
        pts = t["points"]
        pts.append(hit["point"])
        mode, kind = t["mode"], t["kind"]
        sk = self.data["sketch"]
        lines, arcs = [list(x) for x in sk["lines"]], [list(a) for a in sk["arcs"]]
        if mode == "point":
            t["note"] = f"{hit['point'][0]:.4f}, {hit['point'][1]:.4f} m ({hit['snap']})"
            t["points"] = [hit["point"]]
        elif mode == "line":
            if len(pts) >= 2:
                (x0, y0), (x1, y1) = pts[-2:]
                if math.hypot(x1 - x0, y1 - y0) > 1e-4:
                    self._sketch_set(lines=lines + [[x0, y0, x1, y1]])
                t["points"] = [pts[-1]]
        elif mode == "rect" and len(pts) == 2:
            (x0, y0), (x1, y1) = pts
            c = [[x0, y0], [x1, y0], [x1, y1], [x0, y1]]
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
        elif mode == "place":
            self._place(hit)
        t["hint"] = self.hint()
        self._draw_tool()

    def finish(self) -> None:
        if self.tool:
            self.tool["points"] = []
            self.tool["hint"] = self.hint()
            self._draw_tool()

    # ---- placing the library's assets ----
    def _add(self, params: dict, pos, yaw: float) -> str:
        """The tool's asset at pos (on the floor), turned by yaw, its numbers; one edit (one undo step)."""
        from robotnode.assets.library import CATALOG

        t, app = self.tool, self.app
        name = app._new_name(t["asset"] if t["asset"] in CATALOG else Path(t["asset"]).stem)
        entry = {"name": name, "asset": t["asset"], "pos": [round(float(pos[0]), 6), round(float(pos[1]), 6), 0.0]}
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
        sk = self.data["sketch"]
        r = max(hit.get("radius", 0.05), 0.08)
        n = nearest([list(x) for x in sk["lines"]], [list(a) for a in sk["arcs"]], hit["raw"], r)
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
        return {"drawings": self.drawing_info(), "sketch": {"lines": len(self.data["sketch"]["lines"]),
                                                            "arcs": len(self.data["sketch"]["arcs"])},
                "tool": self.state_tool(), "snaps": list(self.snaps), "grid": self.grid}
