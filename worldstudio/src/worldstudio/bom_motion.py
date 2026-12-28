"""Joints, motion and collision for an assembly's parts (the BOM check's exploded page, bom_report.html; served by bom_web.py).

A joint moves a set of parts (its body) about an axis of the assembly as built:

    {"name": "j1", "type": "revolute" | "prismatic", "parent": "" (the base) | another joint's name,
     "subs": ["Link1"], "parts": [12, 13],          # its body: whole sub-assemblies, and single parts by id (the parts win)
     "point": [x, y, z], "dir": [dx, dy, dz],       # mm, the assembly's frame as built
     "lo": -170, "hi": 170,                          # degrees (revolute) or mm (prismatic); none: free
     "mimic": {"joint": "j7", "ratio": 8.0, "offset": 0.0}}   # follows another: q = ratio * q_other + offset (its units per the other's)

A body moves with its parent: T(child) = T(parent) . M(joint, q), M about the joint's axis as built. The page does the same in
JavaScript (bodyMatrices); the collision check here uses the scan's full meshes with Coal: every pair of parts in different bodies,
the pairs already touching as built (a screw in its hole, a bearing in its seat: closer than REST_TOUCH) left out.
"""

from __future__ import annotations

import math
import threading
import time
from pathlib import Path

import numpy as np

REST_TOUCH = 0.05      # mm: parts this close as built are joined (screwed, pressed, seated), never a collision
_models: dict = {}      # run key -> CollisionModel
_lock = threading.Lock()


# ---------------------------------------------------------------- the joints
def _rot(d: np.ndarray, th: float) -> np.ndarray:
    d = d / (np.linalg.norm(d) or 1.0)
    K = np.array([[0, -d[2], d[1]], [d[2], 0, -d[0]], [-d[1], d[0], 0]])
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K


def limits(j: dict) -> tuple[float | None, float | None]:
    """A joint's range (degrees, mm): its two limits; one limit only: the other end the page's default (180 degrees, 50 mm either way), or a
    whole range from the limit when that lies past it; none: (None, None), free."""
    lo, hi = j.get("lo"), j.get("hi")
    if lo is None and hi is None:
        return None, None
    end = 50.0 if j.get("type") == "prismatic" else 180.0
    if hi is None:
        hi = end if float(lo) < end else float(lo) + 2 * end
    if lo is None:
        lo = -end if float(hi) > -end else float(hi) - 2 * end
    return float(lo), float(hi)


def joint_values(joints: list[dict], values: dict) -> dict:
    """Each joint's value: its own, or its leader's times the ratio (mimic), clamped to its limits."""
    out = {}
    by = {j["name"]: j for j in joints}

    def val(n, depth=0):
        if n in out:
            return out[n]
        j = by[n]
        m = j.get("mimic") or {}
        if m.get("joint") in by and depth < 16:
            v = float(m.get("ratio", 1.0)) * val(m["joint"], depth + 1) + float(m.get("offset", 0.0))
        else:
            v = float(values.get(n, 0.0))
        lo, hi = j.get("lo"), j.get("hi")
        if not m.get("joint"):   # (one limit alone holds too)
            v = v if lo is None else max(v, float(lo))
            v = v if hi is None else min(v, float(hi))
        out[n] = v
        return v

    for j in joints:
        val(j["name"])
    return out


def body_transforms(joints: list[dict], values: dict) -> dict:
    """{joint name: 4x4 transform of its body} ("" is the base: the identity)."""
    q = joint_values(joints, values)
    by = {j["name"]: j for j in joints}
    T: dict = {"": np.eye(4)}

    def get(n, depth=0):
        if n in T:
            return T[n]
        if n not in by or depth > 32:
            return np.eye(4)
        j = by[n]
        parent = get(j.get("parent") or "", depth + 1) if (j.get("parent") or "") != n else np.eye(4)
        p, d = np.asarray(j["point"], float), np.asarray(j["dir"], float)
        d = d / (np.linalg.norm(d) or 1.0)
        M = np.eye(4)
        if j.get("type") == "prismatic":
            M[:3, 3] = d * q[n]
        else:
            R = _rot(d, math.radians(q[n]))
            M[:3, :3] = R
            M[:3, 3] = p - R @ p
        T[n] = parent @ M
        return T[n]

    for j in joints:
        get(j["name"])
    return T


def part_bodies(parts: list[dict], joints: list[dict], touching: set | None = None) -> dict:
    """{part id: its body (a joint's name, "" the base)}: a joint's single parts first, then its sub-assemblies. With `touching` (the pairs
    touching as built): a small part (a screw, a pin) left on the base that touches parts of one moving body only goes with that body
    (fasteners kept in a base sub-assembly), and so does a part drawn loose at the assembly's top level (no sub-assembly), whatever
    its size: the CAD's tree does not always follow the joints."""
    body = {p["id"]: "" for p in parts}
    sub_of = {p["id"]: _sub(p.get("group", "")) for p in parts}
    for j in joints:   # sub-assemblies
        subs = set(j.get("subs") or [])
        for pid in body:
            if sub_of[pid] in subs:
                body[pid] = j["name"]
    explicit = set()
    for j in joints:   # single parts win
        for pid in j.get("parts") or []:
            if pid in body:
                body[pid] = j["name"]
                explicit.add(pid)
    if touching and joints:
        small = {p["id"] for p in parts if p.get("kind") == "small" or (p.get("vol_cm3") or 99) < 1.0}
        loose = {p["id"] for p in parts if len([x for x in p.get("group", "").split("/") if x.strip()]) <= 1}   # drawn at the top level
        nb: dict = {}
        for a, b in touching:
            nb.setdefault(a, set()).add(b); nb.setdefault(b, set()).add(a)
        for _ in range(3):   # (a loose bracket joins its link, then the screws in the bracket follow it)
            for pid in sorted(small | loose):
                if body[pid] or pid in explicit:
                    continue
                touch = nb.get(pid, set())
                big = [q for q in touch if q not in small] or list(touch)
                others = {body[q] for q in big}
                if len(others) == 1 and "" not in others:
                    body[pid] = next(iter(others))
    return body


def _sub(group: str) -> str:
    g = [x.strip() for x in group.split("/") if x.strip()]
    return g[1] if len(g) > 1 else (g[0] if g else "(top)")


# ---------------------------------------------------------------- axes: the cylinders of a part, from its mesh
def cylinder_axes(V: np.ndarray, F: np.ndarray, S: np.ndarray, min_area: float = 2.0) -> list[dict]:
    """The part's cylindrical faces (a hole, a shaft, a bearing seat) as axes: {radius, point, dir, area, arc}, mm; coaxial ones merged.
    A face is cylindrical when its triangles' normals lie in one plane (the axis is that plane's normal) and spread round it."""
    P = V[F]
    n = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])
    area = 0.5 * np.linalg.norm(n, axis=1)
    nn = n / np.maximum(2 * area[:, None], 1e-12)
    out = []
    for f in np.unique(S):
        m = S == f
        A = float(area[m].sum())
        if A < min_area or m.sum() < 6:
            continue
        N = nn[m]
        w = area[m] / A
        C = (N * w[:, None]).T @ N                       # the normals' spread
        ev, evec = np.linalg.eigh(C)                     # ascending
        if ev[0] > 0.02 or ev[1] < 0.08:                 # not in one plane (a sphere, a cone, free form) or all one way (a plane)
            continue
        d = evec[:, 0]
        pts = P[m].reshape(-1, 3)
        e1 = np.cross(d, [1, 0, 0] if abs(d[0]) < 0.9 else [0, 1, 0]); e1 /= np.linalg.norm(e1); e2 = np.cross(d, e1)
        x, y = pts @ e1, pts @ e2
        M = np.c_[x, y, np.ones_like(x)]                 # circle: x^2 + y^2 + a x + b y + c = 0
        sol, *_ = np.linalg.lstsq(M, -(x * x + y * y), rcond=None)
        cx, cy = -sol[0] / 2, -sol[1] / 2
        r = math.sqrt(max(cx * cx + cy * cy - sol[2], 0.0))
        if not 0.2 < r < 2000:
            continue
        resid = np.abs(np.hypot(x - cx, y - cy) - r).mean()
        if resid > max(0.05 * r, 0.05):
            continue
        ang = np.sort(np.arctan2(y - cy, x - cx))
        gaps = np.diff(np.r_[ang, ang[0] + 2 * math.pi])   # (the last gap wraps round)
        arc = math.degrees(2 * math.pi - gaps.max())        # how far round the face goes: 360 a full hole, less a slot or a fillet
        t = pts @ d
        centre = cx * e1 + cy * e2 + (t.min() + t.max()) / 2 * d
        out.append({"radius": round(r, 3), "point": centre.round(3).tolist(), "dir": d.round(5).tolist(), "area": round(A, 1),
                    "arc": round(arc, 1), "length": round(float(t.max() - t.min()), 2)})
    merged: list[dict] = []
    for a in sorted(out, key=lambda a: -a["area"]):   # coaxial faces (a hole split in two halves): one axis, the biggest radius's name
        da, pa = np.array(a["dir"]), np.array(a["point"])
        for b in merged:
            db, pb = np.array(b["dir"]), np.array(b["point"])
            if abs(abs(da @ db) - 1) < 1e-3 and np.linalg.norm(np.cross(pa - pb, db)) < 0.05 and abs(a["radius"] - b["radius"]) < 0.05:
                b["area"] += a["area"]; b["arc"] = max(b["arc"], a["arc"])
                break
        else:
            merged.append(dict(a))
    return sorted(merged, key=lambda a: -a["area"])[:20]


# ---------------------------------------------------------------- collisions
class CollisionModel:
    """The assembly's parts as Coal meshes (the scan's, full resolution), their boxes, and the pairs already touching as built."""

    def __init__(self, parts: list[dict], meshes: Path, log=lambda s: None):
        import coal

        t0 = time.time()
        z = np.load(meshes)
        self.parts = {p["id"]: p for p in parts}
        self.bvh, self.verts = {}, {}
        for p in parts:
            pid = p["id"]
            if f"v{pid}" not in z:
                continue
            V = z[f"v{pid}"].astype(np.float64) * 1e3
            F = z[f"f{pid}"].astype(np.int64)
            m = coal.BVHModelOBBRSS()
            m.beginModel(len(F), len(V))
            v = coal.StdVec_Vec3s()
            for x in V:
                v.append(x)
            t = coal.StdVec_Triangle()
            for a, b, c in F:
                t.append(coal.Triangle(int(a), int(b), int(c)))
            m.addSubModel(v, t)
            m.endModel()
            self.bvh[pid] = m
            self.verts[pid] = V
        self.lo = {pid: V.min(0) for pid, V in self.verts.items()}
        self.hi = {pid: V.max(0) for pid, V in self.verts.items()}
        self.touching = self._touching()
        log(f"collision model: {len(self.bvh)} parts, {len(self.touching)} pairs touching as built ({time.time() - t0:.1f} s)")

    def _touching(self) -> set:
        import coal

        ids = sorted(self.bvh)
        I = coal.Transform3s()
        out = set()
        for i, a in enumerate(ids):
            for b in ids[i + 1:]:
                if np.any(self.lo[a] > self.hi[b] + REST_TOUCH) or np.any(self.lo[b] > self.hi[a] + REST_TOUCH):
                    continue
                d = coal.distance(self.bvh[a], I, self.bvh[b], I, coal.DistanceRequest(), coal.DistanceResult())
                if d < REST_TOUCH:
                    out.add((a, b))
        return out

    def _box(self, pid, T):   # the part's box moved (its 8 corners)
        lo, hi = self.lo[pid], self.hi[pid]
        c = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
        w = c @ T[:3, :3].T + T[:3, 3]
        return w.min(0), w.max(0)

    def check(self, joints: list[dict], values: dict, clearance: float = 0.5) -> dict:
        """The pose's collisions: pairs of parts in different bodies that overlap (distance 0), and those closer than `clearance` mm."""
        import coal

        t0 = time.time()
        body = part_bodies(list(self.parts.values()), joints, self.touching)
        T = body_transforms(joints, values)
        tf = {pid: T.get(body[pid], np.eye(4)) for pid in self.bvh}
        box = {pid: self._box(pid, tf[pid]) for pid in self.bvh}
        hits, near, checked = [], [], 0
        ids = sorted(self.bvh)
        ct = {pid: coal.Transform3s(tf[pid][:3, :3].copy(), tf[pid][:3, 3].copy()) for pid in ids}
        for i, a in enumerate(ids):
            for b in ids[i + 1:]:
                if body[a] == body[b] or (a, b) in self.touching:
                    continue
                la, ha = box[a]; lb, hb = box[b]
                if np.any(la > hb + clearance) or np.any(lb > ha + clearance):
                    continue
                checked += 1
                d = coal.distance(self.bvh[a], ct[a], self.bvh[b], ct[b], coal.DistanceRequest(), coal.DistanceResult())
                if d <= 1e-6:
                    hits.append({"a": a, "b": b, "mm": 0.0})
                elif d < clearance:
                    near.append({"a": a, "b": b, "mm": round(float(d), 3)})
        name = lambda pid: self.parts[pid]["name"]  # noqa: E731
        for x in hits + near:
            x["names"] = [name(x["a"]), name(x["b"])]
        return {"hits": hits, "near": sorted(near, key=lambda x: x["mm"]), "checked": checked, "touching_as_built": len(self.touching),
                "bodies": {pid: b for pid, b in body.items() if b},
                "values": joint_values(joints, values), "seconds": round(time.time() - t0, 3)}

    def sweep(self, joints: list[dict], values: dict, joint: str, lo: float, hi: float, steps: int = 60) -> dict:
        """One joint from lo to hi (the others where they are): where it first touches something, each way from its present value."""
        start = float(joint_values(joints, values).get(joint, 0.0))
        rows = []
        for q in np.linspace(lo, hi, max(3, min(int(steps), 400))):
            r = self.check(joints, {**values, joint: float(q)}, clearance=0.0)
            rows.append({"q": round(float(q), 4), "hits": len(r["hits"]),
                         "first": r["hits"][0]["names"] if r["hits"] else None})
        up = next((x for x in rows if x["q"] >= start and x["hits"]), None)
        down = next((x for x in reversed(rows) if x["q"] <= start and x["hits"]), None)
        return {"joint": joint, "rows": rows, "stop_up": up, "stop_down": down, "from": start}


def model_for(key: str, parts: list[dict], meshes: Path, log=lambda s: None) -> CollisionModel:
    with _lock:
        m = _models.get(key)
        if m is None:
            if len(_models) > 2:
                _models.clear()
            m = _models[key] = CollisionModel(parts, meshes, log)
        return m


def find_axes(model: "CollisionModel", meshes, joints: list[dict], edit: dict, limit: int = 30, sweep_top: int = 5) -> list[dict]:
    """The axes a joint being set could turn about, best first: the full cylinders (a bearing, a motor, a shaft, a hole) of the parts
    on either side of it (its body and its parent's), each tried: the body turned +-5 and +-10 degrees (with everything on it), then the
    free ones swept for their range. A joint's true axis lets it turn (at least one way: the CAD may draw it at a stop); a wrong one
    makes interlocking parts collide at once. A slide's axis is not found here (set it along X, Y or Z, or a rail's length)."""
    J = [j for j in joints if j["name"] != edit.get("_old", edit["name"])] + [{**edit, "type": "revolute", "lo": None, "hi": None, "mimic": None}]
    parts = list(model.parts.values())
    body = part_bodies(parts, J, model.touching)
    me, parent = edit["name"], edit.get("parent") or ""
    cands = []
    for p in parts:
        pid = p["id"]
        if body.get(pid) not in (me, parent) or f"v{pid}" not in meshes:
            continue
        for a in cylinder_axes(meshes[f"v{pid}"].astype(float) * 1e3, meshes[f"f{pid}"], meshes[f"s{pid}"]):
            if a["arc"] >= 300 and a["radius"] >= 2.0:
                cands.append({**a, "part": pid, "part_name": p["name"], "side": "moving" if body[pid] == me else "parent"})
    uniq: list[dict] = []
    for c in sorted(cands, key=lambda c: -c["radius"] * c["area"]):   # coaxial ones once (the biggest names it)
        d, pt = np.array(c["dir"]), np.array(c["point"])
        same = next((u for u in uniq if abs(abs(d @ np.array(u["dir"])) - 1) < 2e-3
                     and np.linalg.norm(np.cross(pt - np.array(u["point"]), d)) < 0.5), None)
        if same:
            same["also"] = sorted(set(same.get("also", [])) | {c["part_name"]})
        else:
            uniq.append(dict(c))
    uniq = uniq[:limit]
    for c in uniq:
        Jc = [j for j in J if j["name"] != me] + [{**J[-1], "point": c["point"], "dir": c["dir"]}]
        c["free"] = {q: not model.check(Jc, {me: q}, clearance=0)["hits"] for q in (-10, -5, 5, 10)}
        c["turns"] = (c["free"][5] and c["free"][10]) or (c["free"][-5] and c["free"][-10])
    ranked = sorted(uniq, key=lambda c: (-int(c["turns"]), -sum(c["free"].values()), -c["radius"]))
    for c in ranked[:sweep_top]:
        if not c["turns"]:
            continue
        Jc = [j for j in J if j["name"] != me] + [{**J[-1], "point": c["point"], "dir": c["dir"]}]
        s = model.sweep(Jc, {}, me, -180, 180, 37)
        c["range"] = [s["stop_down"]["q"] if s["stop_down"] else None, s["stop_up"]["q"] if s["stop_up"] else None]
        c["stops"] = [s["stop_down"] and s["stop_down"]["first"], s["stop_up"] and s["stop_up"]["first"]]
    for c in ranked:
        c["free"] = {str(k): v for k, v in c["free"].items()}
    return ranked
