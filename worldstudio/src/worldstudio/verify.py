"""Verify a runner's robot and world before anything runs: the model as the simulators will build it, on Pinocchio
and Coal (robotnode.model's RobotModel; no simulator needed).

  files        the URDF parses; its meshes are found
  mass         the compiled model's total mass (every link; printed always), against the URDF's <mass> values
  inertia      each link's mass and inertia physical (positive, the triangle inequality)
  joints       the config's joints are the URDF's moving joints; the tip frame exists
  limits       a range, effort and velocity on each joint (ranges of a full turn or more listed: real on some
               arms, the UR's +-2 pi, a placeholder on others)
  initial      the initial pose within the limits
  actuator     the runner's actuator config reads (robotnode.actuator's ActuatorSpec), gains positive, an effort limit
  gravity      the torque to hold the initial pose against the effort limit, and how far it sags on the
               actuator's kp alone (before the first command, the runner holds with those gains)
  self         the robot's own shapes at the initial pose (Coal on the URDF's meshes)
  world        the robot's shapes against the world's objects and the ground at the initial pose (the links fixed
               to the base are not checked against the ground they stand on)
  plan         the controller's plan (reach: inverse kinematics to every point, the moves), sampled: the points
               reached, the robot's own shapes and the world's objects along the way

A finding: (level ok | warn | error, check, message).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from robotnode.config import Config
from robotnode.mechanism import read


@dataclass
class Finding:
    level: str
    check: str
    message: str


@dataclass
class Report:
    findings: list[Finding] = field(default_factory=list)
    mass: float | None = None
    model: object = None  # robotnode.model.RobotModel

    def add(self, level: str, check: str, message: str) -> None:
        self.findings.append(Finding(level, check, message))

    @property
    def errors(self) -> int:
        return sum(f.level == "error" for f in self.findings)

    @property
    def warnings(self) -> int:
        return sum(f.level == "warn" for f in self.findings)

    def text(self) -> str:
        mark = {"ok": "ok   ", "warn": "WARN ", "error": "ERROR"}
        lines = [f"{mark[f.level]} {f.check:9s} {f.message}" for f in self.findings]
        lines.append(f"{self.errors} errors, {self.warnings} warnings")
        return "\n".join(lines)

    def markdown(self) -> str:
        icon = {"ok": "✅", "warn": "⚠️", "error": "❌"}
        rows = [f"{icon[f.level]} **{f.check}**: {f.message}" for f in self.findings]
        return "  \n".join(rows + [f"**{self.errors} errors, {self.warnings} warnings**"])


FULL_TURN = 6.2  # rad: a range of 2 x this or more is a full turn each way


def verify(cfg: Config, margin: float | None = None, plan_dt: float = 0.02) -> Report:
    """margin: how close shapes may come (default: the runner's collision margin)."""
    rep = Report()
    margin = cfg.runner.collision.margin if margin is None else margin
    try:
        from robotnode.model import RobotModel

        model = RobotModel.load(cfg.robot.urdf, "all")
    except Exception as e:
        rep.add("error", "files", f"{Path(cfg.robot.urdf).name} does not load: {e}")
        return rep
    rep.model = model
    missing = [w for w in model.warnings if w.startswith("missing file") or "no collision shapes" in w]
    rep.add("error" if missing else "ok", "files",
            "; ".join(missing) if missing else f"{Path(cfg.robot.urdf).name}: {len(model.joints)} moving joints, "
            f"{len(model.geom.geometryObjects) if model.geom is not None else 0} collision shapes")
    _mass(rep, cfg, model)
    if not _joints(rep, cfg, model):
        return rep
    for note in read(cfg.robot.urdf).notes():
        rep.add("ok", "mechanism", note)
    act = _actuator(rep, cfg)
    _gravity(rep, cfg, model, act)
    _self(rep, cfg, model, margin)
    _world(rep, cfg, model, margin)
    _plan(rep, cfg, model, margin, plan_dt)
    return rep


# ---- the model ------------------------------------------------------------------------------------------------------
def _mass(rep: Report, cfg: Config, model) -> None:
    import xml.etree.ElementTree as ET

    m = model.mass()
    rep.mass = m
    urdf = sum(float(e.get("value", 0)) for e in ET.parse(model.urdf).getroot().iterfind("./link/inertial/mass"))
    off = abs(m - urdf) > 1e-6 * max(1.0, urdf)
    rep.add("warn" if off else "ok", "mass", f"compiled model {m:.3f} kg" + (f", the URDF's <mass> values {urdf:.3f} kg"
                                                                                if off else " (the URDF's <mass> values)"))
    bad = []
    pin_model = model.kin.model
    for i in range(1, pin_model.njoints):
        I = pin_model.inertias[i]
        if I.mass <= 0:
            continue
        ev = np.linalg.eigvalsh(np.asarray(I.inertia))
        if ev.min() <= 0 or 2 * ev.max() > ev.sum() + 1e-9:
            bad.append(f"{pin_model.names[i]} (principal {', '.join(f'{v:.3g}' for v in ev)} kg m^2)")
    rep.add("warn" if bad else "ok", "inertia", ("not physical: " + "; ".join(bad)) if bad
            else "every body's inertia positive, the triangle inequality holds")


def _joints(rep: Report, cfg: Config, model) -> bool:
    names = {j.name: j for j in model.joints}
    missing = [j for j in cfg.robot.joints if j not in names]
    if missing:
        rep.add("error", "joints", f"not moving joints of the URDF: {', '.join(missing)} (it has {', '.join(names)})")
        return False
    left = [j for j in names if j not in cfg.robot.joints]
    rep.add("ok", "joints", f"{len(cfg.robot.joints)} joints" + (f"; not driven (held at 0): {', '.join(left)}" if left else ""))
    if cfg.robot.tip:
        ok = model.kin.model.existFrame(cfg.robot.tip)
        rep.add("ok" if ok else "error", "tip", f"frame {cfg.robot.tip}" + ("" if ok else " is not in the URDF"))
    J = [names[j] for j in cfg.robot.joints]
    notes = []
    for j in J:
        if j.upper - j.lower <= 0:
            notes.append(("error", f"{j.name}: range {j.lower:g} to {j.upper:g}"))
        if j.effort <= 0:
            notes.append(("warn", f"{j.name}: no effort limit"))
        if j.velocity <= 0:
            notes.append(("warn", f"{j.name}: no velocity limit"))
    wide = [j.name for j in J if not np.isfinite(j.upper - j.lower) or j.upper - j.lower >= 2 * FULL_TURN]
    for lvl, msg in notes:
        rep.add(lvl, "limits", msg)
    if not notes:
        rep.add("ok", "limits", "ranges, efforts and velocities on every joint"
                + (f"; a full turn or more each way (real stops, or placeholders?): {', '.join(wide)}" if wide else ""))
    q0 = np.asarray(cfg.robot.initial, float)
    out = [f"{j.name} {v:+.3f} ({j.lower:+.3f} to {j.upper:+.3f})" for j, v in zip(J, q0) if not j.lower <= v <= j.upper]
    rep.add("error" if out else "ok", "initial", ("beyond the limits: " + "; ".join(out)) if out else "within the limits")
    return True


def _actuator(rep: Report, cfg: Config):
    try:
        from robotnode.runner.mujoco import actuator

        a = actuator(cfg)
    except Exception as e:
        rep.add("error", "actuator", f"runner.actuator does not read: {e}")
        return None
    bad = [j for j, kp in zip(cfg.robot.joints, a["kp"]) if not kp > 0]
    rep.add("warn" if bad else "ok", "actuator",
            f"{a['name']} ({a['kind']})" + (f"; kp 0 on {', '.join(bad)}: those joints are not held" if bad else ""))
    return a


def _gravity(rep: Report, cfg: Config, model, act) -> None:
    q0 = np.asarray(cfg.robot.initial, float)
    sub = _sub(model, cfg)
    g = np.asarray(model.gravity(model_q(model, cfg, q0)))[sub]
    G = read(cfg.robot.urdf).motor_matrix(cfg.robot.joints)
    if G is not None:   # a linkage or belt: the actuator's limits and gains are the motors', so are these torques
        g = np.linalg.solve(G.T, g)
    names = [f"the motor of {j}" if G is not None else j for j in cfg.robot.joints]
    effort = act["effort_limit"] if act is not None else np.array([model.joints[i].effort for i in sub])
    ratio = np.abs(g) / np.where(effort > 0, effort, np.inf)
    worst = int(np.argmax(ratio))
    lvl = "error" if ratio[worst] > 1 else "warn" if ratio[worst] > 0.8 else "ok"
    rep.add(lvl, "gravity", f"holding the initial pose takes up to {ratio[worst] * 100:.0f}% of the effort limit "
            f"({names[worst]}: {abs(g[worst]):.1f} of {effort[worst]:.0f} N m)")
    if act is not None:
        sag = np.abs(g) / np.where(act["kp"] > 0, act["kp"], np.inf)
        k = int(np.argmax(sag))
        rep.add("warn" if sag[k] > 0.05 else "ok", "gravity",
                f"held on the actuator's kp alone (before the first command), it sags up to {sag[k] * 1e3:.1f} mrad "
                f"({names[k]})")


# ---- shapes ---------------------------------------------------------------------------------------------------------
def _sub(model, cfg: Config) -> np.ndarray:
    names = model.names
    return np.array([names.index(j) for j in cfg.robot.joints])


def model_q(model, cfg: Config, q) -> np.ndarray:
    """The config's joint values as the model's joint array (joints not driven at 0)."""
    out = np.zeros(len(model.joints))
    out[_sub(model, cfg)] = q
    return out


def _self(rep: Report, cfg: Config, model, margin: float) -> None:
    if model.geom is None:
        rep.add("warn", "self", "no collision shapes")
        return
    close = self_pairs(model, cfg, np.asarray(cfg.robot.initial, float), margin)
    rep.add("error" if any(d <= 0 for *_, d in close) else "warn" if close else "ok", "self",
            ("at the initial pose: " + "; ".join(f"{a} - {b} {d * 1e3:.1f} mm" for a, b, d in close)) if close
            else f"no two of the robot's shapes within {margin * 1e3:g} mm at the initial pose")


def self_pairs(model, cfg: Config, q, margin: float) -> list[tuple[str, str, float]]:
    """The robot's own link pairs closer than margin at q, closest first."""
    return [x for x in self_distances(model, cfg, q) if x[2] < margin]


_SKIP: dict[str, set] = {}


def self_distances(model, cfg: Config, q) -> list[tuple[str, str, float]]:
    """Every pair of the robot's own links that can touch, (link, link, distance m) at q, closest first (not those
    that may touch: on one rigid body or joined by a joint, dryrun's rule)."""
    from robotnode.model import link_filter_pairs

    pin = model.kin.pin
    key = str(model.urdf)
    if key not in _SKIP:
        _SKIP[key] = {tuple(sorted(p)) for p in link_filter_pairs(model.urdf)}
    skip = _SKIP[key]
    link = _geom_links(model)
    pin.computeDistances(model.kin.model, model.kin.data, model.geom, model.gdata, model.full_q(model_q(model, cfg, q)))
    best: dict[tuple[str, str], float] = {}
    for k, cp in enumerate(model.geom.collisionPairs):
        key = tuple(sorted((link[cp.first], link[cp.second])))
        if key[0] == key[1] or key in skip:
            continue
        d = model.gdata.distanceResults[k].min_distance
        best[key] = min(best.get(key, np.inf), d)
    return sorted(((a, b, d) for (a, b), d in best.items()), key=lambda x: x[2])


def _geom_links(model) -> list[str]:
    m = model.kin.model
    return [m.frames[g.parentFrame].name for g in model.geom.geometryObjects]


class WorldShapes:
    """The world's objects (and the ground) as Coal shapes, and the robot's distance to each at a pose."""

    def __init__(self, cfg: Config, model):
        import coal

        from robotnode.world import rpy_matrix

        self.coal, self.model, self.cfg = coal, model, cfg
        self.items = []  # (name, shape, transform)
        base = np.asarray(cfg.robot.base_pos, float)
        for o in cfg.world.objects:
            if not o.collision:
                continue
            shape = {"box": lambda s: coal.Box(*s), "cylinder": lambda s: coal.Cylinder(s[0], s[1]),
                     "sphere": lambda s: coal.Sphere(s[0])}[o.shape](o.size)
            # the robot's model is at its base: the world in the base's frame
            self.items.append((o.name, shape, coal.Transform3s(rpy_matrix(o.rpy), np.asarray(o.pos, float) - base)))
        from robotnode.assets import placed

        for a in placed(cfg.world):  # the asset library's equipment: its colliding parts
            for p in a["parts"]:
                if not p["collide"]:
                    continue
                sz = p["size"]
                if p["type"] == "prism":  # a polygon slab (a polygon belt): its convex hull (the pieces are convex)
                    from robotnode.assets.shapes import prism_mesh

                    pts = coal.StdVec_Vec3s()
                    for v in prism_mesh(p["verts"], sz[0])[0]:
                        pts.append(np.asarray(v, float))
                    shape = coal.Convex.convexHull(pts, False, "")
                else:
                    shape = {"box": lambda: coal.Box(*sz[:3]), "cylinder": lambda: coal.Cylinder(sz[0], sz[1]),
                             "sphere": lambda: coal.Sphere(sz[0])}[p["type"]]()
                w, x, y, z = p["quat"]
                R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                              [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                              [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
                self.items.append((a["name"], shape, coal.Transform3s(R, np.asarray(p["pos"], float) - base)))
        if cfg.world.ground:
            self.items.append(("ground", coal.Box(20.0, 20.0, 0.2), coal.Transform3s(np.eye(3), np.array([0.0, 0.0, -0.1 - base[2]]))))
        m = model.kin.model
        self.links = _geom_links(model)
        # the links fixed to the base (on the universe joint) stand on the ground: not checked against it
        self.fixed = {k for k, g in enumerate(model.geom.geometryObjects) if g.parentJoint == 0} if m.njoints else set()

    def _spheres(self):
        """Bounding spheres: the world's items' (centre, radius), once; the robot's geometries' local ones."""
        if getattr(self, "_wc", None) is None:
            wc, wr = [], []
            for _name, shape, Tw in self.items:
                shape.computeLocalAABB()
                wc.append(Tw.transform(np.asarray(shape.aabb_center, float)))
                wr.append(float(shape.aabb_radius))
            self._wc, self._wr = np.array(wc, float).reshape(-1, 3), np.array(wr, float)
            gc, gr = [], []
            for g in self.model.geom.geometryObjects:
                g.geometry.computeLocalAABB()
                gc.append(np.asarray(g.geometry.aabb_center, float))
                gr.append(float(g.geometry.aabb_radius))
            self._gc, self._gr = np.array(gc, float).reshape(-1, 3), np.array(gr, float)
        return self._wc, self._wr, self._gc, self._gr

    def _pairs(self, q):
        """The robot placed at q: [(lower bound on the distance, geometry k, its transform, item j)], nearest first.
        The bound: the bounding spheres' gap (a pair's distance is never under it)."""
        coal, model = self.coal, self.model
        model.kin.pin.updateGeometryPlacements(model.kin.model, model.kin.data, model.geom, model.gdata,
                                               model.full_q(model_q(model, self.cfg, q)))
        wc, wr, gc, gr = self._spheres()
        out = []
        for k in range(len(model.geom.geometryObjects)):
            M = model.gdata.oMg[k]
            c = M.rotation @ gc[k] + M.translation
            lb = np.linalg.norm(wc - c, axis=1) - wr - gr[k]
            T = coal.Transform3s(M.rotation, M.translation)
            out += [(float(lb[j]), k, T, j) for j in range(len(self.items))
                    if not (self.items[j][0] == "ground" and k in self.fixed)]
        out.sort(key=lambda x: x[0])
        return out

    def _distance(self, k: int, T, j: int) -> float:
        name, shape, Tw = self.items[j]
        return float(self.coal.distance(self.model.geom.geometryObjects[k].geometry, T, shape, Tw,
                                        self.coal.DistanceRequest(), self.coal.DistanceResult()))

    def distances(self, q, within: float | None = None) -> list[tuple[str, str, float]]:
        """(link, object, distance m) for every pair, at the config's joint values q; within: only the pairs that may
        be closer than that (the others' bounding spheres are farther apart: not computed)."""
        best: dict[tuple[str, str], float] = {}
        for lb, k, T, j in self._pairs(q):
            if within is not None and lb > within:
                break
            key = (self.links[k], self.items[j][0])
            best[key] = min(best.get(key, np.inf), self._distance(k, T, j))
        return [(a, b, d) for (a, b), d in best.items()]

    def closest(self, q) -> tuple[str, str, float] | None:
        """The closest (link, object, distance m) at q: exact, computed nearest bound first, stopping where the bound
        passes the closest found (a long line's hundreds of parts: a few computed, not all)."""
        best = None
        for lb, k, T, j in self._pairs(q):
            if best is not None and lb >= best[2]:
                break
            d = self._distance(k, T, j)
            if best is None or d < best[2]:
                best = (self.links[k], self.items[j][0], d)
        return best


def _world(rep: Report, cfg: Config, model, margin: float) -> None:
    if not cfg.world.objects and not cfg.world.ground and not cfg.world.assets:
        rep.add("ok", "world", "no world (world: in the config)")
        return
    if model.geom is None:
        return
    shapes = WorldShapes(cfg, model)
    close = sorted((x for x in shapes.distances(np.asarray(cfg.robot.initial, float), within=margin) if x[2] < margin),
                   key=lambda x: x[2])
    what = f"{len(cfg.world.objects)} objects" + (f", {len(cfg.world.assets)} assets" if cfg.world.assets else "") + (" and the ground" if cfg.world.ground else "")
    rep.add("error" if any(d <= 0 for *_, d in close) else "warn" if close else "ok", "world",
            ("at the initial pose: " + "; ".join(f"{a} - {b} {d * 1e3:.1f} mm" for a, b, d in close)) if close
            else f"{what}: nothing within {margin * 1e3:g} mm of the robot at the initial pose")


# ---- the controller's plan -------------------------------------------------------------------------------------------
def plan_poses(cfg: Config, dt: float = 0.02):
    """The controller's plan sampled every dt s: (t, q) arrays, and the Reach controller (its plan). Reach only."""
    from robotnode.control.reach import Reach

    r = Reach(cfg, log=lambda *a: None)
    r.start(0.0, np.asarray(cfg.robot.initial, float))
    t = np.arange(0.0, r.total + dt / 2, dt)
    Q = []
    for tk in t:
        seg = next((s for s in r.plan if tk < s["t0"] + s["T"]), r.plan[-1])
        Q.append(seg["move"].sample(tk - seg["t0"])[0] if seg["phase"] == "move" else seg["q"])
    return t, np.array(Q), r


def _plan(rep: Report, cfg: Config, model, margin: float, dt: float) -> None:
    if cfg.controller.kind != "reach" or not cfg.controller.points:
        return
    try:
        t, Q, r = plan_poses(cfg, dt)
    except Exception as e:  # a point out of reach: the IK raises
        rep.add("error", "plan", f"no plan: {e}")
        return
    worst = 0.0
    for s in r.plan:
        if s["phase"] == "hold":
            p, R = r.kin.tip_pose(s["q"])
            worst = max(worst, float(np.linalg.norm(p - s["pos"])))
    lo, hi = r.kin.lower, r.kin.upper
    beyond = np.any((Q < lo - 1e-9) | (Q > hi + 1e-9), axis=0)
    rep.add("error" if worst > 1e-3 or beyond.any() else "ok", "plan",
            f"{len(cfg.controller.points)} points x {cfg.controller.cycles}, {cfg.controller.path} path, "
            f"{r.total:.2f} s: every point within {worst * 1e3:.3f} mm by IK"
            + (f"; beyond the limits on {', '.join(np.array(cfg.robot.joints)[beyond])}" if beyond.any() else ""))
    if model.geom is None:
        return
    self_hits, world_close = {}, {}
    shapes = WorldShapes(cfg, model) if (cfg.world.objects or cfg.world.ground) else None
    for tk, q in zip(t, Q):
        for a, b, d in self_pairs(model, cfg, q, margin):
            if (a, b) not in self_hits or d < self_hits[(a, b)][1]:
                self_hits[(a, b)] = (tk, d)
        if shapes is not None:
            for a, b, d in shapes.distances(q):
                if (a, b) not in world_close or d < world_close[(a, b)][1]:
                    world_close[(a, b)] = (tk, d)
    if self_hits:
        rep.add("error" if any(d <= 0 for _, d in self_hits.values()) else "warn", "plan",
                "the robot's own shapes along the plan: " + "; ".join(
                    f"{a} - {b} {d * 1e3:.1f} mm at {tk:.2f} s" for (a, b), (tk, d) in sorted(self_hits.items(), key=lambda x: x[1][1])))
    else:
        rep.add("ok", "plan", f"no two of the robot's shapes within {margin * 1e3:g} mm along the plan")
    if shapes is not None:
        near = sorted(world_close.items(), key=lambda x: x[1][1])
        hits = [(k, v) for k, v in near if v[1] < margin]
        if hits:
            rep.add("error" if any(v[1] <= 0 for _, v in hits) else "warn", "plan", "the world along the plan: " + "; ".join(
                f"{a} - {b} {d * 1e3:.1f} mm at {tk:.2f} s" for (a, b), (tk, d) in hits))
        else:
            (a, b), (tk, d) = near[0]
            rep.add("ok", "plan", f"the world along the plan: closest {a} - {b}, {d * 1e3:.1f} mm at {tk:.2f} s")
