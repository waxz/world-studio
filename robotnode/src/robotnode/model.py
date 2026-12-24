"""The robot's model on Pinocchio and Coal, copied from dryrun (analysis/model.py and robot.py's link_filter_pairs,
2026-12-08; what robotnode and worldstudio use) so robotnode does not need dryrun.

    model = RobotModel.load(urdf, joints)   # the URDF prepared (xacro, package://), Pinocchio + Coal
    model.mass()                            # every link's mass (the compiled model's)
    model.gravity(q)                        # torques that hold a pose (base fixed)
    model.near_pairs(margin)                # the collision pairs that can come within margin in the joints' ranges
    Guard(model, pairs, margin).check(q)    # two of the robot's own shapes closer than the margin?

The base is fixed: Pinocchio's universe is the URDF's root link, gravity along its -z. Joint values are arrays in the
given joint order. Collision pairs: every pair of the robot's shapes except shapes on the same rigid body or on bodies
joined by one joint (their housings touch by design).
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from robotnode.mechanism import balancer_state, read


class PinURDF:
    """A URDF in Pinocchio (mimic joints as mimic): its joints with one speed, in Pinocchio's order."""

    def __init__(self, model, path: Path):
        import pinocchio as pin

        self.pin, self.model, self.path = pin, model, Path(path)
        self.data = model.createData()
        self.joints = []
        for i in range(1, model.njoints):
            jm = model.joints[i]
            short = jm.shortname()
            if jm.nv == 0 or "Mimic" in short:
                continue
            kind = "continuous" if jm.nq == 2 and jm.nv == 1 else "slide" if "Prismatic" in short or \
                short.startswith("JointModelP") else "hinge" if jm.nv == 1 else short
            self.joints.append({"name": model.names[i], "id": i, "idx_q": jm.idx_q, "idx_v": jm.idx_v, "nq": jm.nq,
                                "nv": jm.nv, "kind": kind, "lower": float(model.lowerPositionLimit[jm.idx_q]),
                                "upper": float(model.upperPositionLimit[jm.idx_q])})
        self.by_name = {j["name"]: j for j in self.joints}
        self.mimic = [model.names[i] for i in range(1, model.njoints) if "Mimic" in model.joints[i].shortname()]
        self.links = [f.name for f in model.frames if f.type == pin.FrameType.BODY]

    @classmethod
    def load(cls, path: Path | str) -> "PinURDF":
        try:
            import pinocchio as pin
        except ImportError:
            raise RuntimeError("the model needs Pinocchio: pip install pin") from None
        return cls(pin.buildModelFromUrdf(str(path), True), path)

    def q_of(self, values: dict[str, float]) -> np.ndarray:
        q = self.pin.neutral(self.model)
        for j in self.joints:
            v = float(values.get(j["name"], 0.0))
            if j["nq"] == 2:  # continuous: cos, sin
                q[j["idx_q"]:j["idx_q"] + 2] = [np.cos(v), np.sin(v)]
            elif j["nq"] == 1:
                q[j["idx_q"]] = v
        return q

    def dof(self) -> dict:
        kinds: dict[str, int] = {}
        for j in self.joints:
            kinds[j["kind"]] = kinds.get(j["kind"], 0) + 1
        return {"nq": int(self.model.nq), "nv": int(self.model.nv), "joints": len(self.joints), "kinds": kinds,
                "mimic": self.mimic, "links": len(self.links)}


@dataclass
class Joint:
    name: str
    kind: str
    lower: float
    upper: float
    effort: float
    velocity: float
    placeholder: bool  # a limit this wide is not a mechanical stop (ANYmal's HFE/KFE: +-3 pi)


@dataclass
class RobotModel:
    kin: PinURDF
    urdf: Path
    source: Path
    joints: list[Joint]
    geom: object = None  # pinocchio.GeometryModel (collision)
    pairs_skipped: list[tuple[str, str, str]] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)
    packages: dict = field(default_factory=dict)

    # ---- loading ---------------------------------------------------------------------------------------------------
    @classmethod
    def load(cls, urdf: str | Path, names: list[str] | str = "all", packages: list | None = None,
             placeholder: float = 6.2, shapes: str = "collision") -> "RobotModel":
        from robotnode.urdf.prepare import prepare

        prep = prepare(Path(urdf), packages=packages)
        warnings = list(prep.warnings) + [f"missing file {u}: {why}" for u, why in prep.missing]
        kin = PinURDF.load(prep.urdf)
        if kin.mimic:
            warnings.append(f"mimic joints ({', '.join(kin.mimic)}) follow their leaders; they are not commanded")
        warnings += read(prep.urdf).notes()
        model = kin.model
        chosen = [j["name"] for j in kin.joints if j["nv"] == 1] if names == "all" else list(names)
        joints = []
        for n in chosen:
            if n not in kin.by_name:
                raise KeyError(f"{Path(urdf).name} has no joint '{n}' (joints: {', '.join(j['name'] for j in kin.joints)})")
            j = kin.by_name[n]
            lo, hi = (j["lower"], j["upper"]) if j["nq"] == 1 else (-np.inf, np.inf)
            joints.append(Joint(n, j["kind"], lo, hi, float(model.effortLimit[j["idx_v"]]),
                                float(model.velocityLimit[j["idx_v"]]),
                                bool(not np.isfinite(hi - lo) or hi - lo >= 2 * placeholder)))
        out = cls(kin, prep.urdf, Path(urdf), joints, warnings=warnings, packages=dict(prep.packages))
        out._idx_q = np.array([kin.by_name[j.name]["idx_q"] for j in joints])
        out._idx_v = np.array([kin.by_name[j.name]["idx_v"] for j in joints])
        out._load_geometry(shapes)
        return out

    def _load_geometry(self, shapes: str) -> None:
        pin = self.kin.pin
        kind = pin.GeometryType.COLLISION if shapes == "collision" else pin.GeometryType.VISUAL
        try:
            self.geom = pin.buildGeomFromUrdf(self.kin.model, str(self.urdf), kind)
        except Exception as e:  # a mesh Coal cannot read: the clearance checks are skipped, not the dry-run
            self.warnings.append(f"no {shapes} shapes for Pinocchio/Coal: {e}")
            self.geom = None
            return
        self.geom.addAllCollisionPairs()
        model = self.kin.model
        drop, self.pairs_skipped = [], []
        for k, cp in enumerate(self.geom.collisionPairs):
            a, b = self.geom.geometryObjects[cp.first], self.geom.geometryObjects[cp.second]
            ja, jb = a.parentJoint, b.parentJoint
            if ja == jb:
                why = "same body"
            elif model.parents[ja] == jb or model.parents[jb] == ja:
                why = "joined by a joint"
            elif model.parents[ja] == model.parents[jb] and not ({model.names[ja], model.names[jb]} & set(self.names)):
                why = "fingers of one gripper"   # two uncommanded joints on one body (a gripper's fingers) touch when it is closed
            else:
                continue
            drop.append(k)
            self.pairs_skipped.append((a.name, b.name, why))
        for k in reversed(drop):
            self.geom.removeCollisionPair(self.geom.collisionPairs[k])
        self.gdata = pin.GeometryData(self.geom)

    # ---- joint arrays ----------------------------------------------------------------------------------------------
    @property
    def names(self) -> list[str]:
        return [j.name for j in self.joints]

    @property
    def lower(self) -> np.ndarray:
        return np.array([j.lower for j in self.joints])

    @property
    def upper(self) -> np.ndarray:
        return np.array([j.upper for j in self.joints])

    @property
    def effort(self) -> np.ndarray:
        return np.array([j.effort for j in self.joints])

    @property
    def velocity(self) -> np.ndarray:
        return np.array([j.velocity for j in self.joints])

    def full_q(self, q: np.ndarray) -> np.ndarray:
        """Pinocchio's configuration with these joints set (the others at 0; continuous joints as cos, sin)."""
        return self.kin.q_of(dict(zip(self.names, np.asarray(q, float))))

    # ---- dynamics --------------------------------------------------------------------------------------------------
    def mass(self) -> float:
        """Every link's mass. Not pinocchio.computeTotalMass: with a fixed base the root link (and what is fixed to
        it) sits on the universe joint, which it leaves out (ANYmal D: 25.2 of 50.4 kg)."""
        return float(sum(I.mass for I in self.kin.model.inertias))

    def gravity(self, q: np.ndarray, g=(0.0, 0.0, -9.81)) -> np.ndarray:
        pin, model, data = self.kin.pin, self.kin.model, self.kin.data
        model.gravity.linear = np.asarray(g, float)
        tau = pin.computeGeneralizedGravity(model, data, self.full_q(q))
        mech = read(self.urdf)
        k, q0 = mech.spring_arrays(self.names)
        out = np.asarray(tau)[self._idx_v] + k * (np.asarray(q, float) - q0)   # less what the springs give
        for *_, pull, ds in balancer_state(pin, model, model.createData(), mech.balancers, self.full_q(q)) if mech.balancers else []:
            out = out + pull * ds[self._idx_v]
        return out

    def inertia_diag(self, q: np.ndarray) -> np.ndarray:
        """The joint-space mass matrix's diagonal at a pose (kg m^2): how much each joint moves."""
        pin, model, data = self.kin.pin, self.kin.model, self.kin.data
        M = pin.crba(model, data, self.full_q(q))
        return np.diag(np.asarray(M))[self._idx_v]

    # ---- collisions ------------------------------------------------------------------------------------------------
    def _distances(self, q: np.ndarray) -> np.ndarray:
        pin = self.kin.pin
        pin.computeDistances(self.kin.model, self.kin.data, self.geom, self.gdata, self.full_q(q))
        return np.array([r.min_distance for r in self.gdata.distanceResults])

    def pair_names(self) -> list[tuple[str, str]]:
        if self.geom is None:
            return []
        go = self.geom.geometryObjects
        return [(go[cp.first].name, go[cp.second].name) for cp in self.geom.collisionPairs]

    def near_pairs(self, margin: float = 0.05, samples: int = 4000, seed: int = 0, cache: bool = True, log=None) -> list:
        """The collision pairs that come within `margin` of each other somewhere in the joints' ranges (a random
        sweep, continuous joints over +-pi), as (shape, shape) names: the only pairs a guard has to watch. Cached
        in ~/.cache/robotnode/guard by the URDF, the joints, their ranges and the pairs checked. The first sweep of a model takes minutes
        on a mesh-heavy arm (the runner publishes nothing until it is done); `log` says so and how far it is."""
        if self.geom is None or not len(self.geom.collisionPairs):
            return []
        import hashlib
        import json
        import os
        import re

        names = self.pair_names()   # (a balancer spring has no shape: changing it needs no new scan)
        lo, hi = np.maximum(self.lower, -np.pi), np.minimum(self.upper, np.pi)
        key = hashlib.sha256(json.dumps([re.sub(r"<spring_link\b.*?</spring_link>\s*", "", Path(self.urdf).read_text(), flags=re.S), self.names, lo.round(9).tolist(),
                                         hi.round(9).tolist(), names, margin, samples, seed]).encode()).hexdigest()[:20]
        path = Path(os.environ.get("XDG_CACHE_HOME", "~/.cache")).expanduser() / "robotnode" / "guard" / f"{key}.json"
        if cache and path.exists():
            return [tuple(p) for p in json.loads(path.read_text())]
        # a yes/no query with the margin as Coal's security margin: far cheaper than distances on meshes (UR5e:
        # 0.05 against 5.3 ms a pose), the same answer to "within margin?"
        pin = self.kin.pin
        data, gdata = self.kin.model.createData(), pin.GeometryData(self.geom)
        for r in gdata.collisionRequests:
            r.security_margin = float(margin)
        near = np.zeros(len(names), bool)
        import time

        t0, step = time.monotonic(), max(1, samples // 10)
        if log:
            log(f"[collision] first start of this model: scanning {samples} poses for the pairs that can come close (kept in {path}; "
                f"the runner sends nothing until it is done, minutes on a mesh-heavy arm)")
        for i, q in enumerate(np.random.default_rng(seed).uniform(lo, hi, (samples, len(lo)))):
            if log and i and i % step == 0:
                el = time.monotonic() - t0
                log(f"[collision] scan {i * 100 // samples} %: {el:.0f} s, about {el / i * (samples - i):.0f} s to go")
            pin.computeCollisions(self.kin.model, data, self.geom, gdata, self.full_q(q), False)
            near |= np.array([r.isCollision() for r in gdata.collisionResults])
        out = [names[k] for k in np.where(near)[0]]
        if cache:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(json.dumps(out))
        return out


class Guard:
    """The collision guard of a run (the runner's, every published state): are two of the robot's own shapes closer than `margin` at these angles? Pinocchio + Coal on the URDF's own
    shapes (meshes as BVHs, not a simulator's hulls), only on the pairs that can come close (RobotModel.near_pairs):
    about 43 us a pose for ANYmal's 192 pairs.

        guard = Guard(model, model.near_pairs(), margin=0.01)
        guard.check(q)  -> None, or (shape a, shape b, distance m, the pair's margin m)"""

    def __init__(self, model: RobotModel, pairs: list, margin: float = 0.01, start: np.ndarray | None = None):
        """start: the run's start pose. A pair already closer than 2 margin there (shapes built close, as ANYmal's
        base and its HFE drives, 8 mm) gets half its start distance as its margin, so the start does not trip it."""
        pin = model.kin.pin
        self.model, self.margin = model, float(margin)
        self.data = model.kin.model.createData()
        self.gdata = pin.GeometryData(model.geom)
        index = {tuple(p): k for k, p in enumerate(model.pair_names())}
        self.active = sorted({index[tuple(p)] for p in pairs if tuple(p) in index})
        keep = set(self.active)
        for k in range(len(model.geom.collisionPairs)):
            if k in keep:
                self.gdata.activateCollisionPair(k)
            else:
                self.gdata.deactivateCollisionPair(k)
        self.margins = np.full(len(model.geom.collisionPairs), self.margin)
        if start is not None and self.active:
            pin.computeDistances(model.kin.model, self.data, model.geom, self.gdata, model.full_q(start))
            for k in self.active:
                d0 = self.gdata.distanceResults[k].min_distance
                self.margins[k] = min(self.margin, max(d0, 0.0) / 2)
        for k, r in enumerate(self.gdata.collisionRequests):
            r.security_margin = float(self.margins[k])
        self.names = model.pair_names()

    def check(self, q: np.ndarray):
        if not self.active:
            return None
        pin = self.model.kin.pin
        x = self.model.full_q(q)
        if not pin.computeCollisions(self.model.kin.model, self.data, self.model.geom, self.gdata, x, True):
            return None
        for k in self.active:
            if self.gdata.collisionResults[k].isCollision():
                d = pin.computeDistance(self.model.geom, self.gdata, k).min_distance
                return (*self.names[k], float(d), float(self.margins[k]))
        return None


def link_filter_pairs(path: Path) -> list[list[str]]:
    """The link pairs a simulator should not collide: links on one rigid body (fixed joints) or on bodies joined by
    one moving joint (their housings touch by design)."""
    root = ET.parse(path).getroot()
    parent_of, fixed = {}, {}
    for j in root.findall("joint"):
        c = j.find("child").get("link")
        parent_of[c] = j.find("parent").get("link")
        fixed[c] = j.get("type") == "fixed"

    def body(link):  # the top link of its rigid body
        while link in parent_of and fixed[link]:
            link = parent_of[link]
        return link

    shaped = [ln.get("name") for ln in root.findall("link") if ln.find("collision") is not None]
    bodies = {ln: body(ln) for ln in shaped}
    up = {b: body(parent_of[b]) for b in set(bodies.values()) if b in parent_of}  # the body across one moving joint
    out = set()
    for i, a in enumerate(shaped):
        for b in shaped[i + 1:]:
            ba, bb = bodies[a], bodies[b]
            if ba == bb or up.get(ba) == bb or up.get(bb) == ba:
                out.add(tuple(sorted((a, b))))
    return [list(p) for p in sorted(out)]
