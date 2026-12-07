"""The robot model of the analysis: the URDF in Pinocchio and Coal, and what it holds before anything moves.

    model = RobotModel.load(spec)       # the URDF prepared (xacro, package://), Pinocchio + Coal
    model.summary()                     # mass, joints, limits (placeholders flagged), effort, speed, collision pairs
    model.gravity(q)                    # torques that hold a pose (base fixed)
    model.inverse(q, dq, ddq)           # RNEA: torques for a motion
    model.clearance(Q)                  # the closest pair of the robot's own collision shapes, per pose

The base is fixed (a hanging test): Pinocchio's universe is the URDF's root link, gravity along its -z. Joint
values are arrays in the spec's joint order. Collision pairs: every pair of the robot's shapes except shapes on the
same rigid body or on bodies joined by one joint (their housings touch by design) and pairs that already overlap in
the start pose (as the studio's collision checks allow them); both are listed.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np



class Kinematics:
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
    def load(cls, path: Path | str) -> "Kinematics":
        try:
            import pinocchio as pin
        except ImportError:
            raise RuntimeError("the analysis needs Pinocchio: pip install 'dryrun[analysis]'") from None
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
    kin: Kinematics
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
        from dryrun.urdf.prepare import prepare

        prep = prepare(Path(urdf), packages=packages)
        warnings = list(prep.warnings) + [f"missing file {u}: {why}" for u, why in prep.missing]
        kin = Kinematics.load(prep.urdf)
        if kin.mimic:
            warnings.append(f"mimic joints ({', '.join(kin.mimic)}) follow their leaders; they are not commanded")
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
            else:
                continue
            drop.append(k)
            self.pairs_skipped.append((a.name, b.name, why))
        for k in reversed(drop):
            self.geom.removeCollisionPair(self.geom.collisionPairs[k])
        self.gdata = pin.GeometryData(self.geom)

    def allow_start_overlaps(self, q: np.ndarray) -> list[tuple[str, str, float]]:
        """Remove the pairs that overlap at this pose (the start); returns them with their depth."""
        if self.geom is None:
            return []
        dist = self._distances(q)
        over = [k for k, dd in enumerate(dist) if dd < 0]
        out = []
        for k in reversed(over):
            cp = self.geom.collisionPairs[k]
            a, b = self.geom.geometryObjects[cp.first].name, self.geom.geometryObjects[cp.second].name
            out.append((a, b, float(-dist[k])))
            self.pairs_skipped.append((a, b, "overlap in the start pose"))
            self.geom.removeCollisionPair(cp)
        self.gdata = self.kin.pin.GeometryData(self.geom)
        return out[::-1]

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
        return np.asarray(tau)[self._idx_v]

    def inverse(self, Q: np.ndarray, DQ: np.ndarray, DDQ: np.ndarray, g=(0.0, 0.0, -9.81)) -> np.ndarray:
        """RNEA along a motion, (steps, joints): the torque the rigid bodies need (no armature, friction, damping)."""
        pin, model, data = self.kin.pin, self.kin.model, self.kin.data
        model.gravity.linear = np.asarray(g, float)
        v = np.zeros(model.nv)
        a = np.zeros(model.nv)
        out = np.full(Q.shape, np.nan)
        for k in range(len(Q)):
            if not (np.all(np.isfinite(Q[k])) and np.all(np.isfinite(DQ[k])) and np.all(np.isfinite(DDQ[k]))):
                continue
            v[:] = 0
            a[:] = 0
            v[self._idx_v], a[self._idx_v] = DQ[k], DDQ[k]
            out[k] = np.asarray(pin.rnea(model, data, self.full_q(Q[k]), v, a))[self._idx_v]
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

    def body_of(self, shape: str) -> str:
        """The link a collision shape belongs to (Pinocchio names shapes <link>_<n>)."""
        go = self.geom.geometryObjects[self.geom.getGeometryId(shape)]
        return self.kin.model.frames[go.parentFrame].name

    def clearance(self, Q: np.ndarray, stride: int = 1, within: float | None = 0.05) -> dict:
        """The closest pair along a motion: {"index": steps checked, "min": m per checked step, "pair": the closest
        pair's index per step (-1: none within), "pairs": names, "per_pair": the smallest distance of every pair,
        "within": the range measured}.

        within: exact distances only for the pairs a yes/no query (Coal's security margin) finds closer than this;
        the others count as `within` (at least that far). On meshes the yes/no query is 100x cheaper (UR5e: 0.05
        against 5.3 ms a pose). None: every pair's exact distance at every step."""
        if self.geom is None or not len(self.geom.collisionPairs):
            return {"index": np.zeros(0, int), "min": np.zeros(0), "pair": np.zeros(0, int), "pairs": [],
                    "per_pair": np.zeros(0), "within": within}
        pin, model = self.kin.pin, self.kin.model
        idx = np.arange(0, len(Q), max(1, int(stride)))
        idx = idx[np.all(np.isfinite(Q[idx]), axis=1)]
        n_pairs = len(self.geom.collisionPairs)
        mins, which = np.zeros(len(idx)), np.zeros(len(idx), int)
        per_pair = np.full(n_pairs, np.inf)
        if within is not None:
            data, gdata = model.createData(), pin.GeometryData(self.geom)
            for r in gdata.collisionRequests:
                r.security_margin = float(within)
        for n, k in enumerate(idx):
            if within is None:
                d = self._distances(Q[k])
            else:
                pin.computeCollisions(model, data, self.geom, gdata, self.full_q(Q[k]), False)
                d = np.full(n_pairs, float(within))
                for p, r in enumerate(gdata.collisionResults):
                    if r.isCollision():
                        d[p] = min(float(within), pin.computeDistance(self.geom, gdata, p).min_distance)
            d = np.round(d, 6)  # to the um (Coal's own tolerance): a pose held is a tie, and its first step wins
            which[n] = int(np.argmin(d))
            mins[n] = d[which[n]]
            if within is not None and mins[n] >= within:
                which[n] = -1
            per_pair = np.minimum(per_pair, d)
        return {"index": idx, "min": mins, "pair": which, "pairs": self.pair_names(), "per_pair": per_pair,
                "within": within}

    def near_pairs(self, margin: float = 0.05, samples: int = 4000, seed: int = 0, cache: bool = True) -> list:
        """The collision pairs that come within `margin` of each other somewhere in the joints' ranges (a random
        sweep, continuous joints over +-pi), as (shape, shape) names: the only pairs a guard has to watch. Cached
        in ~/.cache/dryrun/guard by the URDF, the joints, their ranges and the pairs checked."""
        if self.geom is None or not len(self.geom.collisionPairs):
            return []
        import hashlib
        import json
        import os

        names = self.pair_names()
        lo, hi = np.maximum(self.lower, -np.pi), np.minimum(self.upper, np.pi)
        key = hashlib.sha256(json.dumps([Path(self.urdf).read_text(), self.names, lo.round(9).tolist(),
                                         hi.round(9).tolist(), names, margin, samples, seed]).encode()).hexdigest()[:20]
        path = Path(os.environ.get("XDG_CACHE_HOME", "~/.cache")).expanduser() / "dryrun" / "guard" / f"{key}.json"
        if cache and path.exists():
            return [tuple(p) for p in json.loads(path.read_text())]
        # a yes/no query with the margin as Coal's security margin: far cheaper than distances on meshes (UR5e:
        # 0.05 against 5.3 ms a pose), the same answer to "within margin?"
        pin = self.kin.pin
        data, gdata = self.kin.model.createData(), pin.GeometryData(self.geom)
        for r in gdata.collisionRequests:
            r.security_margin = float(margin)
        near = np.zeros(len(names), bool)
        for q in np.random.default_rng(seed).uniform(lo, hi, (samples, len(lo))):
            pin.computeCollisions(self.kin.model, data, self.geom, gdata, self.full_q(q), False)
            near |= np.array([r.isCollision() for r in gdata.collisionResults])
        out = [names[k] for k in np.where(near)[0]]
        if cache:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(json.dumps(out))
        return out

    def collision_pose(self, centre: np.ndarray, depth: float = 0.005, inside: float = 0.05, samples: int = 4000,
                       seed: int = 1):
        """A pose near `centre`, `inside` the joints' real limits, where two of the robot's own shapes overlap by at
        least `depth` m, moving as few joints as it can: the target of the collision control. A random sweep keeps
        the overlapping pose nearest the centre; then each joint, the least moved first, goes back to the centre
        while the overlap stays. (pose, moved joint indices, shape a, shape b) or None."""
        if self.geom is None or not len(self.geom.collisionPairs):
            return None
        centre = np.asarray(centre, float)
        lo, hi = np.maximum(self.lower, -np.pi) + inside, np.minimum(self.upper, np.pi) - inside
        hits = lambda q: self._distances(q).min() < -depth  # noqa: E731
        best = None
        for q in np.random.default_rng(seed).uniform(lo, hi, (samples, len(centre))):
            far = float(np.linalg.norm(q - centre))
            if (best is None or far < best[0]) and hits(q):
                best = (far, q)
        if best is None:
            return None
        q = best[1].copy()
        for i in np.argsort(np.abs(q - centre)):
            back = q.copy()
            back[i] = centre[i]
            if hits(back):
                q = back
        d = self._distances(q)
        a, b = self.pair_names()[int(np.argmin(d))]
        return q, [int(i) for i in np.where(np.abs(q - centre) > 1e-12)[0]], a, b

    # ---- the report of step 1 --------------------------------------------------------------------------------------
    def summary(self, q0: np.ndarray) -> dict:
        model = self.kin.model
        links = [f for f in model.frames if f.type == self.kin.pin.FrameType.BODY]
        g = self.gravity(q0)
        return {
            "source": str(self.source), "prepared": str(self.urdf), "packages": {k: str(v) for k, v in self.packages.items()},
            "mass": self.mass(), "links": len(links), "dof": self.kin.dof(),
            "root": model.frames[1].name if len(model.frames) > 1 else "",
            "joints": [{"name": j.name, "kind": j.kind, "lower": j.lower, "upper": j.upper, "effort": j.effort,
                        "velocity": j.velocity, "placeholder": j.placeholder, "gravity_at_start": float(g[i]),
                        "inertia_at_start": float(self.inertia_diag(q0)[i])} for i, j in enumerate(self.joints)],
            "collision_shapes": 0 if self.geom is None else self.geom.ngeoms,
            "collision_pairs": len(self.pair_names()),
            "pairs_skipped": [list(p) for p in self.pairs_skipped],
            "warnings": self.warnings,
        }


class Guard:
    """The collision guard of a run (safety.py, every tick on the robot; the analysis applies it after a simulated
    run): are two of the robot's own shapes closer than `margin` at these angles? Pinocchio + Coal on the URDF's own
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

    def first(self, Q: np.ndarray, T: np.ndarray | None = None):
        """The first tick where the guard trips, at the angle Q[k] or at the target T[k], as the monitor checks a
        run: (k, hit, "at" | "commanded to") or None."""
        for k in range(len(Q)):
            for what, rows in (("at", Q), ("commanded to", T)):
                if rows is None or not np.all(np.isfinite(rows[k])):
                    continue
                hit = self.check(rows[k])
                if hit:
                    return k, hit, what
        return None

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

