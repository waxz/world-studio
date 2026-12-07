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

    def clearance(self, Q: np.ndarray, stride: int = 1) -> dict:
        """The closest pair along a motion: {"index": steps checked, "min": m per checked step, "pair": the closest
        pair's index per step, "pairs": names, "per_pair": the smallest distance of every pair}."""
        if self.geom is None or not len(self.geom.collisionPairs):
            return {"index": np.zeros(0, int), "min": np.zeros(0), "pair": np.zeros(0, int), "pairs": [],
                    "per_pair": np.zeros(0)}
        idx = np.arange(0, len(Q), max(1, int(stride)))
        idx = idx[np.all(np.isfinite(Q[idx]), axis=1)]
        mins, which = np.zeros(len(idx)), np.zeros(len(idx), int)
        per_pair = np.full(len(self.geom.collisionPairs), np.inf)
        for n, k in enumerate(idx):
            d = self._distances(Q[k])
            which[n] = int(np.argmin(d))
            mins[n] = d[which[n]]
            per_pair = np.minimum(per_pair, d)
        return {"index": idx, "min": mins, "pair": which, "pairs": self.pair_names(), "per_pair": per_pair}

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
