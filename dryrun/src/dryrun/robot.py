"""The robot as a run needs it, read from the URDF alone (no Pinocchio): the joints driven, in order, their limits,
effort and speed, and whether a limit is a real stop. The analysis (robot_studio's studio/dryrun/model.py) loads the
same URDF with Pinocchio for the dynamics and collisions; both give the same joints in the same order.

    robot = Robot.load(spec)                 # the URDF prepared (xacro, package://: urdf/prepare.py), then read
    robot.names, robot.lower, robot.upper, robot.effort, robot.velocity, robot.placeholder
    robot.gravity(q)                         # torques that hold a pose: Pinocchio if installed, else MuJoCo

`joints: all` is every moving joint that is not a mimic, in Pinocchio's order: depth first from the root link, the
child joints of a link in the order of their names (urdfdom keeps them in a map).
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

MOVING = {"revolute": "hinge", "continuous": "continuous", "prismatic": "slide"}


@dataclass
class Robot:
    urdf: Path                      # the prepared URDF (absolute paths)
    source: Path                    # the spec's
    names: list[str]
    kinds: list[str]
    lower: np.ndarray
    upper: np.ndarray
    effort: np.ndarray
    velocity: np.ndarray
    placeholder: np.ndarray         # a limit this wide (or none) is not a mechanical stop
    mass: float                     # the URDF's <mass> values summed
    mimic: list[str] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)
    gravity_g: tuple = (0.0, 0.0, -9.81)
    _gravity: object = None

    @classmethod
    def load(cls, urdf: str | Path, names: list[str] | str = "all", packages: list | None = None,
             placeholder: float = 6.2) -> "Robot":
        from dryrun.urdf.prepare import prepare

        prep = prepare(Path(urdf), packages=packages)
        warnings = list(prep.warnings) + [f"missing file {u}: {why}" for u, why in prep.missing]
        joints, mimic = urdf_joints(prep.urdf)
        if mimic:
            warnings.append(f"mimic joints ({', '.join(mimic)}) follow their leaders; they are not commanded")
        by = {j["name"]: j for j in joints}
        chosen = [j["name"] for j in joints] if names == "all" else list(names)
        for n in chosen:
            if n not in by:
                raise KeyError(f"{Path(urdf).name} has no joint '{n}' (joints: {', '.join(by)})")
        J = [by[n] for n in chosen]
        lo = np.array([j["lower"] for j in J])
        hi = np.array([j["upper"] for j in J])
        mass = sum(float(m.get("value", 0)) for m in ET.parse(prep.urdf).getroot().iterfind("./link/inertial/mass"))
        return cls(prep.urdf, Path(urdf), chosen, [j["kind"] for j in J], lo, hi, np.array([j["effort"] for j in J]),
                   np.array([j["velocity"] for j in J]), ~np.isfinite(hi - lo) | (hi - lo >= 2 * placeholder), mass,
                   mimic, warnings)

    def filter_pairs(self) -> list[list[str]]:
        """Pairs of links with collision shapes that a simulator must not collide: links on the same rigid body (joined
        by fixed joints) or on two bodies joined by one moving joint. Their housings touch by design; MuJoCo filters
        them itself (a body and its parent), PhysX only links joined directly, and a USD keeps every fixed link a body
        of its own. Pinocchio's rule in the analysis gives the same pairs."""
        return link_filter_pairs(self.urdf)

    def gravity(self, q: np.ndarray, g=None) -> np.ndarray:
        """The joint torques that hold pose q against gravity (base fixed): Pinocchio if installed, else MuJoCo."""
        if self._gravity is None:
            self._gravity = gravity_function(self.urdf, self.names)
        return self._gravity(np.asarray(q, float), self.gravity_g if g is None else g)


def urdf_joints(path: Path) -> tuple[list[dict], list[str]]:
    """The moving joints of a URDF in Pinocchio's order, and the mimic joints left out."""
    root = ET.parse(path).getroot()
    joints = root.findall("joint")
    children = {}
    has_parent = set()
    for j in joints:
        p, c = j.find("parent").get("link"), j.find("child").get("link")
        children.setdefault(p, []).append(j)
        has_parent.add(c)
    roots = [ln.get("name") for ln in root.findall("link") if ln.get("name") not in has_parent]
    out, mimic = [], []

    def visit(link: str):
        for j in sorted(children.get(link, []), key=lambda e: e.get("name")):
            kind = MOVING.get(j.get("type"))
            if kind and j.find("mimic") is not None:
                mimic.append(j.get("name"))
            elif kind:
                lim = j.find("limit")
                a = lambda k, d: float(lim.get(k, d)) if lim is not None else float(d)  # noqa: E731
                lo, hi = (a("lower", 0.0), a("upper", 0.0)) if kind != "continuous" else (-np.inf, np.inf)
                out.append({"name": j.get("name"), "kind": kind, "lower": lo, "upper": hi,
                            "effort": a("effort", 0.0), "velocity": a("velocity", 0.0)})
            visit(j.find("child").get("link"))

    for r in roots:
        visit(r)
    return out, mimic


def link_filter_pairs(path: Path) -> list[list[str]]:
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


def gravity_function(urdf: Path, names: list[str]):
    """g(q, gravity) -> torques holding pose q, from Pinocchio or MuJoCo, whichever is installed."""
    try:
        import pinocchio as pin
    except ImportError:
        pin = None
    if pin is not None:
        try:
            model = pin.buildModelFromUrdf(str(urdf), True)  # mimic joints follow their leaders, as in the analysis
        except TypeError:  # a Pinocchio without mimic support
            model = pin.buildModelFromUrdf(str(urdf))
        data = model.createData()
        iq = [model.joints[model.getJointId(n)].idx_q for n in names]
        iv = [model.joints[model.getJointId(n)].idx_v for n in names]

        def g_pin(q, g):
            model.gravity.linear = np.asarray(g, float)
            full = pin.neutral(model)
            full[iq] = q
            return np.asarray(pin.computeGeneralizedGravity(model, data, full))[iv]

        return g_pin
    try:
        import mujoco
    except ImportError:
        raise RuntimeError("the torques that hold a pose (initial.hold_target: settle) need Pinocchio or MuJoCo: "
                           "pip install pin, or mujoco") from None
    from dryrun.urdf.mujoco import load_robot

    spec, _, _ = load_robot(Path(urdf), "fixed")
    m = spec.compile()
    d = mujoco.MjData(m)
    jid = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n) for n in names]
    qadr, dadr = [int(m.jnt_qposadr[j]) for j in jid], [int(m.jnt_dofadr[j]) for j in jid]

    def g_mj(q, g):
        m.opt.gravity[:] = g
        d.qpos[:] = m.qpos0
        d.qpos[qadr] = q
        d.qvel[:] = 0
        mujoco.mj_forward(m, d)
        return d.qfrc_bias[dadr].copy()

    return g_mj
