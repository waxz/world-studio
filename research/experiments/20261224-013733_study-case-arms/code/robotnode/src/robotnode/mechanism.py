"""What a URDF's tree cannot say by itself: springs, belts and linkages. One reader, so the simulator, the controller's model and the
studio take the same numbers from the one URDF file (docs/urdf-linkage-belt-spring.md; the example: examples/linkage_arm).

  follower   <joint> ... <mimic joint="elbow_joint" multiplier="-1" offset="0"/>        (standard URDF)
             a joint without a motor: q = multiplier x leader + offset (a linkage's crank and rod, a belt's pulley).
  coupling   <transmission> with <type>transmission_interface/FourBarLinkageTransmission</type>, two joints (role joint1, joint2) and one
             or two actuators (standard ROS tag, ros2_control's formulas): the motor of joint2 sits before joint1, so it turns
                 theta_2 = q_1 + n q_2           n: joint2's <mechanicalReduction>
             A base-side elbow motor with a parallelogram, or a belt whose motor is on the link before. Torques: tau = G^T u, theta = G q
             (u: the motors' torques). joint2 may be a follower (the crank, the small pulley: where the motor really pulls): the motor
             then counts as its leader's, theta_2 = q_1 + n x multiplier x q_leader, and the simulator applies the torque at the
             follower, so the rod or the belt carries it. The gearbox of the motor itself stays in the actuator file (ratio), so an actuator's
             <mechanicalReduction> must be 1 here.
  spring     <dynamics damping=".." friction=".." spring_stiffness="N m/rad" spring_reference="rad"/>   (SDFormat's names; plain URDF
             readers ignore them): tau = -k (q - q0) at the joint, beside its motor.
  loop       <loop_joint name=".."><link1 link="rod" xyz="0 0 0.3"/><link2 link="forearm" xyz="-0.08 0 0"/></loop_joint> (not standard;
             readers ignore it): the two points stay together. The tree's follower joints between them say where they are (kinematics,
             drawing); the simulator frees those joints and holds the two points together instead: the real closed loop.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

FOUR_BAR = "FourBarLinkageTransmission"


@dataclass
class Mechanism:
    followers: dict[str, tuple[str, float, float]] = field(default_factory=dict)  # joint -> (leader, multiplier, offset)
    springs: dict[str, tuple[float, float]] = field(default_factory=dict)  # joint -> (N m/rad, rad)
    couplings: dict[str, tuple[str, float]] = field(default_factory=dict)  # driven joint 2 -> (joint 1, n): its motor turns q1 + n q2
    pulls: dict[str, tuple[str, float]] = field(default_factory=dict)  # driven joint 2 -> (the joint its motor pulls at, its n)
    loops: list[dict] = field(default_factory=list)  # {name, a, pa, b, pb, joints: the followers between the two links}

    def __bool__(self) -> bool:
        return bool(self.springs or self.couplings or self.loops)

    def led(self, joints) -> list[str]:
        """The followers that move with these joints (a gripper's finger whose leader is not driven is not one)."""
        return [f for f, (lead, _, _) in self.followers.items() if lead in set(joints)]

    def motor_matrix(self, joints) -> np.ndarray | None:
        """G, n x n: motor angles = G q, joint torques = G^T motor torques. None: every motor turns its own joint alone."""
        joints = list(joints)
        rows = {k: v for k, v in self.couplings.items() if k in joints}
        if not rows:
            return None
        G = np.eye(len(joints))
        for j2, (j1, n) in rows.items():
            if j1 not in joints:
                raise ValueError(f"transmission of {j2}: its joint1 {j1} is not driven by the config")
            G[joints.index(j2), joints.index(j2)] = n
            G[joints.index(j2), joints.index(j1)] = 1.0
        return G

    def spring_arrays(self, joints) -> tuple[np.ndarray, np.ndarray]:
        k = np.array([self.springs.get(j, (0.0, 0.0)) for j in joints], float).reshape(-1, 2)
        return k[:, 0], k[:, 1]

    def notes(self) -> list[str]:
        """What to tell the user of the model (the studio shows it with the model)."""
        out = [f"spring at {j}: {k:g} N m/rad, no torque at {q0:g} rad" for j, (k, q0) in self.springs.items()]
        out += [f"the motor of {b} turns {a} + {n:g} x {b} (linkage or belt)" for b, (a, n) in self.couplings.items()]
        out += [f"closed loop {x['name']}: {x['a']} - {x['b']} ({', '.join(x['joints'])} follow)" for x in self.loops]
        if self.couplings:
            out.append("torques shown per joint; a coupled motor's own torque differs (tau = G^T u), so the per-joint limits and drive "
                       "studies do not hold for it")
        return out


def _xyz(e) -> list[float]:
    v = [float(x) for x in (e.get("xyz") or "0 0 0").split()]
    if len(v) != 3:
        raise ValueError(f"loop_joint: xyz needs three numbers, got '{e.get('xyz')}'")
    return v


def parse(root: ET.Element) -> Mechanism:
    m = Mechanism()
    parent, joint_of = {}, {}  # link -> its parent link, the joint above it
    names = set()
    for j in root.findall("joint"):
        name = j.get("name")
        if j.find("child") is None:   # a <joint> of another section
            continue
        names.add(name)
        parent[j.find("child").get("link")], joint_of[j.find("child").get("link")] = j.find("parent").get("link"), name
        mi, dy = j.find("mimic"), j.find("dynamics")
        if mi is not None:
            m.followers[name] = (mi.get("joint"), float(mi.get("multiplier") or 1.0), float(mi.get("offset") or 0.0))
        if dy is not None and float(dy.get("spring_stiffness") or 0.0):
            k = float(dy.get("spring_stiffness"))
            if k < 0 or j.get("type") not in ("revolute", "continuous", "prismatic"):
                raise ValueError(f"{name}: spring_stiffness needs a moving joint and a value above 0")
            m.springs[name] = (k, float(dy.get("spring_reference") or 0.0))
    bad = [j for j in m.springs if j in m.followers]
    if bad:
        raise ValueError(f"a spring on a follower joint ({', '.join(bad)}): put it on the leader")
    for t in root.findall("transmission"):
        kind = (t.findtext("type") or t.get("type") or "").strip()
        if not kind.endswith(FOUR_BAR):
            continue
        J = {(j.findtext("role") or f"joint{i + 1}").strip(): j for i, j in enumerate(t.findall("joint"))}
        if set(J) != {"joint1", "joint2"}:
            raise ValueError(f"transmission {t.get('name')}: needs two joints with the roles joint1 and joint2")
        red = lambda e: float(e.findtext("mechanicalReduction") or 1.0)  # noqa: E731
        if red(J["joint1"]) != 1.0 or any(red(a) != 1.0 for a in t.findall("actuator")):
            raise ValueError(f"transmission {t.get('name')}: only joint2's mechanicalReduction is read; a motor's own gearbox goes into "
                             "the actuator file (ratio)")
        a, b, n = J["joint1"].get("name"), J["joint2"].get("name"), red(J["joint2"])
        pull = (b, n)
        if b in m.followers:
            lead, mul, off = m.followers[b]
            if off:
                raise ValueError(f"transmission {t.get('name')}: {b} follows {lead} with an offset: give the follower none")
            b, n = lead, n * mul
        if {a, b} - names or n == 0 or b in m.couplings:
            raise ValueError(f"transmission {t.get('name')}: joints {a}, {b}: unknown, coupled twice, or a reduction of 0")
        m.couplings[b], m.pulls[b] = (a, n), pull

    def above(link):
        out = []
        while link in parent:
            out.append(link)
            link = parent[link]
        return out

    for e in root.findall("loop_joint"):
        l1, l2 = e.find("link1"), e.find("link2")
        if l1 is None or l2 is None:
            raise ValueError(f"loop_joint {e.get('name')}: needs link1 and link2")
        a, b = l1.get("link"), l2.get("link")
        A, B = above(a), above(b)
        if not A or not B:
            raise ValueError(f"loop_joint {e.get('name')}: unknown or fixed link ({a}, {b})")
        between = [joint_of[x] for x in [x for x in A if x not in B] + [x for x in B if x not in A]]
        follow = [j for j in between if j in m.followers]
        if not follow:
            raise ValueError(f"loop_joint {e.get('name')}: no <mimic> joint between {a} and {b}: the tree must say where the loop is")
        m.loops.append({"name": e.get("name") or f"{a}_{b}", "a": a, "pa": _xyz(l1), "b": b, "pb": _xyz(l2), "joints": follow})
    return m


_cache: dict = {}


def read(urdf: str | Path) -> Mechanism:
    """The mechanism of a URDF file (kept until the file changes)."""
    p = Path(urdf)
    if p.suffix.lower() != ".urdf":
        return Mechanism()
    st = p.stat()
    key = (str(p), st.st_mtime_ns, st.st_size)
    if key not in _cache:
        if len(_cache) > 64:
            _cache.clear()
        _cache[key] = parse(ET.parse(p).getroot())
    return _cache[key]


def only_mujoco(urdf: str | Path, what: str) -> None:
    """Refuse a robot whose springs, couplings or loops a backend would leave out without a word."""
    m = read(urdf)
    if m:
        raise ValueError(f"{Path(urdf).name} has springs, coupled motors or closed loops: {what} does not model them (use runner.kind mujoco)")
