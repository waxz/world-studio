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
  balancer   <spring_link name=".." stiffness="N/m" free_length="m"><link1 link="link1" xyz=".."/><link2 link="link2" xyz=".."/></spring_link>
             (not standard; readers ignore it): an extension spring (or a cable to one) between a point of each link. It pulls them together with
             k (s - s0) while it is longer than s0, and never pushes. About one joint, points a and L from its axis: tau = k (1 - s0/s) a L sin(theta).
             s0 = 0 is the ideal balancer (its free length hidden behind a roller): it follows a weight's sine exactly.
  loop       <loop_joint name=".."><link1 link="rod" xyz="0 0 0.3"/><link2 link="forearm" xyz="-0.08 0 0"/></loop_joint> (not standard;
             readers ignore it): the two points stay together. The tree's follower joints between them say where they are (kinematics,
             drawing); the simulator frees those joints and holds the two points together instead: the real closed loop.
"""

from __future__ import annotations

import re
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
    balancers: list[dict] = field(default_factory=list)  # {name, a, pa, b, pb, k (N/m), s0 (m)}: a pull between two links' points
    loops: list[dict] = field(default_factory=list)  # {name, a, pa, b, pb, joints: the followers between the two links}

    def __bool__(self) -> bool:
        return bool(self.springs or self.couplings or self.loops or self.balancers)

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
        out += [f"balancer {x['name']}: a spring of {x['k']:g} N/m, free length {x['s0'] * 1e3:g} mm, from {x['a']} to {x['b']}" for x in self.balancers]
        out += [f"the motor of {b} turns {a} + {n:g} x {b} (linkage or belt)" for b, (a, n) in self.couplings.items()]
        out += [f"closed loop {x['name']}: {x['a']} - {x['b']} ({', '.join(x['joints'])} follow)" for x in self.loops]
        if self.couplings:
            out.append("torques shown per joint; a coupled motor's own torque differs (tau = G^T u), so the per-joint limits and drive "
                       "studies do not hold for it")
        return out


def balancer_state(pin, model, data, balancers, x):
    """For each balancer at Pinocchio's configuration x: (point a, point b (base frame), length s (m), pull (N), ds/dq (nv))."""
    pin.computeJointJacobians(model, data, x)
    pin.updateFramePlacements(model, data)
    out = []
    for w in balancers:
        P, J = [], []
        for link, p in ((w["a"], w["pa"]), (w["b"], w["pb"])):
            if not model.existFrame(link):
                raise ValueError(f"spring_link {w['name']}: no link {link}")
            f = model.getFrameId(link)
            M, Jf = data.oMf[f], np.asarray(pin.getFrameJacobian(model, data, f, pin.LOCAL_WORLD_ALIGNED)).reshape(6, -1)
            r = M.rotation @ np.asarray(p, float)
            P.append(M.translation + r)
            J.append(Jf[:3] - np.cross(np.broadcast_to(r, (Jf.shape[1], 3)), Jf[3:].T).T)   # the point's speed: v + w x r
        d = P[1] - P[0]
        s = float(np.linalg.norm(d))
        out.append((P[0], P[1], s, w["k"] * max(0.0, s - w["s0"]), (d / s) @ (J[1] - J[0]) if s > 1e-9 else np.zeros(model.nv)))
    return out


def _xyz(e) -> list[float]:
    v = [float(x) for x in (e.get("xyz") or "0 0 0").split()]
    if len(v) != 3:
        raise ValueError(f"loop_joint, spring_link: xyz needs three numbers, got '{e.get('xyz')}'")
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

    for e in root.findall("spring_link"):
        l1, l2, name = e.find("link1"), e.find("link2"), e.get("name") or f"balancer{len(m.balancers) + 1}"
        known = {x.get("name") for x in root.findall("link")}
        if l1 is None or l2 is None or {l1.get("link"), l2.get("link")} - known or l1.get("link") == l2.get("link"):
            raise ValueError(f"spring_link {name}: needs link1 and link2, two links of the URDF")
        k, s0 = float(e.get("stiffness") or 0.0), float(e.get("free_length") or 0.0)
        if k <= 0 or s0 < 0:
            raise ValueError(f"spring_link {name}: stiffness (N/m) above 0, free_length (m) 0 or more")
        m.balancers.append({"name": name, "a": l1.get("link"), "pa": _xyz(l1), "b": l2.get("link"), "pb": _xyz(l2), "k": k, "s0": s0})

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


def edit_springs(text: str, changes: list[dict]) -> str:
    """A URDF's text with springs changed, everything else as it is. A change: {name, k, s0} of a <spring_link> (N/m, m), with pa and
    pb too where its mount points move (three numbers each, m, in link1's and link2's own frame), or {joint, k, q0} of a
    joint's <dynamics spring_stiffness spring_reference> (N m/rad, rad)."""
    def attrs(tag: str, vals: dict) -> str:
        for key, v in vals.items():
            new = f'{key}="{v if isinstance(v, str) else format(v, ".6g")}"'
            tag, n = re.subn(rf"\b{key}\s*=\s*(\"[^\"]*\"|'[^']*')", new, tag)
            if not n:
                tag = re.sub(r"\s*(/?>)$", rf" {new}\1", tag)
        return tag

    skip = [m.span() for m in re.finditer(r"<!--.*?-->", text, re.S)]
    live = lambda m: not any(a <= m.start() < b for a, b in skip)  # noqa: E731
    for c in changes:
        k, x0 = float(c["k"]), float(c["s0"] if "name" in c else c["q0"])
        if not (np.isfinite(k) and k > 0 and np.isfinite(x0)) or ("name" in c and x0 < 0):
            raise ValueError(f"spring {c.get('name') or c.get('joint')}: the stiffness must be above 0" + (", the free length 0 or more" if "name" in c else ""))
        if "name" in c:
            tags = [m for m in re.finditer(r"<spring_link\b[^>]*>", text) if live(m)]
            hit = [m for i, m in enumerate(tags) if (re.search(r"\bname\s*=\s*[\"']([^\"']*)", m[0]) or [0, f"balancer{i + 1}"])[1] == c["name"]]
            vals = {"stiffness": k, "free_length": x0}
        else:
            hit = []
            for m in re.finditer(r"<joint\b[^>]*\bname\s*=\s*[\"']" + re.escape(c["joint"]) + r"[\"'][^>]*(?<!/)>.*?</joint>", text, re.S):
                d = re.search(r"<dynamics\b[^>]*>", m[0])
                if live(m) and d and "spring_stiffness" in d[0]:
                    hit.append(re.compile(re.escape(d[0])).search(text, m.start()))
            vals = {"spring_stiffness": k, "spring_reference": x0}
        if len(hit) != 1:
            raise ValueError(f"no single spring {c.get('name') or c.get('joint')} in the URDF's own text (a xacro or an included file?)")
        ends = {"link1": c.get("pa"), "link2": c.get("pb")} if "name" in c else {}
        for link, p in ends.items():   # behind the opening tag: its place in the text stays
            if p is None:
                continue
            p = np.asarray(p, float)
            if p.shape != (3,) or not np.all(np.isfinite(p)):
                raise ValueError(f"spring {c['name']}: a mount point needs three numbers")
            stop = text.find("</spring_link>", hit[0].end())
            old = [m for m in re.finditer(rf"<{link}\b[^>]*>", text) if live(m) and hit[0].end() <= m.start() < stop]
            if len(old) != 1:
                raise ValueError(f"spring {c['name']}: no single <{link}> in the URDF's own text")
            text = text[:old[0].start()] + attrs(old[0][0], {"xyz": " ".join(format(x + 0.0, ".6g") for x in p)}) + text[old[0].end():]
            skip = [m.span() for m in re.finditer(r"<!--.*?-->", text, re.S)]
        text = text[:hit[0].start()] + attrs(hit[0][0], vals) + text[hit[0].end():]
        skip = [m.span() for m in re.finditer(r"<!--.*?-->", text, re.S)]
    return text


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


def why_not_per_joint(urdf: str | Path, joints) -> str | None:
    """Why the studies that count one motor a joint do not hold for this robot (None: they do). Springs are no reason: the model's gravity
    torque (Kinematics.inverse_dynamics) is less what they give."""
    if read(urdf).motor_matrix(joints) is None:
        return None
    return (f"{Path(urdf).name} has coupled motors (a linkage or belt over two joints): this study counts one motor a joint, "
            "so its numbers would be wrong for it")


def per_joint_only(urdf: str | Path, joints) -> None:
    """Refuse such a study for such a robot."""
    why = why_not_per_joint(urdf, joints)
    if why:
        raise ValueError(why)
