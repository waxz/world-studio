"""What moves in an asset made from files: its URDF has the joints (their axes and limits: how far, how fast, how strong),
its asset.yaml says what they are for:

    surfaces:                    # links that carry parcels along: a belt's top, a row of wheels
      - {link: belt, velocity: [0.5, 0, 0]}            # m/s, in the link's frame; name, parts (its collisions, by name: only these)
                                                       # turns: true: a parcel on it is turned with the link (a turntable's deck)
    actuators:                   # joints a motor drives; every joint that is not fixed has one
      - {name: push, joint: plate_slide, positions: {home: 0.0, pushed: 0.65}}
      - {name: steer, joints: [row0, row1, row2]}      # several that go together, or each by its row
    sensors:                     # beams that see parcels, in the asset's frame
      - {name: eye, kind: ir_sensor, beams: [[[0, -0.45, 0.85], [0, 0.45, 0.85]]]}

A position is m (prismatic) or degrees (revolute, continuous; the URDF's own limits stay in rad). An actuator's first
position is its home: where it stands at the start and in the URDF's drawing here; `home:` where it has no positions
(default 0). `speed` (m/s, deg/s) and `force` (N, N m) in place of the URDF's limits. `accel` (m/s2, default 1): the
surfaces' motor.

A command is by the actuator's name (robotnode/flow Flow.command): a position's name, a number (kept within the limits),
or true / false for the second / first position.
"""

from __future__ import annotations

import math
import re

import numpy as np

DEG = math.pi / 180
RESERVED = {"element", "row", "run", "speed", "traction", "catch_up", "grip", "running", "moving", "speed_set"}
_NAME = re.compile(r"[A-Za-z][A-Za-z0-9_]*\Z")
DEFAULT_MASS, DEFAULT_INERTIA = 1.0, 0.01  # kg, kg m2: a moving link the URDF gives no mass


def _num(v, what: str) -> float:
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
        raise ValueError(f"{what}: {v!r} is not a number")
    return float(v)


def _rows(meta: dict, key: str, allowed: set, where: str) -> list[dict]:
    rows = meta.get(key) or []
    if not isinstance(rows, list) or not all(isinstance(r, dict) for r in rows):
        raise ValueError(f"{where}: {key} is a list of {{...}}")
    for r in rows:
        if bad := set(r) - allowed:
            raise ValueError(f"{where}: {key}: unknown {', '.join(sorted(map(str, bad)))} (it has {', '.join(sorted(allowed))})")
    return rows


def _name(v, what: str, seen: set) -> str:
    if not isinstance(v, str) or not _NAME.match(v) or v in RESERVED:
        raise ValueError(f"{what}: name {v!r}: letters, digits and _, not one of {', '.join(sorted(RESERVED))}")
    if v in seen:
        raise ValueError(f"{what}: two named {v}")
    seen.add(v)
    return v


def read_actuators(meta: dict, joints: dict[str, dict], where: str) -> list[dict]:
    """asset.yaml's actuators against the URDF's moving joints ({name: {"type", "lower", "upper" (or None), "velocity",
    "effort"}}, SI): [{"name", "unit", "positions", "joints": [{"name", "lower", "upper", "home", "speed", "force"}]}], in
    the unit commands have."""
    out, seen, used = [], set(), set()
    for r in _rows(meta, "actuators", {"name", "joint", "joints", "positions", "home", "speed", "force"}, where):
        name = _name(r.get("name"), f"{where}: an actuator", seen)
        w = f"{where}: actuator {name}"
        js = r["joints"] if "joints" in r else [r.get("joint")]
        if not isinstance(js, list) or not js or ("joint" in r and "joints" in r):
            raise ValueError(f"{w}: joint: a joint, or joints: a list of them")
        for j in js:
            if j not in joints:
                raise ValueError(f"{w}: no moving joint {j} in the URDF (it has {', '.join(joints) or 'none'})")
            if j in used:
                raise ValueError(f"{w}: joint {j} has two actuators")
            used.add(j)
        types = {joints[j]["type"] for j in js}
        if len(types) > 1:
            raise ValueError(f"{w}: its joints both slide and turn: an actuator each")
        k, unit = (1.0, "m") if types == {"slide"} else (DEG, "deg")
        pos = r.get("positions") or {}
        if not isinstance(pos, dict):
            raise ValueError(f"{w}: positions: {{name: value}}")
        names: set = set()
        positions = {_name(n, f"{w}: a position", names): _num(v, f"{w}: position {n}") for n, v in pos.items()}
        home = next(iter(positions.values()), 0.0) if "home" not in r else _num(r["home"], f"{w}: home")
        rows = []
        for j in js:
            u = joints[j]
            lo, hi = (None if u[b] is None else u[b] / k for b in ("lower", "upper"))
            for n, v in {**positions, "home": home}.items():
                if (lo is not None and v < lo - 1e-6) or (hi is not None and v > hi + 1e-6):
                    raise ValueError(f"{w}: {n} {v:g} {unit} is outside joint {j}'s limits, {lo:g} to {hi:g}")
            speed = _num(r["speed"], f"{w}: speed") if "speed" in r else (u["velocity"] or 0.0) / k
            force = _num(r["force"], f"{w}: force") if "force" in r else (u["effort"] or 0.0)
            if speed <= 0 or force <= 0:
                raise ValueError(f"{w}: joint {j} needs a speed and a force above 0: velocity and effort of the URDF's <limit>, or "
                                 "speed and force here")
            rows.append({"name": j, "lower": lo, "upper": hi, "home": home, "speed": speed, "force": force})
        out.append({"name": name, "unit": unit, "positions": positions, "joints": rows})
    if free := [j for j in joints if j not in used]:
        raise ValueError(f"{where}: joints {', '.join(free)} move and nothing drives them: name them under actuators in the asset.yaml "
                         "beside it (a robot is a robot config)")
    return out


def target(act: dict, value, joint: dict) -> float:
    """What a command means for one of an actuator's joints, in the actuator's unit."""
    names = list(act["positions"])
    if isinstance(value, (bool, np.bool_)):
        if len(names) < 2:
            raise ValueError(f"{act['name']}: true or false needs two positions (it has {', '.join(names) or 'none'})")
        value = act["positions"][names[1 if value else 0]]
    elif isinstance(value, str):
        if value not in act["positions"]:
            raise ValueError(f"{act['name']}: no position {value!r} (it has {', '.join(names) or 'none'})")
        value = act["positions"][value]
    v = _num(value if not isinstance(value, np.number) else value.item(), act["name"])
    if joint["lower"] is not None:
        v = max(v, joint["lower"])
    if joint["upper"] is not None:
        v = min(v, joint["upper"])
    return v


def at_position(act: dict, values: list[float]) -> str | None:
    """The named position every joint of an actuator is at (within 3 % of the way between its positions), or None."""
    P = act["positions"]
    if not P:
        return None
    tol = max(0.03 * (max(P.values()) - min(P.values())), 0.001 if act["unit"] == "m" else 0.5)
    return next((n for n, p in P.items() if all(abs(v - p) <= tol for v in values)), None)


class Motion:
    """Where the moving links are: each a turn and a shift of the asset's home drawing (the asset's frame)."""

    def __init__(self, model: dict):
        self.links = model["links"]  # parents first
        self.scale = {l["joint"]: 1.0 if l["type"] == "slide" else DEG for l in self.links}

    def poses(self, values: dict[str, float]) -> dict:
        """{link: (quaternion, shift)}: a point x of the link at home is now at rotate(q, x) + shift. values: a joint's
        position (m, deg)."""
        from robotnode.assets.shapes import _quat_mul, _quat_rot

        out = {None: ((1.0, 0.0, 0.0, 0.0), np.zeros(3))}
        for l in self.links:
            q0, t0 = out[l["parent"]]
            d = (values[l["joint"]] - l["home"]) * self.scale[l["joint"]]
            if l["type"] == "slide":
                out[l["name"]] = (q0, t0 + _quat_rot(q0, l["axis"] * d))
            else:
                q = (math.cos(d / 2), *(l["axis"] * math.sin(d / 2)))
                out[l["name"]] = (tuple(_quat_mul(q0, q)), t0 + _quat_rot(q0, l["pos"] - _quat_rot(q, l["pos"])))
        return out

    def turns(self, poses: dict, speeds: dict[str, float]) -> dict:
        """{link: (its turning rad/s, the velocity that gives a point at the asset's origin)}, from the turning joints up to
        it: a point x on it goes at slides' velocity + v + w x x. speeds: a joint's (m/s, deg/s)."""
        from robotnode.assets.shapes import _quat_rot

        out = {None: (np.zeros(3), np.zeros(3))}
        for l in self.links:
            w, v = out[l["parent"]]
            if l["type"] != "slide":
                q, t = poses[l["parent"]]
                a = _quat_rot(q, l["axis"] * (speeds[l["joint"]] * DEG))
                p = _quat_rot(q, l["pos"]) + t
                w, v = w + a, v + np.array([p[1] * a[2] - p[2] * a[1], p[2] * a[0] - p[0] * a[2], p[0] * a[1] - p[1] * a[0]])
            out[l["name"]] = w, v
        return out

    def slides(self, poses: dict, speeds: dict[str, float]) -> dict:
        """{link: its velocity from the sliding joints up to it, m/s}. speeds: a joint's (m/s, deg/s)."""
        from robotnode.assets.shapes import _quat_rot

        out = {None: np.zeros(3)}
        for l in self.links:
            v = out[l["parent"]]
            out[l["name"]] = v + _quat_rot(poses[l["parent"]][0], l["axis"] * speeds[l["joint"]]) if l["type"] == "slide" else v
        return out
