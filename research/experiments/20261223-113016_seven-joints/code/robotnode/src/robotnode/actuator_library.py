"""The actuator library: real motors and QDD actuators (actuator_library.yaml) and the joint values a joint driven by one gets.

`preset(id, ratio=None, gearbox=None)` gives, for the OUTPUT of the joint (after the reduction):

    armature   kg m^2     rotor inertia x ratio^2                                  (datasheet inertia)
    friction   N m        qdd: the maker's back-drive torque                       (estimated 5 % of rated when not given)
                          stepper: detent (4 % of holding) x ratio + the gearbox's loss per N m   (estimated)
    damping    N m s/rad  5 % of the rated torque at the rated speed               (estimated: no datasheet gives it)
    kp, kd     N m/rad, N m s/rad   kp: the peak torque at 0.5 rad of error; kd: critical damping on the armature alone
                          (a start: "Suggest from inertia" in the Drives card limits them to what the links' inertia bears)
    motor_peak, motor_rated, current, ratio, efficiency   the Drives card's torque-limit table (peak at the rotor = output / (ratio x efficiency))
    mass       kg         the motor's (a gearbox is not added)

and `estimated`: the keys that are estimates, not datasheet numbers. Pure numpy-free Python.
"""
from __future__ import annotations

import math
from functools import lru_cache
from pathlib import Path

FILE = Path(__file__).with_name("actuator_library.yaml")
QDD_EFFICIENCY = 0.9        # one planetary stage, up to 10:1 (assumed: the datasheets give no efficiency; small planetary gearheads are catalogued at about
                            # 90 % a stage, e.g. 90 / 81 / 72 % for one / two / three stages): a reduction of N needs ceil(log10 N) stages


def planetary_stages(n: float) -> int:
    """The planetary stages a reduction of n needs, about 10:1 a stage at most: 9:1 one, 40:1 two, 150:1 three."""
    return max(1, math.ceil(math.log10(max(float(n), 1.0)) - 1e-9))
STAGE_KG_PER_NM = 0.0023  # an added planetary stage weighs about this per N m of output peak torque (estimate): the DM-J4340 (two stages, 27 N m,
                          # 0.362 kg) less the DM-J4310 (the same 14 pole-pair motor class, one stage, 0.300 kg) is 0.062 kg (the maker's manuals);
                          # gear mass grows about with the torque it carries. The same pair checks the 0.9 a stage: at equal current (7.5 A) the J4340
                          # gives 27 x 7.5 / 8 = 25.3 N m, the J4310's 7 N m x 4 x 0.9 = 25.2 N m
STEPPER_RPM = 600.0         # a usable speed of a hybrid stepper, at the motor
PEAK_ERROR_RAD = 0.5        # kp: the peak torque at this error


@lru_cache(maxsize=1)
def _raw() -> dict:
    import yaml

    return yaml.safe_load(FILE.read_text(encoding="utf-8"))


def _user(path) -> dict:
    """The user's own motors (a YAML file `motors:` of the same entries), or {} when there is none."""
    import yaml

    if not path or not Path(path).is_file():
        return {}
    d = yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}
    return {k: {**v, "origin": "user"} for k, v in (d.get("motors") or {}).items() if isinstance(v, dict)}


def motors(user=None) -> dict:
    """The built-in motors, then the user's (`user`: the path of the user's library file)."""
    return {**{k: {**v, "origin": "builtin"} for k, v in _raw()["motors"].items()}, **_user(user)}


def gearboxes() -> dict:
    return _raw().get("gearboxes", {})


def catalog(user=None) -> list[dict]:
    """One row per motor for the card's list: peak and rated torque at the output as the preset gives them (`peak_est`: the peak is an estimate)."""
    out = []
    for k, m in motors(user).items():
        try:
            p = preset(k, user=user)
            peak, rated, est = p["peak_torque"], p["rated_torque"], p["estimated"]
        except (ValueError, KeyError):
            peak, rated, est = m.get("peak_torque"), m.get("rated_torque") or m.get("holding_torque"), []
        out.append({"id": k, "name": m["name"], "kind": m["kind"], "ratio": m.get("ratio", 1), "peak_torque": peak, "rated_torque": rated,
                    "peak_est": "peak_torque" in est, "mass": m.get("mass"), "rotor_inertia": m.get("rotor_inertia"),
                    "inertia_est": "armature" in est, "confidence": m.get("confidence", "datasheet"), "source": m.get("source", ""),
                    "note": m.get("note", ""), "origin": m["origin"]})
    return out


def _r(x, d=4):
    return None if x is None else float(f"{x:.{d}g}")


def preset(motor: str, ratio: float | None = None, gearbox: str | None = None, user=None) -> dict:
    """The joint values of motor `motor`: its own ratio, or a `gearbox` on it (the reductions multiply), or a total `ratio`. A motor is a rated and a peak torque, a rotor inertia and a reduction: a stepper is such a motor with a high reduction."""
    ms = motors(user)
    if motor not in ms:
        raise KeyError(f"no motor {motor!r} in the library")
    m = ms[motor]
    kind = m["kind"]
    est: list[str] = []
    gb = None
    if gearbox:
        gb = gearboxes().get(gearbox)
        if gb is None:
            raise KeyError(f"no gearbox {gearbox!r} in the library")
    base = float(m.get("ratio", 1) or 1)
    # any motor takes a gearbox: its reduction multiplies the motor's own (a bare motor has 1); a `ratio` is the total
    n = float(ratio if ratio else base * float(gb["ratio"]) if gb else base)
    if n <= 0:
        raise ValueError("ratio must be positive")
    if kind == "qdd":
        eff = QDD_EFFICIENCY ** planetary_stages(n / (float(gb["ratio"]) if gb else 1.0)) * (float(gb["efficiency"]) if gb else 1.0)
        est.append("efficiency")
        rated = m.get("rated_torque")
        peak = m.get("peak_torque")
        if rated is None and peak is None:
            raise ValueError(f"{motor}: no torque in the library")
        if peak is None:
            peak = 2.5 * rated
            est.append("peak_torque")
        if rated is None:
            rated = peak / 2.5
            est.append("rated_torque")
        # a replaced ratio scales the torque with it (the rotor's torque is the datasheet's, at its own ratio), and an added stage's loss with it
        scale = n / float(m.get("ratio", n))
        e_own = QDD_EFFICIENCY ** planetary_stages(float(m.get("ratio", n)))
        e_new = QDD_EFFICIENCY ** planetary_stages(n / (float(gb["ratio"]) if gb else 1.0))
        tq = scale * e_new / e_own
        peak, rated = peak * tq, rated * tq
        motor_peak, motor_rated = peak / (n * eff), rated / (n * eff)
        rpm = (m.get("rated_speed") or 0) / scale if m.get("rated_speed") else None
        fr = m.get("backdrive")
        if fr is None:
            fr, _ = 0.05 * rated, est.append("friction")
        else:
            fr = fr * scale
        if gb:
            fr += float(gb["friction_per_nm"]) * rated
    else:
        eff = float(gb["efficiency"]) if gb else 1.0
        if gb is None and n != 1:
            eff = 0.85
            est.append("efficiency")
        hold = float(m["holding_torque"])
        motor_peak = motor_rated = hold
        rated = hold * n * eff
        peak = rated
        rpm = STEPPER_RPM / n
        est.append("peak_torque")
        loss = float(gb["friction_per_nm"]) if gb else (0.03 if n != 1 else 0.0)
        fr = 0.04 * hold * n + loss * rated
        est.append("friction")
    # a higher reduction than the motor's own needs more gear stages, and they weigh: the motor's mass plus STAGE_KG_PER_NM per added stage per N m
    own = planetary_stages(base) if base > 1 else 0
    added = max(0, planetary_stages(n) - own) if n > base * (1 + 1e-9) else 0
    gear_mass = added * STAGE_KG_PER_NM * float(peak) if not gb else (planetary_stages(float(gb["ratio"])) * STAGE_KG_PER_NM * float(peak))
    mass = (float(m["mass"]) + gear_mass) if m.get("mass") is not None else None
    if gear_mass > 0:
        est.append("mass")
    j_rotor = m.get("rotor_inertia")
    if j_rotor is None and m.get("armature") is None:
        raise ValueError(f"{motor}: no rotor inertia in the library")
    base_n = float(m.get("ratio", n) or n)
    arm = m["armature"] * (n / base_n) ** 2 if m.get("armature") is not None else j_rotor * n * n   # a joint's own armature scales with the ratio
    if m.get("confidence") == "typical":
        est.append("armature")
    est.extend(m.get("estimated") or [])   # numbers the entry itself says are stand-ins
    w = (rpm or 0) * 2 * math.pi / 60
    if w <= 0:   # no rated speed in the datasheet: 150 rpm at the output
        w = 150 * 2 * math.pi / 60
    damping = 0.05 * rated / w
    est.append("damping")
    kp = peak / PEAK_ERROR_RAD
    kd = 2.0 * math.sqrt(kp * arm)
    for key, v in (("friction", None), ("damping", None), ("kp", None), ("kd", None)):   # values the entry states replace the rules
        if m.get(key) is not None:
            if key == "friction":
                fr = float(m[key])
            elif key == "damping":
                damping = float(m[key])
            elif key == "kp":
                kp = float(m[key])
            else:
                kd = float(m[key])
            if key in est:
                est.remove(key)
    return {"motor": motor, "name": m["name"], "kind": kind, "confidence": m.get("confidence", "datasheet"), "source": m.get("source", ""),
            "ratio": _r(n), "efficiency": _r(eff), "armature": _r(arm), "friction": _r(fr), "damping": _r(damping), "kp": _r(kp), "kd": _r(kd),
            "peak_torque": _r(peak), "rated_torque": _r(rated), "motor_peak": _r(motor_peak), "motor_rated": _r(motor_rated), "current": 1.0,
            "mass": _r(mass) if mass is not None else None, "gear_mass": _r(gear_mass), "resistance": m.get("resistance"), "kt": m.get("kt"), "rotor_inertia": j_rotor, "origin": m["origin"],
            "gearbox": gearbox, "estimated": sorted(set(est))}


# ---- the user's library file ----------------------------------------------------------------------------------------------------------------------
KINDS = ("qdd", "stepper")
NUMBERS = ("ratio", "peak_torque", "rated_torque", "holding_torque", "peak_current", "rated_current", "kt", "resistance", "inductance",
           "rotor_inertia", "armature", "backdrive", "backlash_deg", "mass", "rated_speed", "rated_voltage", "friction", "damping", "kp", "kd")
TEXT = ("name", "kind", "confidence", "source", "note")


def clean_entry(entry: dict) -> dict:
    """A user's motor as the library keeps it: known keys, numbers finite and not negative, a kind, a torque and an inertia (or armature)."""
    if not isinstance(entry, dict):
        raise ValueError("the motor must be an object")
    out: dict = {}
    for k in TEXT:
        if entry.get(k) not in (None, ""):
            out[k] = str(entry[k]).strip()[:200]
    for k in NUMBERS:
        v = entry.get(k)
        if v in (None, ""):
            continue
        try:
            x = float(v)
        except (TypeError, ValueError):
            raise ValueError(f"{k}: a number") from None
        if not math.isfinite(x) or x < 0:
            raise ValueError(f"{k}: a number, not negative")
        out[k] = x
    if out.get("kind") not in KINDS:
        raise ValueError(f"kind: one of {', '.join(KINDS)}")
    if not out.get("name"):
        raise ValueError("a name for the motor")
    if out["kind"] == "stepper" and not out.get("holding_torque"):
        raise ValueError("a stepper needs its holding_torque (N m at the motor)")
    if out["kind"] == "qdd" and not (out.get("peak_torque") or out.get("rated_torque")):
        raise ValueError("an actuator needs its peak_torque or rated_torque (N m at the output)")
    if not (out.get("rotor_inertia") or out.get("armature")):
        raise ValueError("the rotor_inertia (kg m² at the motor) or the armature (kg m² at the joint)")
    if out.get("ratio", 1) <= 0:
        raise ValueError("ratio: above zero")
    out.setdefault("ratio", 1.0)
    out.setdefault("confidence", "user")
    return out


def slug(text: str) -> str:
    import re

    s = re.sub(r"[^a-z0-9]+", "_", str(text).lower()).strip("_")[:48]
    if not s:
        raise ValueError("an id for the motor")
    return s


def _write(path, motors_: dict) -> None:
    import yaml

    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    head = "# The user's actuator library: motors added in the studio (Control tab, Actuator library card). Same entries as robotnode's actuator_library.yaml.\n"
    p.write_text(head + yaml.safe_dump({"version": 1, "motors": motors_}, sort_keys=False, allow_unicode=True), encoding="utf-8")


def save_user(path, motor_id: str, entry: dict) -> str:
    """Add or replace the user's motor `motor_id` (a built-in id is refused: copy it under a new one). Returns the id."""
    import yaml

    mid = slug(motor_id)
    if mid in _raw()["motors"]:
        raise ValueError(f"{mid} is a built-in motor: save the copy under another id")
    e = clean_entry(entry)
    cur = {}
    if Path(path).is_file():
        cur = (yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}).get("motors") or {}
    cur[mid] = e
    _write(path, cur)
    return mid


def delete_user(path, motor_id: str) -> None:
    import yaml

    if motor_id in _raw()["motors"]:
        raise ValueError("a built-in motor cannot be deleted")
    cur = {}
    if Path(path).is_file():
        cur = (yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}).get("motors") or {}
    if motor_id not in cur:
        raise ValueError(f"no motor {motor_id} in your library")
    del cur[motor_id]
    _write(path, cur)


def entry_of(motor_id: str, user=None) -> dict:
    """The motor's entry as written (to copy or edit)."""
    ms = motors(user)
    if motor_id not in ms:
        raise KeyError(f"no motor {motor_id!r} in the library")
    return {k: v for k, v in ms[motor_id].items() if k != "origin"}
