"""A drive-architecture study as a file: the experiment of the Drive study card, run headless, reproducibly, from a YAML spec.

    python -m worldstudio.study run examples/studies/hybrid_arm.yaml -o reports/hybrid_arm     # run, write results.json + report.md + figures
    python -m worldstudio.study render reports/hybrid_arm                                      # redraw the report and figures from results.json
    python -m worldstudio.study motors                                                         # the actuator library's motors

It calls the same studio actions the web page does (drive_sweep, drive_backdrive, drive_ratio_sweep: robotnode/drive_arch.py), so a number
here is the number the card shows. The spec names the robot, the motors, the architectures (the joints' motors and ratios, or a sweep of
how many joints are geared), the conditions (same rated torque, or the library's own ratings), the poses and the torque monitor; the run
writes the spec, a manifest (git revision, library hash, versions, date), every result and a report with the figures.

Spec (only `robot` and the designs are needed; see examples/studies/*.yaml):

    name: hybrid_arm
    robot: ../rebot_b601_rs/rebot_b601_rs_mit.yaml      # a robot config, relative to the spec
    question: ...                                       # optional: the question the report opens with

    designs:                                            # any number of designs (an alias: `architectures` as a list)
      - name: as_built
        label: As built (RS06 / RS00)                   # optional: the name the report shows
        joints: {"1-3": {motor: robstride_rs06}, "4-6": {motor: robstride_rs00}}    # a range of joints, "all", or a list with one entry per joint
      - name: stronger_wrist
        joints: {all: {motor: robstride_rs06}, "4-6": {rated: 8, mass: 0.5, rotor_inertia: 1.2e-5}}   # later ranges add to (override) earlier ones
    # a joint: a library motor (with `ratio` or `gearbox`), and any of these over the library's values:
    #   rated, peak (N m at the output), motor_rated, motor_peak (N m at the rotor: x ratio x efficiency), mass (kg), rotor_inertia (kg m^2 at the
    #   rotor: armature = rotor_inertia x ratio^2), armature (kg m^2 at the joint), friction (N m at the output), efficiency, kp (N m/rad)
    #   with no motor: ratio, rated and rotor_inertia (or armature) are needed; peak = rated, efficiency 0.9, friction 0 unless given
    reference: as_built                                 # the design the others are compared with (default: the first)
    between: {from: all_qdd, design: hybrid, to: all_high}   # optional: names a from / design / to trio (the split sweep, the colours of the figures)

    # or the QDD / high-ratio split sweep: all QDD, all high-ratio and every split (the first k joints QDD); between = all QDD, the hybrid, all high-ratio
    motors: {qdd: cubemars_ak80_8_kv60, high: {motor: pololu_nema17_42x38_2267, ratio: 50}}
    architectures: {split_sweep: true, hybrid: 3}

    conditions: [{name: same_rated, rated: 25}, {name: library}]   # rated: the same rated (= peak) output torque on every joint, N m
    poses: {samples: 300, seed: 1, even: true}
    dynamic: {accel: 2.0}                               # m/s^2 of the tip for the dynamic payload
    monitor: {noise: 0.01, sigma: 3.0, unc: 0.3, speed: 0.5}     # the torque monitor and the tip speed of a contact
    contact: {k: 75000, m: 0.6}                         # the body region a contact meets (ISO/TS 15066 Annex A: hand and fingers)
    clamp: {speed: 0.25, reaction: 0.01, dir: -z}       # a hand trapped under the tool: approach speed m/s, the monitor's stop time s, the motion
    motor_drag: 0.02                                    # N m at the rotor (cogging, bearings): an estimate
    urdf_baseline: lightest                             # what the URDF's own drives weigh: lightest | a number (kg per joint) | {arch: design}
    ratio_sweep: {motor: pololu_nema17_42x38_2267, ratios: [5, 8, 15, 30, 50, 100], joints: all}
    sensitivity: {motor_drag: [0.01, 0.02, 0.04], noise: [0.005, 0.01, 0.02]}
    verify: {poses: 2, dirs: [z]}                       # the physics checks (robotnode/drive_verify.py, MuJoCo) per design; poses: 0 skips them
"""

from __future__ import annotations

import argparse
import hashlib
import json
import platform
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import yaml

SCHEMA = 1
DEFAULTS = {
    "poses": {"samples": 300, "seed": 1, "even": True},
    "dynamic": {"accel": 2.0},
    "monitor": {"noise": 0.01, "sigma": 3.0, "unc": 0.3, "speed": 0.5},
    "motor_drag": 0.02,
    "urdf_baseline": "lightest",
    "conditions": [{"name": "library"}],
    "criteria": {"payload_kept": 0.7, "cost_paid": 0.35},
    "forces": [2, 5, 10, 20, 40],
    "contact": {"k": 75e3, "m": 0.6},
    "clamp": {"speed": 0.25, "reaction": 0.01, "dir": "-z"},
    "verify": {"poses": 2, "dirs": ["z"], "seed": 7},
}
HEADLINE = ("payload_rating", "moment_hardest", "monitor_push")      # the three questions: payload, back-drive by hand, a stop the monitor can make
# the headline metrics: key -> (label, unit, more is better, group)
METRICS = {
    # payload as an arm maker rates it: the mass moved at the drives' peak torque (2 m/s²), carried at 90 % of the workspace (the rated payload) and at
    # the median pose (the most it lifts in a good pose); the reBot B601-RS so gives 2.55 and 4.85 kg against its published 2.5 and 5 kg
    "payload_rating": ("Rated payload (peak torque, 90 % of the workspace)", "kg", True, "Payload"),
    "payload_peak": ("Maximum payload (peak torque, median pose)", "kg", True, "Payload"),
    "payload_rated": ("Payload at the continuous torque (median pose)", "kg", True, "Payload"),
    "payload_rated_p10": ("Rated payload at the continuous torque (90 % of the workspace)", "kg", True, "Payload"),
    "hold_rated": ("Static push held at the continuous torque", "N", True, "Payload"),
    "push_easiest": ("Easiest push that moves the arm", "N", False, "Back-drivability"),
    "push_hardest": ("Hardest push that moves the arm", "N", False, "Back-drivability"),
    "moment_hardest": ("Effort to twist the tool by hand", "N·m", False, "Back-drivability"),
    "monitor_push": ("Contact force the monitor needs, least sensitive direction", "N", False, "Safe stop"),
    "monitor_moment": ("Twist the monitor needs, least sensitive direction", "N·m", False, "Safe stop"),
    "contact": ("Transient contact force (free hand)", "N", False, "Safe stop"),
    "clamp_peak": ("Peak force on a trapped hand, monitored stop", "N", False, "Safe stop"),
    "clamp_left": ("Force left on the trapped hand after the stop", "N", False, "Safe stop"),
    "drive_mass": ("Drive mass", "kg", False, "Weight and feel"),
    "tip_mass": ("Tip mass felt, vertical", "kg", False, "Weight and feel"),
    "give": ("Tip give, vertical", "mm/N", False, "Weight and feel"),
}


# ---- the spec -----------------------------------------------------------------------------------------------------------------
def load_spec(path) -> dict:
    path = Path(path)
    spec = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    if "designs" in spec:
        if isinstance(spec.get("architectures"), list):
            raise ValueError(f"{path}: `designs` or `architectures`, not both")
        spec["architectures"] = spec.pop("designs")
    custom = isinstance(spec.get("architectures"), list)
    for k in ("robot", "motors"):
        if k not in spec and not (k == "motors" and custom):
            raise ValueError(f"{path}: `{k}` is missing")
    for k, v in DEFAULTS.items():
        if isinstance(v, dict):
            spec[k] = {**v, **(spec.get(k) or {})}
        else:
            spec.setdefault(k, v)
    spec.setdefault("name", path.stem)
    spec.setdefault("architectures", {"split_sweep": True})
    spec["robot"] = str((path.parent / spec["robot"]).resolve()) if not Path(spec["robot"]).is_absolute() else spec["robot"]
    spec["_path"] = str(path.resolve())
    if "motors" in spec:
        m = spec["motors"]
        one = lambda x: x if isinstance(x, dict) and x and "motor" not in x and all(isinstance(k, str) and k[:1].isdigit() or k == "all" for k in x) else _motor(x)  # noqa: E731
        spec["motors"] = {"qdd": one(m.get("qdd")), "high": one(m.get("high"))}     # a motor, or {range: motor} joint by joint
    if custom and not spec["architectures"]:
        raise ValueError(f"{path}: no designs")
    return spec


JOINT_KEYS = ("motor", "name", "ratio", "gearbox", "rated", "peak", "motor_rated", "motor_peak", "mass", "rotor_inertia", "armature", "friction", "efficiency", "kp")


def _motor(v) -> dict:
    """A joint's drive: a library id, or {motor: id, ratio, gearbox, and values over the library's (JOINT_KEYS)}, or the values alone."""
    if isinstance(v, str):
        return {"motor": v}
    if not isinstance(v, dict):
        raise ValueError("a joint: a library id, or {motor: id, ratio: N, gearbox: id, rated: N m, ...}")
    bad = [k for k in v if k not in JOINT_KEYS]
    if bad:
        raise ValueError(f"a joint: unknown keys {bad} (known: {', '.join(JOINT_KEYS)})")
    if "motor" not in v and not ({"ratio", "rated"} <= set(v) and ({"rotor_inertia", "armature"} & set(v))):
        raise ValueError("a joint without a library motor needs ratio, rated and rotor_inertia (or armature)")
    for k, x in v.items():
        if k not in ("motor", "gearbox", "name") and (not isinstance(x, (int, float)) or not np.isfinite(x) or x < 0 or (k in ("ratio", "rated", "peak", "efficiency") and x <= 0)):
            raise ValueError(f"a joint: {k} must be a positive number")
    return dict(v)


def _ranges(key, n: int) -> list[int]:
    """'all', '3', '1-3', '1,2,5' (joints counted from 1) -> indices from 0."""
    k = str(key).strip().lower()
    if k == "all":
        return list(range(n))
    out = []
    for part in k.split(","):
        lo, _, hi = part.strip().partition("-")
        lo, hi = int(lo), int(hi or lo)
        if not 1 <= lo <= hi <= n:
            raise ValueError(f"joints {key!r}: from 1 to {n}")
        out += list(range(lo - 1, hi))
    return out


def design_joints(joints, n: int) -> list[dict]:
    """A design's joints: a list (one per joint) or {range: values}, ranges applied in order, a later one adding to (overriding) the joints it names."""
    if isinstance(joints, dict):
        per = [{} for _ in range(n)]
        for key, v in joints.items():
            v = {"motor": v} if isinstance(v, str) else dict(v or {})
            for i in _ranges(key, n):
                per[i] = {**per[i], **v}
        missing = [i + 1 for i, x in enumerate(per) if not x]
        if missing:
            raise ValueError(f"joints {missing} have no drive")
        return [_motor(x) for x in per]
    if not isinstance(joints, list) or len(joints) != n:
        raise ValueError(f"one entry per joint ({n}), or {{range: values}}")
    return [_motor(j) for j in joints]


def architectures(spec: dict, n: int) -> list[dict]:
    """[{name, label, joints: [{motor, ratio?, gearbox?, overrides} per joint], k}]: k = the first joints that are QDD (None for a design list)."""
    a = spec["architectures"]
    if isinstance(a, list):
        out, seen = [], set()
        for x in a:
            if not x.get("name") or x["name"] in seen:
                raise ValueError(f"design {x.get('name')!r}: a name, not used twice")
            seen.add(x["name"])
            try:
                joints = design_joints(x.get("joints"), n)
            except ValueError as e:
                raise ValueError(f"design {x['name']}: {e}") from None
            out.append({"name": x["name"], "label": x.get("label"), "joints": joints, "k": None})
        return out
    def per_joint(x):      # one motor for every joint, or {range: motor} (a QDD wrist of its own size, say)
        if isinstance(x, dict) and "motor" not in x:
            return design_joints(x, n)
        return [x] * n

    qs, hs = per_joint(spec["motors"]["qdd"]), per_joint(spec["motors"]["high"])
    keep = int(a.get("hybrid", n // 2))
    ks = list(range(n, -1, -1)) if a.get("split_sweep", True) else sorted({n, keep, 0}, reverse=True)
    out = []
    for k in ks:
        nm = "all_qdd" if k == n else "all_high" if k == 0 else f"hybrid_{k}"
        out.append({"name": nm, "label": None, "joints": [*qs[:k], *hs[k:]], "k": k})
    return out


def roles(spec: dict, names: list[str], n: int) -> dict:
    """The designs the report compares (`shown`), the `reference` they are measured against, and `between` (from, design, to) or None."""
    a = spec["architectures"]
    split = isinstance(a, dict)
    b = spec.get("between") or spec.get("verdict")
    if b:
        trio = (b.get("from", b.get("qdd")), b.get("design", b.get("hybrid")), b.get("to", b.get("high")))
    elif split:
        trio = ("all_qdd", f"hybrid_{int(a.get('hybrid', n // 2))}", "all_high")
    else:
        trio = None
    if trio and not all(t in names for t in trio):
        raise ValueError(f"between: {[t for t in trio if t not in names]} are not designs of the study")
    shown = [t for t in trio if t in names] if split else list(names)
    ref = spec.get("reference") or (trio[0] if trio else shown[0])
    if ref not in names:
        raise ValueError(f"reference: no design {ref!r}")
    if ref not in shown:
        shown.insert(0, ref)
    return {"shown": shown, "reference": ref, "between": trio}


def main_names(spec: dict, n: int):
    """(from, design, to) of the `between` analysis, or None."""
    a = spec["architectures"]
    names = [x["name"] for x in a] if isinstance(a, list) else ["all_qdd", *[f"hybrid_{k}" for k in range(1, n)], "all_high"]
    return roles(spec, names, n)["between"]


# ---- running -------------------------------------------------------------------------------------------------------------------
def _app(spec: dict):
    from robotnode.config import load
    from robotnode.link import Bus

    from worldstudio.app import WorldApp

    app = WorldApp(load(spec["robot"]), None, bus=Bus(), log=lambda *a: None)
    return app


def joint_values(j: dict) -> dict:
    """One joint's drive values: the library preset of its motor (at its ratio or gearbox), the design's own values over it. Output-side
    torques and inertia: rated/peak = motor_rated/motor_peak x ratio x efficiency, armature = rotor_inertia x ratio^2."""
    from robotnode.actuator_library import PEAK_ERROR_RAD, preset

    if j.get("motor"):
        p = dict(preset(j["motor"], ratio=j.get("ratio"), gearbox=j.get("gearbox")))
    else:
        p = {"motor": None, "name": "custom", "kind": "custom", "ratio": float(j["ratio"]), "efficiency": 0.9, "friction": 0.0, "armature": None,
             "rated_torque": float(j["rated"]), "peak_torque": float(j.get("peak", j["rated"])), "mass": None, "kp": None, "rotor_inertia": None}
    N = float(p["ratio"])
    eff = float(j.get("efficiency", p["efficiency"]))
    p["efficiency"] = eff
    if "rotor_inertia" in j:
        p["rotor_inertia"] = float(j["rotor_inertia"])
        p["armature"] = float(j["rotor_inertia"]) * N * N
    if "armature" in j:
        p["armature"] = float(j["armature"])
    for out_key, motor_key, key in (("rated_torque", "motor_rated", "rated"), ("peak_torque", "motor_peak", "peak")):
        if motor_key in j:
            p[out_key] = float(j[motor_key]) * N * eff
        if key in j:
            p[out_key] = float(j[key])
    if "rated" in j and "peak" not in j and "motor_peak" not in j and not j.get("motor"):
        p["peak_torque"] = p["rated_torque"]
    for key in ("mass", "friction"):
        if key in j:
            p[key] = float(j[key])
    if "kp" in j:
        p["kp"] = float(j["kp"])
    elif p.get("kp") is None or any(k in j for k in ("peak", "motor_peak")):
        p["kp"] = p["peak_torque"] / PEAK_ERROR_RAD
    p["overrides"] = sorted(k for k in j if k not in ("motor", "ratio", "gearbox", "name"))
    return p


def _arrays(arch: dict, cond: dict, baseline_kg) -> dict:
    P = [joint_values(j) for j in arch["joints"]]
    rated, peak = [p["rated_torque"] for p in P], [p["peak_torque"] for p in P]
    if cond.get("rated_joints"):        # a condition `ratings: <design>`: that design's torques on every design (resolve_conditions)
        rated, peak = list(cond["rated_joints"]), list(cond["peak_joints"])
    elif cond.get("rated"):
        rated = [float(cond["rated"])] * len(P)
        peak = [float(cond.get("peak", cond["rated"]))] * len(P)
    return {"P": P, "rated": rated, "peak": peak, "jref": [p["armature"] for p in P], "friction": [p["friction"] for p in P], "ratio": [p["ratio"] for p in P],
            "efficiency": [p["efficiency"] for p in P], "kp": [p["kp"] for p in P], "mass": [p["mass"] if p.get("mass") is not None else baseline_kg for p in P]}


def resolve_conditions(spec: dict, archs: list[dict]) -> None:
    """A condition `ratings: <design>` gives every design that design's rated and peak torque, joint by joint (the arm's own torque budget: only the
    gearing, friction, inertia and mass then differ)."""
    for c in spec["conditions"]:
        if c.get("ratings"):
            a = next((x for x in archs if x["name"] == c["ratings"]), None)
            if a is None:
                raise ValueError(f"condition {c['name']}: ratings of {c['ratings']!r}, not a design of the study")
            P = [joint_values(j) for j in a["joints"]]
            c["rated_joints"] = [float(p["rated_torque"]) for p in P]
            c["peak_joints"] = [float(p["peak_torque"]) for p in P]


def _baseline(spec: dict, archs: list[dict]):
    """What the URDF's own drives weigh, kg per joint: a number, a list (one per joint), `lightest` of the motors used, or {arch: name}: that architecture's drives (the arm the URDF is of)."""
    b = spec["urdf_baseline"]
    if isinstance(b, dict) and "arch" in b:
        a = next((x for x in archs if x["name"] == b["arch"]), None)
        if a is None:
            raise ValueError(f"urdf_baseline: no architecture {b['arch']!r}")
        return [float(joint_values(j)["mass"] or 0.0) for j in a["joints"]]
    if isinstance(b, (list, tuple)):            # kg per joint, as the robot's actuator file says (urdf_drive_mass)
        n = len(archs[0]["joints"])
        if len(b) != n:
            raise ValueError(f"urdf_baseline: {n} masses, one per joint")
        return [float(x) for x in b]
    if b != "lightest":
        return float(b)
    n = len(archs[0]["joints"])
    out = []
    for i in range(n):
        ms = [joint_values(a["joints"][i]).get("mass") for a in archs]
        ms = [m for m in ms if m is not None]
        out.append(float(min(ms)) if ms else 0.0)
    return out if len(set(out)) > 1 else out[0]


def _base_list(baseline, n: int) -> list[float]:
    return [float(x) for x in baseline] if isinstance(baseline, list) else [float(baseline)] * n


def run_one(app, spec: dict, arch: dict, cond: dict, baseline, extra: dict | None = None) -> dict:
    """One architecture under one condition: the sweep (z, with the dynamic payload) and the back-drive map with the torque monitor."""
    n = len(arch["joints"])
    A = _arrays(arch, cond, baseline if not isinstance(baseline, list) else 0.0)
    pz, mon, accel = spec["poses"], spec["monitor"], float(spec["dynamic"]["accel"])
    masses = {"drive_mass": A["mass"], "urdf_drive_mass": _base_list(baseline, n)}
    pose_args = {"samples": int(pz["samples"]), "seed": int(pz["seed"]), "even": bool(pz["even"]), "ranges": pz.get("ranges")}
    sw = app.action("drive_sweep", {**pose_args, **masses, "dirs": ["x", "y", "z"], "forces": spec["forces"], "accels": [accel] + ([0.0] if accel else []), "rated": A["rated"], "peak": A["peak"],
                                    "friction": A["friction"], "jref": A["jref"], "stiffness": A["kp"]})
    drag, det = float(spec["motor_drag"]), {"noise": mon["noise"], "sigma": mon["sigma"], "unc": mon["unc"]}
    if extra:
        drag, det = float(extra.get("motor_drag", drag)), {**det, **{k: extra[k] for k in ("noise", "sigma", "unc") if k in extra}}
    bd = app.action("drive_backdrive", {**pose_args, **masses, "n": 600, "jref": A["jref"], "friction": A["friction"], "ratio": A["ratio"], "efficiency": A["efficiency"],
                                        "rotor_drag": drag, "detect": det, "speed": mon["speed"], "contact": spec.get("contact"), "samples": int(pz["samples"]) // 2,
                                        "clamp": spec.get("clamp") or DEFAULTS["clamp"], "peak": A["peak"]})
    z = next(s for s in sw["summary"] if s["dir"] == "z")
    dyn = z["dyn"][f"{accel:g}"]
    kz = sw["dirs"].index("z")
    by_pose = {"reach": [r["reach"] for r in sw["rows"]], "z": [r["z"] for r in sw["rows"]],     # the payload pose by pose, for the payload over reach
               "peak": [r["dirs"][kz]["dyn"][f"{accel:g}"][1] for r in sw["rows"]], "rated": [r["dirs"][kz]["dyn"][f"{accel:g}"][0] for r in sw["rows"]],
               # standing still (0 m/s²): the Load test scan's payload, at the same poses
               **({"peak0": [r["dirs"][kz]["dyn"]["0"][1] for r in sw["rows"]], "rated0": [r["dirs"][kz]["dyn"]["0"][0] for r in sw["rows"]]} if accel else {})}
    pp = bd["poses"]
    cl = pp.get("clamp") or {}
    m = {"hold_rated": z["cap_rated"]["median"], "hold_peak": z["cap_peak"]["median"], "hold_rated_p10": z["cap_rated"]["p10"], "payload_rated": dyn["rated"]["median"],
         "payload_peak": dyn["peak"]["median"], "payload_rating": dyn["peak"]["p10"], "payload_rated_p10": dyn["rated"]["p10"], "push_easiest": pp["force"]["easiest"]["median"], "push_hardest": pp["force"]["hardest"]["median"],
         "moment_easiest": pp["moment"]["easiest"]["median"], "moment_hardest": pp["moment"]["hardest"]["median"], "monitor_push": pp["detect"]["force"]["hardest"]["median"],
         "monitor_push_easiest": pp["detect"]["force"]["easiest"]["median"],
         "monitor_moment": pp["detect"]["moment"]["hardest"]["median"], "contact": pp["impact"]["median"]["median"], "contact_worst": pp["impact"]["max"]["median"],
         "clamp_peak": (cl.get("peak") or {}).get("median"), "clamp_left": (cl.get("residual") or {}).get("median"), "clamp_unseen": cl.get("undetected"),
         "drive_mass": float(sum(A["mass"])), "drive_mass_vs_urdf": float(sum(A["mass"]) - sum(_base_list(baseline, n))), "tip_mass": z["mass"]["median"], "give": z["give_mm_per_n"]["median"],
         "rotor_share": z["rotor_share"]["median"]}
    q = lambda x: [x["p10"], x["p90"]] if x and x.get("n") else None  # noqa: E731
    spread = {"hold_rated": q(z["cap_rated"]), "payload_rated": q(dyn["rated"]), "payload_peak": q(dyn["peak"]), "push_easiest": q(pp["force"]["easiest"]), "push_hardest": q(pp["force"]["hardest"]),
              "moment_hardest": q(pp["moment"]["hardest"]), "monitor_push": q(pp["detect"]["force"]["hardest"]), "monitor_moment": q(pp["detect"]["moment"]["hardest"]),
              "contact": q(pp["impact"]["median"]), "clamp_peak": q(cl.get("peak")), "clamp_left": q(cl.get("residual")), "tip_mass": q(z["mass"]), "give": q(z["give_mm_per_n"])}
    return {"arch": arch["name"], "k": arch["k"], "condition": cond["name"], "metrics": m, "spread": spread, "payload_by_pose": by_pose, "clamp": {"before_stop": cl.get("before_stop"), "f_drive": (cl.get("f_drive") or {}).get("median"),
                                                                                                                   "f_detect": (cl.get("f_detect") or {}).get("median")},
            "joints": [{"motor": j.get("motor") or j.get("name") or "custom", "overrides": A["P"][i]["overrides"], "ratio": A["ratio"][i], "rated": A["rated"][i], "peak": A["peak"][i], "armature": A["jref"][i], "friction": A["friction"][i],
                        "efficiency": A["efficiency"][i], "drive_mass": A["mass"][i], "breakaway_torque": bd["breakaway_torque"][i]} for i, j in enumerate(arch["joints"])],
            "levels": sw["levels"], "forces": spec["forces"], "poses": sw["poses"], "colliding": sw.get("colliding"),
            "planes": bd["planes"], "map": {"force": _slim(bd["force"]), "moment": _slim(bd["moment"]), "detect": {k: _slim(v) for k, v in bd["detect"].items() if k in ("force", "moment")},
                                            "mass": bd.get("mass"), "impact": bd.get("impact"), "joints": bd["joints"], "pos": bd["pos"]}}


def _slim(side: dict) -> dict:
    return {k: v for k, v in side.items() if k in ("easiest", "hardest", "median", "anisotropy", "by_joint", "locked", "above")}


def retention(m_q: float, m_h: float, m_hi: float) -> float | None:
    """Where the hybrid sits between all-QDD (0) and all-high-ratio (1) on a metric: (hybrid - qdd) / (high - qdd); None when the two ends do not differ."""
    d = m_hi - m_q
    return None if abs(d) < 1e-9 * max(1.0, abs(m_q), abs(m_hi)) else float((m_h - m_q) / d)


def verdict(spec: dict, res: dict, cond: str, n: int) -> dict:
    """For the hybrid the study names: the share of the payload gain it keeps and the share of each cost it pays, against the criteria."""
    trio = main_names(spec, n)
    if not trio:
        return {}
    q, h, hi = trio
    by = {r["arch"]: r["metrics"] for r in res["runs"] if r["condition"] == cond}
    if not all(x in by for x in (q, h, hi)):
        return {}
    crit = spec["criteria"]
    rows = {}
    for key, (label, unit, up, group) in METRICS.items():
        key2 = {"hold_rated": "hold_rated", "payload_rated": "payload_rated", "payload_peak": "payload_peak"}.get(key, key)
        r = retention(by[q][key2], by[h][key2], by[hi][key2])
        rows[key] = {"label": label, "unit": unit, "group": group, "qdd": by[q][key2], "hybrid": by[h][key2], "high": by[hi][key2], "share": r, "better_is_up": up}
    pay = [rows[k]["share"] for k in ("hold_rated", "payload_rated") if rows[k]["share"] is not None]
    cost = {g: [rows[k]["share"] for k, v in METRICS.items() if v[3] == g and k in rows and rows[k]["share"] is not None and not v[2]] for g in ("Back-drivability", "Safe stop")}
    kept = float(np.mean(pay)) if pay else None
    paid = {g: (float(np.max(v)) if v else None) for g, v in cost.items()}
    out = {"condition": cond, "hybrid": h, "rows": rows, "payload_kept": kept, "cost_paid_worst": paid, "criteria": crit}
    out["push_cost"] = rows["push_easiest"]["share"]
    out["good_for_pushes"] = bool(kept is not None and kept >= crit["payload_kept"] and (rows["push_easiest"]["share"] or 0) <= crit["cost_paid"] and (rows["monitor_push"]["share"] or 0) <= crit["cost_paid"])
    out["good_for_orientation"] = bool(kept is not None and kept >= crit["payload_kept"] and (rows["moment_hardest"]["share"] or 0) <= crit["cost_paid"] and (rows["monitor_moment"]["share"] or 0) <= crit["cost_paid"])
    return out


def _close(a, b) -> bool:
    return abs(a - b) <= 1e-6 * max(1.0, abs(a), abs(b))


def _tie(a, b, rel=0.01) -> bool:
    """Within 1 %: no better or worse (the medians are over sampled poses)."""
    return abs(a - b) <= rel * max(abs(a), abs(b)) + 1e-9


def compare(res: dict, cond: str) -> dict:
    """Every design the report shows against the reference, under one condition: per metric the values, the best designs and the change from the
    reference; the designs no other beats on all three questions (payload, twist by hand, the monitor's push); per design what is better and worse."""
    R = res["roles"]
    by = {r["arch"]: r["metrics"] for r in res["runs"] if r["condition"] == cond}
    shown = [a for a in R["shown"] if a in by]
    ref = R["reference"]
    if ref not in by:
        return {}
    rows = {}
    for key, (label, unit, up, group) in METRICS.items():
        vals = {a: by[a].get(key) for a in shown}
        ok = {a: v for a, v in vals.items() if v is not None and np.isfinite(v)}
        best = []
        if ok and not all(_tie(v, next(iter(ok.values()))) for v in ok.values()):
            b = max(ok.values()) if up else min(ok.values())
            best = [a for a, v in ok.items() if _tie(v, b)]
        r0 = vals.get(ref)
        rel = {a: (None if v is None or r0 is None or abs(r0) < 1e-12 else float((v - r0) / abs(r0))) for a, v in vals.items()}
        rows[key] = {"label": label, "unit": unit, "group": group, "better_is_up": up, "values": vals, "best": best, "vs_ref": rel}

    def better(a, b, key):           # a at least as good as b on key
        up = METRICS[key][2]
        x, y = by[a][key], by[b][key]
        return _tie(x, y) or (x > y if up else x < y)

    pareto, beaten = [], {}
    for a in shown:
        by_whom = [b for b in shown if b != a and all(better(b, a, k) for k in HEADLINE) and not all(_tie(by[a][k], by[b][k]) for k in HEADLINE)]
        if by_whom:
            beaten[a] = by_whom
        else:
            pareto.append(a)
    vs = {}
    for a in shown:
        if a == ref:
            continue
        g, c = [], []
        for key, r in rows.items():
            x = r["vs_ref"].get(a)
            if x is None or abs(x) < 0.02 or key in ("payload_peak", "payload_rated") and _close(by[a][key], by[a]["payload_rating"]) and key != "payload_rating":
                continue
            (g if (x > 0) == r["better_is_up"] else c).append({"key": key, "rel": x})
        vs[a] = {"better": g, "worse": c}
    return {"condition": cond, "reference": ref, "designs": shown, "rows": rows, "pareto": pareto, "beaten": beaten, "vs_ref": vs}


def verify_designs(app, spec: dict, archs: list[dict], shown: list[str], baseline, log=print) -> dict:
    """The physics checks of robotnode/drive_verify.py for every design the report shows, under every condition, at a few poses."""
    try:
        import mujoco  # noqa: F401

        from robotnode import drive_verify
    except ImportError as e:
        return {"skipped": f"MuJoCo is not installed ({e})"}
    from robotnode.control.kinematics import Kinematics
    from robotnode.drive_mass import derived_urdf, mass_delta

    v = spec["verify"]
    cfg = app.cur.cfg
    joints, n = list(cfg.robot.joints), len(cfg.robot.joints)
    src = cfg.robot.source_urdf or cfg.robot.urdf
    kin0 = Kinematics(src, joints, cfg.robot.tip)
    Q = _verify_poses(app, spec, archs, shown, baseline, kin0, int(v["poses"]), int(v.get("seed", 7)))
    mon = spec["monitor"]
    out = {"poses": Q.tolist(), "dirs": list(v["dirs"]), "runs": [], "tolerance": dict(drive_verify.TOL)}
    for cond in spec["conditions"]:
        for a in [x for x in archs if x["name"] in shown]:
            log(f"[{cond['name']}] physics checks: {a['name']} …")
            A = _arrays(a, cond, baseline if not isinstance(baseline, list) else 0.0)
            delta = mass_delta({"drive_mass": A["mass"], "urdf_drive_mass": _base_list(baseline, n)}, n)
            urdf = src if delta is None else derived_urdf(src, joints, delta)
            kin = Kinematics(urdf, joints, cfg.robot.tip)
            d = {"jref": A["jref"], "friction": A["friction"], "ratio": A["ratio"], "efficiency": A["efficiency"], "rated": A["rated"], "peak": A["peak"]}
            r = drive_verify.verify(kin, urdf, joints, d, Q, accel=float(spec["dynamic"]["accel"]), detect={k: mon[k] for k in ("noise", "sigma", "unc")},
                                    rotor_drag=float(spec["motor_drag"]), contact=spec.get("contact"), speed=float(mon["speed"]), dirs=tuple(v["dirs"]),
                                    clamp=spec.get("clamp") or DEFAULTS["clamp"])
            out["runs"].append({"condition": cond["name"], "arch": a["name"], **r})
            out["mujoco"] = r["mujoco"]
    return out


def compare_designs(app, data: dict) -> dict:
    """The studio action drive_compare (the Drive study card's "Compare designs"): any designs on the robot the studio shows, run as the study runs
    them, with the comparison, the physics checks if asked and the report's markdown. data: designs [{name, label, joints: {range: {motor, ...}}}],
    reference, condition {name, rated?}, between?, poses {samples, seed, even, ranges}, dynamic {accel}, monitor {...}, contact {k, m}, motor_drag,
    urdf_baseline, verify {poses}."""
    n = len(app.cur.cfg.robot.joints)
    designs = data.get("designs") or []
    if not 1 <= len(designs) <= 8:
        raise ValueError("one to eight designs")
    spec = {k: (dict(v) if isinstance(v, dict) else list(v) if isinstance(v, list) else v) for k, v in DEFAULTS.items()}
    for k in ("poses", "dynamic", "monitor", "contact", "clamp", "verify"):
        spec[k].update({kk: vv for kk, vv in (data.get(k) or {}).items() if vv is not None})
    for k in ("motor_drag", "urdf_baseline", "criteria"):
        if data.get(k) is not None:
            spec[k] = data[k]
    spec["poses"]["samples"] = int(min(max(int(spec["poses"]["samples"]), 20), 1000))
    spec["verify"]["poses"] = int(min(max(int(spec["verify"].get("poses", 0)), 0), 4))
    cond = dict(data.get("condition") or {"name": "own"})
    cond.setdefault("name", "same_rated" if cond.get("rated") else "own")
    spec.update(name=str(data.get("name") or "designs"), architectures=designs, conditions=[cond], reference=data.get("reference"), robot=str(getattr(app.cur.cfg, "path", "") or ""), _path="")
    if data.get("between"):
        spec["between"] = data["between"]
    archs = architectures(spec, n)
    resolve_conditions(spec, archs)
    R = roles(spec, [a["name"] for a in archs], n)
    baseline = _baseline(spec, archs)
    res = {"schema": SCHEMA, "spec": {k: v for k, v in spec.items() if not k.startswith("_")}, "joints": list(app.cur.cfg.robot.joints), "baseline_kg": baseline,
           "runs": [run_one(app, spec, a, cond, baseline) for a in archs], "roles": R, "labels": labels_of(spec, archs), "manifest": manifest(spec)}
    if spec["verify"]["poses"] > 0:
        res["verification"] = verify_designs(app, spec, archs, R["shown"], baseline, log=lambda *a: None)
    c = cond["name"]
    res["verdicts"] = {c: verdict(spec, res, c, n)}
    res["compare"] = {c: compare(res, c)}
    ver = res.get("verification") or {}
    return {"compare": res["compare"][c], "verdict": res["verdicts"][c], "labels": res["labels"], "roles": R, "condition": cond,
            "verification": ({"skipped": ver["skipped"]} if ver.get("skipped") else {"checks": _verify_summary(ver), "mujoco": ver.get("mujoco"), "poses": len(ver.get("poses", [])),
                                                                                    "rows": [{"arch": r["arch"], **{k: x[k] for k in ("check", "pose", "model", "independent", "rel", "ok")}}
                                                                                             for r in ver["runs"] for x in r["rows"]],
                                                                                    "traces": [{"arch": r["arch"], **r["clamp_traces"][0]} for r in ver["runs"] if r.get("clamp_traces")]} if ver else None),
            "designs": [{"name": r["arch"], "joints": r["joints"], "metrics": r["metrics"], "spread": r.get("spread"), "clamp": r.get("clamp"), "reach": reach_bins(r.get("payload_by_pose"))} for r in res["runs"]],
            "methods": [{"check": k, "metric": name, "equation": eq, "simulation": sim} for k, name, eq, sim in METHODS], "check_of": CHECK_OF,
            "markdown": report_md(res, {}), "spec": res["spec"]}


def _verify_poses(app, spec, archs, shown, baseline, kin0, k: int, seed: int) -> np.ndarray:
    """k poses of the study's own sample for the physics checks, where the reference design holds a push and carries a payload (a check of 0 against 0
    proves little); poses it cannot carry anything at only if there are not enough of the others."""
    from robotnode.drive_arch import direction, dyn_payload, push_capacity

    pz = spec["poses"]
    Q = np.asarray(app.loadtest.scan(app.cur.name, int(pz["samples"]), int(pz["seed"]), pz.get("ranges"), bool(pz["even"]))["q"], float)
    order = np.random.default_rng(seed).permutation(len(Q))
    ref = next(a for a in archs if a["name"] == (spec.get("reference") or shown[0]))
    A = _arrays(ref, spec["conditions"][0], baseline if not isinstance(baseline, list) else 0.0)
    lim, u, n = np.asarray(A["rated"], float), direction("z"), Q.shape[1]
    good, rest = [], []
    for i in order:
        q = Q[i]
        g = kin0.inverse_dynamics(q, np.zeros(n), np.zeros(n))
        a = kin0.jacobian(q)[:3].T @ u
        ok = min(push_capacity(g, a, lim, 1.0), push_capacity(g, a, lim, -1.0)) > 0 and dyn_payload(kin0, q, A["jref"], u, float(spec["dynamic"]["accel"]), lim, g) > 0
        (good if ok else rest).append(q)
        if len(good) >= k:
            break
    return np.array((good + rest)[:k])


def labels_of(spec: dict, archs: list[dict]) -> dict:
    return {a["name"]: a.get("label") or arch_label(a["name"], a["k"]) for a in archs}


def run(spec_path, out_dir=None, quiet: bool = False) -> Path:
    spec = load_spec(spec_path)
    app = _app(spec)
    n = len(app.cur.cfg.robot.joints)
    archs = architectures(spec, n)
    resolve_conditions(spec, archs)
    R = roles(spec, [a["name"] for a in archs], n)
    baseline = _baseline(spec, archs)
    out = Path(out_dir) if out_dir else Path(spec["_path"]).parent / "reports" / spec["name"]
    (out / "figures").mkdir(parents=True, exist_ok=True)
    log = (lambda *a: None) if quiet else (lambda *a: print(*a, flush=True))
    res = {"schema": SCHEMA, "spec": {k: v for k, v in spec.items() if not k.startswith("_")}, "joints": list(app.cur.cfg.robot.joints), "baseline_kg": baseline, "runs": [],
           "roles": R, "labels": labels_of(spec, archs), "manifest": manifest(spec)}
    for cond in spec["conditions"]:
        for a in archs:
            log(f"[{cond['name']}] {a['name']} …")
            res["runs"].append(run_one(app, spec, a, cond, baseline))
    mains = [a for a in archs if a["name"] in R["shown"]]
    if spec.get("ratio_sweep"):
        rs = spec["ratio_sweep"]
        log("ratio sweep …")
        base = next(a for a in archs if a["name"] == R["reference"])
        cond0 = spec["conditions"][0]
        A = _arrays(base, cond0, baseline if not isinstance(baseline, list) else 0.0)
        joints = list(range(n)) if rs.get("joints", "all") == "all" else [int(j) for j in rs["joints"]]
        pz, mon = spec["poses"], spec["monitor"]
        r = app.action("drive_ratio_sweep", {"motor": rs["motor"], "ratios": rs["ratios"], "joints": joints, "samples": min(120, int(pz["samples"])), "seed": int(pz["seed"]), "even": bool(pz["even"]),
                                              "accel": spec["dynamic"]["accel"], "rotor_drag": spec["motor_drag"], "noise": mon["noise"], "sigma": mon["sigma"], "unc": mon["unc"],
                                              "jref": A["jref"], "friction": A["friction"], "ratio": A["ratio"], "efficiency": A["efficiency"], "rated": A["rated"], "peak": A["peak"],
                                              "drive_mass": A["mass"], "urdf_drive_mass": _base_list(baseline, n)})
        res["ratio_sweep"] = r
    if spec.get("sensitivity"):
        res["sensitivity"] = []
        sens = spec["sensitivity"]
        cond0 = spec["conditions"][0]
        for key in ("motor_drag", "noise"):
            for v in sens.get(key, []):
                log(f"sensitivity {key} = {v} …")
                for a in mains:
                    x = run_one(app, spec, a, cond0, baseline, extra={key: v})
                    res["sensitivity"].append({"param": key, "value": v, "arch": a["name"], "metrics": {k: x["metrics"][k] for k in ("push_easiest", "moment_hardest", "monitor_push", "monitor_moment", "clamp_left")}})
        if sens.get("high_mass") and spec.get("motors"):     # the high-ratio drive's mass (kg), every other value kept: does a lighter drive carry more?
            hm = spec["motors"]["high"]
            high = set(hm.values()) if isinstance(hm, dict) and "motor" not in hm else {hm.get("motor") if isinstance(hm, dict) else hm}
            condm = next((c for c in spec["conditions"] if c.get("rated_joints") or c.get("rated")), cond0)    # at equal torque: mass is then what differs
            for v in sens["high_mass"]:
                log(f"sensitivity high_mass = {v} …")
                # a drive lighter than the URDF's own (baseline) cannot be taken off its link: the row then takes the URDF to hold min(baseline, v) on
                # every joint, for every design in it (the reference too), so the row compares like with like
                bl = [min(b, float(v)) for b in _base_list(baseline, n)]
                for a in mains:
                    b = {**a, "joints": [{**j, "mass": float(v)} if j.get("motor") in high else j for j in a["joints"]]}
                    x = run_one(app, spec, b, condm, bl)
                    res["sensitivity"].append({"param": "high_mass", "value": v, "arch": a["name"], "condition": condm["name"], "drive_mass": x["metrics"]["drive_mass"],
                                               "metrics": {k: x["metrics"][k] for k in ("payload_rating", "payload_peak")}})
    if int(spec["verify"].get("poses", 0)) > 0:
        res["verification"] = verify_designs(app, spec, archs, R["shown"], baseline, log)
    res["verdicts"] = {c["name"]: verdict(spec, res, c["name"], n) for c in spec["conditions"]}
    res["compare"] = {c["name"]: compare(res, c["name"]) for c in spec["conditions"]}
    (out / "results.json").write_text(json.dumps(res, indent=1, default=_json), encoding="utf-8")
    (out / "spec.yaml").write_text(Path(spec["_path"]).read_text(encoding="utf-8"), encoding="utf-8")
    render(out, quiet=quiet)
    return out


def _json(o):
    if isinstance(o, (np.floating, np.integer)):
        return o.item()
    if isinstance(o, np.ndarray):
        return o.tolist()
    raise TypeError(type(o))


def manifest(spec: dict) -> dict:
    root = Path(__file__).resolve().parents[3]

    def git(*a):
        try:
            return subprocess.run(["git", "-C", str(root), *a], capture_output=True, text=True, timeout=10).stdout.strip()
        except Exception:  # noqa: BLE001
            return ""

    from robotnode import actuator_library

    lib = Path(actuator_library.__file__).with_name("actuator_library.yaml")
    sha = lambda p: hashlib.sha256(Path(p).read_bytes()).hexdigest()[:12] if p and Path(p).is_file() else ""  # noqa: E731
    import pinocchio

    return {"date": datetime.now(timezone.utc).isoformat(timespec="seconds"), "git": git("rev-parse", "--short", "HEAD"), "git_dirty": bool(git("status", "--porcelain", "--", "robotnode/src", "worldstudio/src")),
            "library_sha": sha(lib), "spec_sha": sha(spec["_path"]), "robot_sha": sha(spec["robot"]), "python": platform.python_version(), "numpy": np.__version__,
            "pinocchio": getattr(pinocchio, "__version__", ""), "schema": SCHEMA}


# ---- the report and the figures ------------------------------------------------------------------------------------------------
def render(out_dir, quiet: bool = False) -> None:
    out = Path(out_dir)
    res = json.loads((out / "results.json").read_text(encoding="utf-8"))
    n = len(res["joints"])
    spec = res["spec"]
    spec.setdefault("verify", DEFAULTS["verify"])
    if "roles" not in res:     # a results.json from before the design lists
        res["roles"] = roles(spec, list(dict.fromkeys(r["arch"] for r in res["runs"])), n)
    res.setdefault("labels", {r["arch"]: arch_label(r["arch"], r["k"]) for r in res["runs"]})
    res["verdicts"] = {c["name"]: verdict(spec, res, c["name"], n) for c in spec["conditions"]}     # from the runs, with this version's labels
    res["compare"] = {c["name"]: compare(res, c["name"]) for c in spec["conditions"]}
    (out / "results.json").write_text(json.dumps(res, indent=1, default=_json), encoding="utf-8")     # the derived parts as this version computes them
    (out / "figures").mkdir(exist_ok=True)
    figs = {}
    try:
        from worldstudio import study_plots

        figs = study_plots.draw_all(res, out / "figures")
    except ImportError as e:     # no matplotlib: the report without the figures
        if not quiet:
            print("no figures:", e)
    (out / "report.md").write_text(report_md(res, figs), encoding="utf-8")
    if not quiet:
        print(f"wrote {out / 'report.md'} ({len(figs)} figures), {out / 'results.json'}")


def _f(x, d=3):
    return "–" if x is None or (isinstance(x, float) and not np.isfinite(x)) else f"{x:.{d}g}"


def _bl(b) -> str:
    return " / ".join(f"{x:.3g}" for x in b) + " kg" if isinstance(b, list) else f"{b:.3g} kg"


def _pct(x):
    return "–" if x is None else f"{100 * x:.0f} %"


def _names() -> dict:
    try:
        from robotnode.actuator_library import catalog

        return {m["id"]: m["name"] for m in catalog()}
    except Exception:  # noqa: BLE001
        return {}


ARCH_LABEL = {"all_qdd": "All QDD", "all_high": "All high-ratio"}


def arch_label(name: str, k=None) -> str:
    if name in ARCH_LABEL:
        return ARCH_LABEL[name]
    if name.startswith("hybrid_") and k is not None:
        return f"Hybrid, {k} QDD joints"
    return name.replace("_", " ").capitalize()


def place(qdd, hyb, high, up: bool) -> str:
    """Where the hybrid sits, in words: the share of the way from all-QDD to all-high-ratio, or 'best / worst of the three' when it is outside the two."""
    vals = [qdd, hyb, high]
    if any(v is None for v in vals):
        return "–"
    tol = 1e-6 * max(1.0, *map(abs, vals))
    better = (lambda a, b: a > b + tol) if up else (lambda a, b: a < b - tol)
    if better(hyb, qdd) and better(hyb, high):
        return "best of the three"
    if better(qdd, hyb) and better(high, hyb):
        return "worst of the three"
    r = retention(qdd, hyb, high)
    return "same for all" if r is None else _pct(min(1.0, max(0.0, r)))


# each metric: how it is computed (robotnode/drive_arch.py, the equation) and how drive_verify.py finds it again (the simulation); keyed by the check
METHODS = [
    ("model", "Arm model", "M(q) + diag(J_m N²), g(q), J(q): Pinocchio (CRBA, RNEA)", "MuJoCo compiled from the same URDF with the drives' masses: mj_mulM, qfrc_bias, mj_jac"),
    ("static hold", "Static push held", "F_hold = max F such that ∣g_i − F a_i∣ ≤ τ_rated,i for every joint i, a = J_vᵀ u, the worse of ±u",
     "a PID servo clipped at τ_rated holds the pose while the push is ramped in; bisection on F"),
    ("payload", "Payload", "m_max = max m such that ∣M q̈ + g + m J_vᵀ(a u + g ẑ)∣ ≤ τ_lim (peak or continuous), with J_v q̈ = a u first, then J_ω q̈ = 0",
     "a point-mass body on the tip; bisection on MuJoCo's inverse dynamics (mj_inverse)"),
    ("payload accel", "(payload, consistency)", "a, the tip acceleration asked for", "MuJoCo's forward dynamics with that torque and that mass: the tip acceleration it gives"),
    ("back-drive push", "Push that moves the arm", "F_bd(u) = min_i B_i / ∣a_i∣, B_i = (τ_f,i + N_i τ_drag) / η_i",
     "drives off, the arm's weight carried, B_i as joint dry friction (noslip); bisection on the push that sets a joint moving"),
    ("back-drive twist", "Twist that moves the arm", "T_bd(u) = min_i B_i / ∣(J_ωᵀ u)_i∣", "the same with a moment on the tool"),
    ("monitor", "Force / twist the monitor needs", "θ_i = σ N_i n + unc (B_i + (1 − η_i) ∣g_i∣);  F_det(u) = min_i θ_i / ∣a_i∣;  least sensitive direction: max over u",
     "that force applied at the tip in MuJoCo (mj_applyFT): max_i ∣τ_i∣ / θ_i must be 1"),
    ("tip mass", "Tip mass felt", "m_u = 1 / (uᵀ J_v M⁻¹ J_vᵀ u)", "a 1 ms force impulse on the tip at rest: m = F Δt / (u · v)"),
    ("contact", "Transient contact force", "F = v √(k μ), μ = (1/m_u + 1/m_H)⁻¹  (ISO/TS 15066, Annex A)", "the two masses and the body's spring, integrated in time: the peak force"),
    ("clamp peak", "Peak force on a trapped hand", "the speed held: F = k v t until the drives' push reaches F_d; then F = F_d + v √(k m_u) sin ω(t − t₁), ω = √(k/m_u); "
     "the monitor trips at F = F_det, the drives stop t_r later; after it F_peak = −F_fr + √((F_s + F_fr)² + k m_u v_s²)",
     "the whole arm in MuJoCo: the drives push back as hard as the body (at most F_d) until the simulated monitor (joint torque over threshold) trips, stop t_r later; "
     "joint dry friction after; the body a spring under the tool"),
    ("clamp left", "Force left on the hand after the stop", "F_left = min(F_peak, F_bd(−u)): soft tissue does not spring the arm back",
     "min(the simulated peak, the push along −u that back-drives the arm in MuJoCo, by bisection)"),
]
METHOD_OF = {k: (name, eq, sim) for k, name, eq, sim in METHODS}
# the metric each check confirms
CHECK_OF = {"hold_rated": "static hold", "payload_rated": "payload", "payload_rated_p10": "payload", "payload_peak": "payload", "payload_rating": "payload", "push_easiest": "back-drive push", "push_hardest": "back-drive push",
            "moment_hardest": "back-drive twist", "monitor_push": "monitor", "monitor_moment": "monitor", "tip_mass": "tip mass", "contact": "contact",
            "clamp_peak": "clamp peak", "clamp_left": "clamp left"}


def _rel(x) -> str:
    """The change from the reference, signed, in per cent (×k from +100 % on)."""
    if x is None:
        return "–"
    if x >= 1.0:
        return f"×{1 + x:.2g}"
    return f"{'+' if x > 0 else '−'}{abs(100 * x):.0f} %"


def _group_joints(J: list[dict]) -> list[tuple[int, int]]:
    keys = ("motor", "ratio", "rated", "peak", "armature", "friction", "efficiency", "drive_mass")
    out, start = [], 0
    for i in range(1, len(J) + 1):
        if i == len(J) or any(J[i].get(k) != J[start].get(k) for k in keys):
            out.append((start, i - 1))
            start = i
    return out


def _spread(run: dict, key: str) -> str:
    s = (run.get("spread") or {}).get(key)
    return f" [{_f(s[0])}, {_f(s[1])}]" if s else ""


def reach_bins(pp: dict | None, bins: int = 8) -> dict | None:
    """The payload over the reach: per bin of equal width the 10th percentile (the rated payload there) and the median. p10 and median: at the peak
    torque, accelerating; "by": the same for every series the poses carry (peak, rated: accelerating; peak0, rated0: standing still), so the page
    can show the torque limit it is set to."""
    if not pp:
        return None
    r = np.asarray(pp["reach"], float)
    e = np.linspace(r.min(), r.max() + 1e-9, bins + 1)
    out = {"reach": [], "p10": [], "median": [], "n": [], "by": {}}
    keys = [k for k in ("peak", "rated", "peak0", "rated0") if k in pp]
    for k in keys:
        out["by"][k] = {"p10": [], "median": []}
    for lo, hi in zip(e[:-1], e[1:]):
        sel = (r >= lo) & (r < hi)
        out["reach"].append(float((lo + hi) / 2)); out["n"].append(int(sel.sum()))
        for k in keys:
            v = np.asarray(pp[k], float)
            out["by"][k]["p10"].append(float(np.percentile(v[sel], 10)) if sel.sum() >= 5 else None)
            out["by"][k]["median"].append(float(np.median(v[sel])) if sel.sum() >= 5 else None)
    out["p10"], out["median"] = out["by"]["peak"]["p10"], out["by"]["peak"]["median"]
    return out


REACH_BANDS = [(0.0, 0.4), (0.4, 0.6), (0.6, 0.8), (0.8, 1.0)]     # shares of the farthest sampled reach
KEY_ROWS = ["payload_rating", "payload_peak", "moment_hardest", "monitor_push", "clamp_peak", "clamp_left", "drive_mass"]


def report_md(res: dict, figs: dict) -> str:
    """The study's report: findings first, then the designs, the key results (one table, one bar figure per condition), the safe stop, the method and its
    check against simulation; every other metric, the gear ratio and the sensitivity in appendices."""
    spec, man = res["spec"], res["manifest"]
    R = res["roles"]
    ref, shown = R["reference"], R["shown"]
    names = _names()
    nm = lambda mid: "custom" if mid in (None, "custom") else names.get(mid, mid)  # noqa: E731
    lab = lambda a: res["labels"].get(a, a)  # noqa: E731
    first = res["runs"][0]["condition"]
    by0 = {r["arch"]: r for r in res["runs"] if r["condition"] == first}
    conds = {c["name"]: c for c in spec["conditions"]}
    cmps = {c: res["compare"][c] for c in conds if res["compare"].get(c)}
    mon, con = spec["monitor"], spec.get("contact", DEFAULTS["contact"])
    cl = {**DEFAULTS["clamp"], **(spec.get("clamp") or {})}
    ver = res.get("verification") or {}
    agg = _verify_summary(ver) if ver.get("runs") else {}
    T = {"n": 0}
    F = {"n": 0}
    many = len(cmps) > 1

    def table(title):
        T["n"] += 1
        return f"**Table {T['n']}.** {title}"

    def figure(key, title):
        if key not in figs:
            return []
        F["n"] += 1
        return [f"![{title}]({figs[key]})", "", f"*Figure {F['n']}. {title}*", ""]

    def cond_text(c):
        x = conds.get(c, {})
        if x.get("ratings"):
            return f"every design given {lab(x['ratings'])}'s rated and peak torque, joint by joint: only the gearing, friction, inertia and mass differ"
        if x.get("rated"):
            return (f"every joint rated {x['rated']} N·m, peak {x.get('peak', x['rated'])} N·m: only the gearing, friction, inertia and mass differ")
        return "each joint at its own drive's rated and peak torque"

    def shown_row(c, key):
        """False for the short-burst payload where it equals the payload at the rated torque."""
        rows = cmps[c]["rows"]
        if key not in rows:
            return False
        return True

    def same_over_conds(key):
        cs = [c for c in cmps if shown_row(c, key)]
        if len(cs) < 2:
            return cs
        v0 = cmps[cs[0]]["rows"][key]["values"]
        return [cs[0]] if all(all(_close(cmps[c]["rows"][key]["values"][a] or 0.0, v0[a] or 0.0) for a in v0) for c in cs[1:]) else cs

    def best_text(c, key):
        r = cmps[c]["rows"][key]
        vals = [x for x in r["values"].values() if x is not None]
        if not vals:
            return None
        lo, hi = min(vals), max(vals)
        if max(abs(x) for x in vals) < 1e-9:
            return f"none, every design 0 {r['unit']}"
        if not r["best"] or hi - lo <= 0.05 * max(abs(hi), abs(lo)):
            return f"all within 5 % ({_f(lo)}–{_f(hi)} {r['unit']})"
        return " and ".join(f"**{lab(a)}**" for a in r["best"]) + f" ({_f(r['values'][r['best'][0]])} {r['unit']}, against {_f(hi if not r['better_is_up'] else lo)} at worst)"

    question = spec.get("question") or f"How do these {len(shown)} drive designs compare on payload, back-drivability and a safe stop? Each is measured against **{lab(ref)}**."
    L = [f"# Drive design study: {spec['name']}", "", question, ""]
    # ---- summary
    L += ["## Summary of findings", ""]
    k = 0
    for key in KEY_ROWS + ["contact"]:
        cs = same_over_conds(key)
        if not cs:
            continue
        r0 = cmps[cs[0]]["rows"][key]
        word = f"{r0['label']}, {'highest' if r0['better_is_up'] else 'lowest'}"
        parts = [(c, best_text(c, key)) for c in cs]
        parts = [(c, t) for c, t in parts if t]
        if not parts:
            continue
        k += 1
        if len(parts) == 1:
            txt = parts[0][1] if not many or all(shown_row(x, key) for x in cmps) else f"*{parts[0][0]}*: {parts[0][1]}"
        else:
            txt = "; ".join(f"*{c}*: {t}" for c, t in parts)
        L.append(f"{k}. {word}: {txt}.")
    L.append("")
    if agg:
        bad = [x for x, y in agg.items() if not y["ok"]]
        L += [f"Every metric was computed twice, by a closed-form equation and by a simulation of the whole arm in MuJoCo ({sum(x['n'] for x in agg.values())} cases, Table @XV@): "
              + ("the two agree within the stated tolerances in every case." if not bad else f"**they disagree on {', '.join(bad)}**."), ""]
    # ---- 1. designs
    lib_cond = next((c for c in conds if not conds[c].get("rated") and not conds[c].get("ratings")), None)
    byL = {r["arch"]: r for r in res["runs"] if r["condition"] == lib_cond} if lib_cond else by0
    L += ["## 1. Designs", "", table("The drive designs. Torques at the joint output; J_m N²: the rotor's inertia reflected through the gear; † the design's own value over the library's."), "",
          "| Design | Joints | Motor | Ratio N | τ_rated / τ_peak (N·m) | J_m N² (kg·m²) | τ_f (N·m) | η | Drive mass (kg) |", "|---|---|---|---:|---:|---:|---:|---:|---:|"]
    for a in shown:
        r = byL.get(a, by0[a])
        J = r["joints"]
        for gi, (s0, s1) in enumerate(_group_joints(J)):
            j = J[s0]
            ov = set(j.get("overrides") or [])
            mk = lambda keys: "†" if ov & set(keys) else ""  # noqa: E731
            L.append(f"| {(lab(a) + (' (reference)' if a == ref else '')) if gi == 0 else ''} | {s0 + 1}{'–' + str(s1 + 1) if s1 > s0 else ''} | {nm(j['motor'])} | {_f(j['ratio'])} | "
                     f"{_f(j['rated'])} / {_f(j['peak'])}{mk(('rated', 'peak', 'motor_rated', 'motor_peak'))} | {_f(j['armature'])}{mk(('rotor_inertia', 'armature'))} | "
                     f"{_f(j['friction'])}{mk(('friction',))} | {_f(j['efficiency'])}{mk(('efficiency',))} | {_f(j['drive_mass'])}{mk(('mass',))} |")
    L += ["", "**Conditions.** " + "; ".join(f"*{c}*: {cond_text(c)}" for c in conds) + ".", "",
          f"**Set-up.** {spec['poses']['samples']} poses sampled (seed {spec['poses']['seed']}, {'even over reach and height' if spec['poses']['even'] else 'uniform in joint space'}); "
          f"tip acceleration a = {spec['dynamic']['accel']} m/s²; torque monitor: current noise n = {mon['noise']} N·m at the rotor, σ = {mon['sigma']}, unc = {mon['unc']}; "
          f"body region a hand, k = {con['k'] / 1000:g} N/mm, m_H = {con['m']:g} kg (ISO/TS 15066); "
          f"trapped hand: the tool moving {'down' if cl['dir'] == '-z' else cl['dir']} at {cl['speed']} m/s, reaction time t_r = {1000 * float(cl['reaction']):g} ms; "
          f"motor drag τ_drag = {spec['motor_drag']} N·m (an estimate); the URDF is taken to hold {_bl(res['baseline_kg'])} of drive per joint, each design's drive mass replacing it.", ""]
    # ---- 2. key results
    L += ["## 2. Results", ""]
    if cmps:
        ds = next(iter(cmps.values()))["designs"]
        L += [table(f"Key results over the {spec['poses']['samples']} poses: the rated payload is the mass carried at 90 % of them (the 10th percentile), every other value the median; "
                    f"in brackets the change from {lab(ref)}; **bold** the best (a 1 % gap is a tie). Every metric with its 10th–90th percentile is in Appendix A."), "",
              "| Metric | Unit | Better |" + (" Condition |" if many else "") + " " + " | ".join(lab(a) + (" (ref.)" if a == ref else "") for a in ds) + " |",
              "|---|---|---|" + ("---|" if many else "") + "---:|" * len(ds)]
        for key in KEY_ROWS:
            cs = same_over_conds(key)
            for c in cs:
                r = cmps[c]["rows"][key]
                cells = []
                for a in ds:
                    x = _f(r["values"][a])
                    x = f"**{x}**" if a in r["best"] else x
                    d = r["vs_ref"].get(a)
                    if a != ref and d is not None and abs(d) >= 0.005:
                        x += f" ({_rel(d)})"
                    cells.append(x)
                cname = ("all" if len(cs) == 1 and all(shown_row(x, key) for x in cmps) else c) if many else None
                L.append(f"| {r['label']} | {r['unit']} | {'↑' if r['better_is_up'] else '↓'} |" + (f" {cname} |" if many else "") + " " + " | ".join(cells) + " |")
        L.append("")
        # the payload over reach: the rated payload (10th percentile) and the median in bands of the reach
        bands = REACH_BANDS
        pp = {(r["condition"], r["arch"]): r.get("payload_by_pose") for r in res["runs"]}
        if all(pp.get((c, a)) for c in cmps for a in ds):
            Rmax = max(max(pp[(c, a)]["reach"]) for c in cmps for a in ds)
            L += ["The payload depends on where the tool is: the farther out, the longer the lever on the shoulder. Table 3 and Figure 1 give it over the reach.", "",
                  table(f"Payload over the reach (the horizontal distance of the tool from the base axis, as a share of the farthest sampled, {Rmax:.2f} m): the rated payload "
                        "(carried at 90 % of the poses in the band) / the median, kg, at the peak torque and 2 m/s²."
                        .replace("2 m/s²", f"{spec['dynamic']['accel']} m/s²")), "",
                  "| Condition | Reach | Poses | " + " | ".join(lab(a) for a in ds) + " |", "|---|---|---:|" + "---:|" * len(ds)]
            for c in cmps:
                for lo, hi in bands:
                    cells, npose = [], 0
                    for a in ds:
                        x = pp[(c, a)]
                        r_, v = np.asarray(x["reach"]), np.asarray(x["peak"], float)
                        sel = (r_ >= lo * Rmax) & (r_ < hi * Rmax + 1e-12)
                        npose = int(sel.sum())
                        cells.append(f"{_f(np.percentile(v[sel], 10))} / {_f(np.median(v[sel]))}" if sel.any() else "–")
                    L.append(f"| {c} | {int(100 * lo)}–{int(100 * min(hi, 1.0))} % | {npose} | " + " | ".join(cells) + " |")
            L.append("")
            L += figure("reach", "Payload over the reach, at the peak torque: the line the rated payload (10th percentile of the poses at that reach), the band up to the median. "
                                 + ("One panel per condition." if many else ""))
        for c in cmps:
            L += figure(f"bars_{c}", f"Back-drivability, the safe stop and the drive mass, condition {c} ({cond_text(c)}); values as in Table 2.")
    # ---- 3. safe stop
    L += ["## 3. Safe stop", "",
          "A collision is made safe in two steps: the torque monitor has to see it, and the stop then has to leave the person free. Three metrics follow that order.", "",
          "- **Force for the monitor to trip**, in the direction the monitor is least sensitive (a contact can come from any side). The monitor reads the motor current, so a joint's "
          "threshold is what the current cannot tell from the drive's own torque: the current noise, amplified N times by the gear; the share of the back-drive friction "
          "(the rotor's drag, again times N) the friction model does not know; and the same share of the gear mesh's friction, which grows with the torque the gear carries "
          "((1 − η)·∣g∣, η falling with each planetary stage). A high ratio raises all three.",
          f"- **Peak force on a trapped hand**: the tool moving down at {cl['speed']} m/s meets a hand on the table (k = {con['k'] / 1000:g} N/mm). The position controller holds the "
          "speed, its drives pushing back as hard as the hand, up to the most they give, until the monitor trips; the stop acts "
          f"t_r = {1000 * float(cl['reaction']):g} ms later and the arm coasts to rest against its own friction. The force grows at k·v, so the peak is the force at which the "
          "monitor trips, plus k·v·t_r, plus what the moving mass adds: a monitor that trips earlier gives a lower peak. A monitor that never trips leaves the hand clamped.",
          "- **Force left after the stop**: the drives are off, and the hand is still pressed by whatever the joints' friction holds. A back-drivable arm lets the hand push it away.", "",
          "The transient force of a free hand struck at speed is set by the hand's own mass more than by the arm's and is over before any stop can act; it is in Appendix A.", ""]
    tr = [t for r in ver.get("runs", []) for t in (r.get("clamp_traces") or [])[:1]]
    det = [1000 * t["t_detect"] for t in tr if t.get("t_detect") is not None]
    L += figure("clamp", "Force on the trapped hand against time at one pose: the closed-form equation (lines) and the MuJoCo simulation of the whole arm (rings); "
                         "▽ the monitor trips" + (f" ({min(det):.2g}–{max(det):.2g} ms after contact)" if det else "") + ", ▼ the stop acts; the force rises at k·v while the speed is held.")
    # ---- 4. method and verification
    L += ["## 4. Method and its check against simulation", "",
          "Each metric is computed by a closed-form equation on Pinocchio's rigid-body model (robotnode/drive_arch.py) and again, independently, by a simulation in MuJoCo, a separate "
          "physics engine compiled from the same URDF (robotnode/drive_verify.py). Δ = ∣equation − simulation∣ / the larger of the two."
          + (f" The check runs at {len(ver['poses'])} poses (where the reference carries a load) for every design and condition, MuJoCo {ver.get('mujoco', '')}." if agg else ""), ""]
    if ver.get("skipped"):
        L += [f"The simulation was not run: {ver['skipped']}.", ""]
    L += [table("Metrics, the equation and the simulation. u: the direction of the force; a = J_vᵀu; B_i = (τ_f,i + N_i τ_drag)/η_i, the back-drive torque; θ_i, the monitor threshold; "
                "M includes J_m N²."), "", "@XVSET@",
          "| Metric | Equation | Simulation (MuJoCo) | Cases | Max Δ | Agree |", "|---|---|---|---:|---:|---|"]
    for chk, name, eq, sim in METHODS:
        x = agg.get(chk)
        tail = f"{x['n']} | {100 * x['worst']:.2g} % | {'yes' if x['ok'] else '**no**'} (≤ {100 * x['tol']:g} %)" if x else "– | – | –"
        L.append(f"| {name} | {eq} | {sim} | {tail} |")
    L += ["", "In the simulation only the drives hold the arm: no joint limits, no self-collision, no URDF friction.", ""]
    # ---- 5. every split
    trio = R.get("between")
    if trio and any(r["k"] is not None for r in res["runs"]):
        q0 = trio[0]
        rr = [x for x in res["runs"] if x["condition"] == first]
        base = next((x["metrics"] for x in rr if x["arch"] == q0), None)
        d = lambda m, key: ("" if not base or not base.get(key) or m.get(key) is None or abs(m[key] - base[key]) < 0.005 * abs(base[key])  # noqa: E731
                            else f" ({_rel((m[key] - base[key]) / abs(base[key]))})")
        pay = {c: {x["k"]: x["metrics"]["payload_rating"] for x in res["runs"] if x["condition"] == c} for c in cmps}
        L += ["## 5. How many joints should be QDD?", "",
              table(f"The first k joints QDD, the rest high-ratio; in brackets the change from {lab(q0)}. Payload in each condition; the other columns condition {first}."), "",
              "| k | Drive mass (kg) | " + " | ".join(f"Rated payload, {c} (kg) ↑" for c in pay) + " | Twist to back-drive (N·m) ↓ | Monitor force (N) ↓ | Force left after the stop (N) ↓ |",
              "|---:|---:|" + "---:|" * len(pay) + "---:|---:|---:|"]
        for r in rr:
            m = r["metrics"]
            L.append(f"| {r['k'] if r['k'] is not None else lab(r['arch'])} | {_f(m['drive_mass'])}{d(m, 'drive_mass')} | " + " | ".join(_f(pay[c].get(r["k"])) for c in pay)
                     + f" | {_f(m['moment_hardest'])}{d(m, 'moment_hardest')} | {_f(m['monitor_push'])}{d(m, 'monitor_push')} | {_f(m.get('clamp_left'))}{d(m, 'clamp_left')} |")
        L.append("")
    # ---- appendix A: every metric
    L += ["## Appendix A. Every metric", ""]
    for c, cmp in cmps.items():
        ds = cmp["designs"]
        byc = {r["arch"]: r for r in res["runs"] if r["condition"] == c}
        L += [table(f"Condition {c}: the median over the poses [10th, 90th percentile]; **bold** the best."), "",
              "| Metric | Unit | Better | " + " | ".join(lab(a) for a in ds) + " |", "|---|---|---|" + "---:|" * len(ds)]
        grp = None
        for key, r in cmp["rows"].items():
            if r["group"] != grp:
                grp = r["group"]
                L.append(f"| *{grp}* | | |" + " |" * len(ds))
            cells = [(f"**{_f(r['values'][a])}**" if a in r["best"] else _f(r["values"][a])) + _spread(byc[a], key) for a in ds]
            L.append(f"| {r['label']} | {r['unit']} | {'↑' if r['better_is_up'] else '↓'} | " + " | ".join(cells) + " |")
        L.append("")
    # ---- appendix B: gear ratio
    if res.get("ratio_sweep"):
        r = res["ratio_sweep"]
        L += ["## Appendix B. Effect of the gear ratio", "", f"{nm(r['motor'])} on joints {', '.join(r['joints'])} behind each ratio, the output torque ratings held, the other joints as in {lab(ref)}.", "",
              table("The gear ratio N: reflected inertia J_m N², the back-drive torque B and what follows; medians over the poses."), "",
              "| N | J_m N² (kg·m²) | B (N·m) | Rotors' share of the tip mass | Push to back-drive (N) | Monitor force (N) | Payload (kg) |", "|---:|---:|---:|---:|---:|---:|---:|"]
        for x in r["rows"]:
            L.append(f"| {_f(x['ratio'])} | {_f(x['armature'])} | {_f(x['breakaway_torque'])} | {_pct(x['rotor_share']['median'])} | {_f(x['push_easiest']['median'])} | {_f(x['detect_push']['median'])} | {_f(x['dyn_rated']['median'])} |")
        L.append("")
    # ---- appendix C: sensitivity
    if res.get("sensitivity"):
        sens = res["sensitivity"]
        archs = list(dict.fromkeys(s["arch"] for s in sens))
        L += ["## Appendix C. Sensitivity to the assumed values", "", "Motor drag and current noise are estimates; each is halved and doubled. A ranking that holds along a row does not hang on the estimate.", ""]
        for param, (k1, u1, t1), txt in (("motor_drag", ("moment_hardest", "N·m", "twist to back-drive"), "τ_drag (N·m)"), ("noise", ("monitor_push", "N", "monitor force"), "n (N·m)")):
            rows = [s for s in sens if s["param"] == param]
            if not rows:
                continue
            L += [table(f"Sensitivity of the {t1} ({u1}) to {txt.split(' ')[0]}."), "", f"| {txt} | " + " | ".join(lab(a) for a in archs) + " |", "|---:|" + "---:|" * len(archs)]
            for val in dict.fromkeys(s["value"] for s in rows):
                m = {s["arch"]: s["metrics"] for s in rows if s["value"] == val}
                L.append(f"| {val} | " + " | ".join(_f(m[a][k1]) for a in archs) + " |")
            L.append("")
        hm = [s for s in sens if s["param"] == "high_mass"]
        if hm:
            ha = list(dict.fromkeys(s["arch"] for s in hm))
            L += [table(f"The rated payload / maximum payload (kg) as the high-ratio drive gets lighter, condition {hm[0]['condition']} (equal torque: the mass and the gearing differ); "
                        "in brackets the arm's drive mass (kg). The QDD drives keep their mass; where the high-ratio drive is lighter than the URDF's own, the URDF is taken to hold that lighter mass on every joint, for every design in the row (the rows then differ by that, the designs in a row do not)."), "",
                  "| high-ratio drive (kg) | " + " | ".join(lab(a) for a in ha) + " |", "|---:|" + "---:|" * len(ha)]
            for val in dict.fromkeys(s["value"] for s in hm):
                m = {s["arch"]: s for s in hm if s["value"] == val}
                L.append(f"| {val} | " + " | ".join(f"{_f(m[a]['metrics']['payload_rating'])} / {_f(m[a]['metrics']['payload_peak'])} ({_f(m[a]['drive_mass'])})" if a in m else "–" for a in ha) + " |")
            L.append("")
    # ---- limits
    L += ["## Assumptions and limits", "",
          "- Rigid drives: no gearbox compliance or backlash. Efficiency scales the drive's torque and the friction felt back-driving it, not the rotor's inertia.",
          "- Back-drive begins when one joint's static friction gives; the joints are independent. The payload is a point mass at the tip.",
          "- The torque monitor is a threshold on each joint's torque (no filter, no observer); the stop removes the drive torque after t_r and carries the arm's weight.",
          "- The trapped hand is a linear spring; until the stop the controller holds the speed, the drives pushing up to their peak torque (a stiff position servo).",
          "- The gear efficiency is the library's estimate, 0.9 a planetary stage (a 9:1 actuator 0.9, a 40:1 one 0.81); the friction model knows the friction to within unc.",
          "- Medians over the sampled poses; the arm's self-collisions are not excluded. Every number is a model estimate from the actuator library; none is bench-measured.", ""]
    L += ["## Reproduce", "", "```", "python -m worldstudio.study run spec.yaml -o <folder>      # rerun (the simulations need MuJoCo)", "python -m worldstudio.study render <folder>                # redraw this report from results.json", "```", "",
          f"Manifest: git `{man['git']}`{' (modified)' if man['git_dirty'] else ''}, library `{man['library_sha']}`, spec `{man['spec_sha']}`, robot `{man['robot_sha']}`, "
          f"Python {man['python']}, NumPy {man['numpy']}, Pinocchio {man['pinocchio']}{', MuJoCo ' + ver['mujoco'] if ver.get('mujoco') else ''}, run {man['date']}.", ""]
    xv = next((i for i, x in enumerate(L) if x == "@XVSET@"), None)
    num = ""
    if xv is not None:
        num = L[xv - 2].split(".")[0].replace("**Table ", "")
        del L[xv]
    return "\n".join(L).replace("@XV@", num)


def _verify_summary(ver: dict) -> dict:
    """Per check, over every design, condition and pose: cases, the mean and worst relative difference, its tolerance and whether all agree."""
    out = {}
    for r in ver.get("runs", []):
        for chk, c in r["checks"].items():
            x = out.setdefault(chk, {"n": 0, "nonzero": 0, "worst": 0.0, "sum": 0.0, "tol": c["tol"], "ok": True, "how": c["how"]})
            rr = [row for row in r["rows"] if row["check"] == chk]
            x["n"] += len(rr)
            x["nonzero"] += sum(1 for row in rr if abs(row["model"]) > 1e-9)
            x["sum"] += sum(row["rel"] for row in rr)
            x["worst"] = max(x["worst"], c["worst"])
            x["ok"] = x["ok"] and c["ok"]
    for x in out.values():
        x["mean"] = x.pop("sum") / max(1, x["n"])
    order = ["model", "static hold", "payload", "payload accel", "back-drive push", "back-drive twist", "monitor", "tip mass", "contact", "clamp peak", "clamp left"]
    return {k: out[k] for k in sorted(out, key=lambda k: order.index(k) if k in order else 99)}


# ---- command line ----------------------------------------------------------------------------------------------------------------
def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="python -m worldstudio.study", description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run", help="run a study spec")
    r.add_argument("spec")
    r.add_argument("-o", "--out", help="output folder (default: reports/<name> beside the spec)")
    d = sub.add_parser("render", help="redraw report.md and the figures from a folder's results.json")
    d.add_argument("folder")
    sub.add_parser("motors", help="list the actuator library's motors")
    a = ap.parse_args(argv)
    if a.cmd == "run":
        out = run(a.spec, a.out)
        print("done:", out)
    elif a.cmd == "render":
        render(a.folder)
    else:
        from robotnode.actuator_library import catalog

        for m in catalog():
            print(f"{m['id']:44s} {m['kind']:8s} ratio {m['ratio']!s:>5}  peak {m['peak_torque'] or 0:6.1f}  rated {m['rated_torque'] or 0:6.1f} N m  {m['mass'] or '':>6} kg")
    return 0


if __name__ == "__main__":
    sys.exit(main())
