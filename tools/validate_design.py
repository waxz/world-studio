"""Test the design numbers (payload, back-drive, safe stop) against published ones: docs/design-validation/protocol.yaml says what and how.

    PYTHONPATH=robotnode/src:linkmsg/src python tools/validate_design.py      (from the repository's root; writes results.json beside the protocol)

The formulas are the project's own (robotnode/drive_arch.py); the stop is also run in MuJoCo, a separate physics engine.
"""
import json
from pathlib import Path

import numpy as np
import yaml

from robotnode import drive_arch as da
from robotnode.control.kinematics import Kinematics

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "docs" / "design-validation"
P = yaml.safe_load((OUT / "protocol.yaml").read_text(encoding="utf-8"))
LIB = ROOT / "examples" / "robots"
G = 9.81
UR = dict(urdf=LIB / "ur5e/ur5e.urdf", joints=["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"],
          tip="tool0", jref=np.array([1.87e-4] * 3 + [2.07e-5] * 3) * 101 ** 2)                       # Porcelli 2020, as in AthenaZero's files
FR = dict(urdf=LIB / "franka_fr3/fr3.urdf", joints=[f"fr3_joint{i}" for i in range(1, 8)], tip="fr3_link8",
          jref=np.array([.605721456] * 2 + [.462474144] * 2 + [.205544064] * 3))                      # Drake's, as in AthenaZero's files
rows = []


def add(test, arm, what, unit, published, predicted, **k):
    err = (predicted - published) / published
    r = dict(test=test, arm=arm, what=what, unit=unit, published=published, predicted=round(float(predicted), 4), error=round(float(err), 4),
             ok=bool(abs(err) <= P["pass_within"]), evidence=True)
    r.update(k)
    rows.append(r)


def even_poses(kin, n=300, seed=1):
    """As worldstudio.loadtest's scan (even: true), without its collision check: random poses, picked round robin over cells of reach and height."""
    rng = np.random.default_rng(seed)
    lo, hi = np.maximum(kin.lower, -np.pi), np.minimum(kin.upper, np.pi)
    Q = []
    while len(Q) < n * 8:
        q = rng.uniform(lo, hi)
        if kin.tip_pose(q)[0][2] >= 0:
            Q.append(q)
    T = np.array([kin.tip_pose(q)[0] for q in Q])
    r, z = np.hypot(T[:, 0], T[:, 1]), T[:, 2]
    cr, cz = np.minimum((r / r.max() * 24).astype(int), 23), np.minimum(((z - z.min()) / np.ptp(z) * 16).astype(int), 15)
    cells = {}
    for k in rng.permutation(len(Q)):
        cells.setdefault((int(cr[k]), int(cz[k])), []).append(int(k))
    pick = []
    while len(pick) < n:
        for c in list(cells):
            pick.append(cells[c].pop())
            if not cells[c]:
                del cells[c]
            if len(pick) >= n:
                break
    return np.array([Q[k] for k in pick])


def strip_hand(kin):
    """The Franka hand (hand and fingers, on link 7's body) taken off: its inertia out of the last joint's body."""
    import xml.etree.ElementTree as ET

    from robotnode.design_tests import add_mass

    r = ET.parse(FR["urdf"]).getroot()
    body = kin.order[-1]
    Y = kin.model.inertias[body]
    m0 = Y.mass
    for l in r.findall("link"):
        if l.get("name") in ("fr3_hand", "fr3_leftfinger", "fr3_rightfinger") and l.find("inertial") is not None:
            e = l.find("inertial")
            m = float(e.find("mass").get("value"))
            c = np.array([float(x) for x in e.find("origin").get("xyz").split()])
            f = kin.model.frames[kin.model.getFrameId(l.get("name"))].placement
            t = {k: float(v) for k, v in e.find("inertia").attrib.items()}
            Ic = np.array([[t["ixx"], t["ixy"], t["ixz"]], [t["ixy"], t["iyy"], t["iyz"]], [t["ixz"], t["iyz"], t["izz"]]])
            add_mass(kin, len(kin.order) - 1, -m, f.act(c), f.rotation @ Ic @ f.rotation.T)
    return m0 - kin.model.inertias[body].mass


def rated_payload(kin, jref, peak, Q=None):
    Q = even_poses(kin) if Q is None else Q
    v = [da.dyn_payload(kin, q, jref, np.array([0, 0, 1.0]), 2.0, peak) for q in Q]
    return float(np.percentile(v, 10)), float(np.median(v))


# ---- 1. payload ----
pub = {t["arm"]: t for t in P["targets"]["payload"]}


def cfg_arm(path):
    from robotnode.config import load
    from robotnode.runner.mujoco import actuator

    c = load(ROOT / path)
    a = actuator(c)
    return Kinematics(c.robot.urdf, list(c.robot.joints), c.robot.tip), a


arms = {}
for name, path in (("reBot B601-RS", "examples/rebot_b601_rs/rebot_b601_rs_mit.yaml"), ("reBot B601-DM", "examples/rebot_b601_dm/rebot_b601_dm.yaml")):
    k, a = cfg_arm(path)
    arms[name] = (k, a["armature"], np.array([36.0] * 3 + [14.0] * 3 if name.endswith("RS") else [27.0] * 3 + [7.0] * 3))
    p10, _ = rated_payload(k, a["armature"], a["effort_limit"])
    add("payload", name, "round 1: the limits of our config (85 % of the datasheet peak)", "kg", pub[name]["published"], p10, evidence=False)
k = Kinematics(UR["urdf"], UR["joints"], UR["tip"]); arms["UR5e"] = (k, UR["jref"], k.effort)
k = Kinematics(FR["urdf"], FR["joints"], FR["tip"]); hand = strip_hand(k); arms["Franka FR3"] = (k, FR["jref"], k.effort)
for name, (k, jref, peak) in arms.items():
    p10, med = rated_payload(k, jref, peak)
    add("payload", name, "rated payload (peak torque, 90 % of poses)", "kg", pub[name]["published"], p10, median=round(med, 2), evidence=pub[name].get("evidence", True),
        limits=[round(float(x), 2) for x in peak])

oa = Kinematics(LIB / "openarm_v2/openarm_v2_left.urdf", [f"joint{i}" for i in range(1, 8)], "ee_base_link")
OR, OP = np.array([20, 20, 9, 9, 3, 3, 3.0]), np.array([40, 40, 27, 27, 7, 7, 7.0])
ee = 0.606 - 0.436      # the load's distance beyond the wrist centre at the published reach (shoulder to wrist: 0.436 m in the URDF)


def openarm(lim, beyond):
    """The heaviest load held with the arm stretched out level forward: joint 1 up a quarter turn, the rest straight, the load `beyond` past the wrist."""
    best = np.inf, None
    for roll in (0.0, np.pi / 2):           # the forearm's roll puts the load on joint 6 or on joint 7
        q = np.array([-np.pi / 2, 0, 0, 0, roll, 0, 0.0])
        J = oa.jacobian(q)
        p, R = oa.tip_pose(q)
        r = R @ np.array([0, 0, -beyond])
        Jp = J[:3] + np.cross(J[3:].T, r).T
        g = oa.inverse_dynamics(q, np.zeros(7), np.zeros(7))
        d = Jp.T @ np.array([0, 0, G])
        m = da.push_capacity(g, -d, lim, 1.0)
        i = int(np.argmin([(lim[j] - np.sign(d[j]) * g[j]) / abs(d[j]) if abs(d[j]) > 1e-9 else np.inf for j in range(7)]))
        if m < best[0]:
            best = m, i + 1, [round(float(x), 1) for x in g], [round(float(x), 2) for x in d]
    return best


for nm, lim in (("OpenArm 2.0 nominal", OR), ("OpenArm 2.0 peak", OP)):
    m, j, g, d = openarm(lim, ee)
    m0, j0, _, _ = openarm(lim, 0.0)
    add("payload", nm, "load held, arm stretched out", "kg", pub[nm]["published"], m, first_limit=f"joint {j}", at_wrist_kg=round(float(m0), 2), at_wrist_limit=f"joint {j0}",
        torque_at_published=[round(float(abs(a + b * pub[nm]["published"])), 1) for a, b in zip(g, d)])

# ---- 2. tip mass ----
FQ = [0, -np.pi / 2, 0, -np.pi / 2, 0, np.pi, 0.5235987755982988]
UQ = [0, -np.pi, np.pi / 2, np.pi, -np.pi / 2, 0]
kf, ku = Kinematics(FR["urdf"], FR["joints"], FR["tip"]), Kinematics(UR["urdf"], UR["joints"], UR["tip"])
strip_hand(kf)
sweep = [np.array([np.cos(t), 0, np.sin(t)]) for t in np.linspace(0, np.pi, 721)]


def tipm(kin, q, jref, u):
    q = np.asarray(q, float)
    return da._apparent_mass(kin.jacobian(q)[:3], kin.mass_matrix(q) + np.diag(jref), u)


for t in P["targets"]["tip_mass"]:
    kin, q, j = (kf, FQ, FR["jref"]) if "FR3" in t["arm"] else (ku, UQ, UR["jref"])
    if t.get("measured"):
        v = tipm(kin, q, j, np.array([0, 1.0, 0]))
    else:
        v = max(tipm(kin, q, j * ("rotors" in t["what"]), u) for u in sweep)
    add("tip mass", t["arm"], t["what"], "kg", t["published"], v, measured=bool(t.get("measured")))

# ---- 3. safe stop (UR5e) ----
peak, w_max = ku.effort, np.pi          # 180 deg/s on joints 0-2
base_r = {}


def ur_pose(ext):
    """The arm level (forward), the flange at `ext` of its full radius: the elbow folded in the horizontal plane's vertical sense; joint 1's level line."""
    from scipy.optimize import brentq

    full = np.array([0, 0, 0, 0, 0, 0.0])
    r_full = np.linalg.norm(ku.tip_pose(full)[0][:2])
    if ext >= 0.999:
        return full, r_full
    f = lambda e: np.linalg.norm(ku.tip_pose([0, -e / 2, e, 0, 0, 0])[0][:2]) - ext * r_full  # noqa: E731
    e = brentq(f, 0.0, 3.0)
    return np.array([0, -e / 2, e, 0, 0, 0]), r_full


def brake(joint, load, ext, speed):
    q, _ = ur_pose(ext)
    J = ku.jacobian(q)[:3]
    M = ku.mass_matrix(q) + np.diag(UR["jref"]) + load * J.T @ J
    g = ku.inverse_dynamics(q, np.zeros(6), np.zeros(6)) + load * J.T @ np.array([0, 0, G])
    grav = abs(g[joint])                # the arm moving down: its weight works against the brake (joint 0: none)
    a = (peak[joint] - grav) / M[joint, joint]
    w = speed * w_max
    t = w / a
    radius = np.linalg.norm(J[:, joint])
    others = [abs(M[i, joint] * a) + abs(g[i]) for i in range(6)]
    return t, w * t / 2 * radius, dict(inertia=float(M[joint, joint]), gravity=float(grav), others=[round(float(x), 1) for x in others])


def brake_mujoco(joint, load, ext, speed):
    """The same stop in MuJoCo: the braking joint at its peak torque, the others held by stiff, damped servos; gravity as the arm turns."""
    import mujoco

    from robotnode.drive_verify import mujoco_arm

    tip, off = "wrist_3_link", None
    q, _ = ur_pose(ext)
    p, _ = ku.tip_pose(q)
    fp, fR = ku.frame_pose(q, tip)
    m, d, dof, qa = mujoco_arm(UR["urdf"], UR["joints"], UR["jref"], tip, fR.T @ (p - fp))
    b = m.body([n for n in (m.body(i).name for i in range(m.nbody)) if n.endswith("__payload")][0]).id
    m.body_mass[b] = load
    m.opt.timestep = 1e-4
    mujoco.mj_setConst(m, d)
    d.qpos[qa] = q
    mujoco.mj_forward(m, d)
    g = d.qfrc_bias[dof]
    sgn = np.sign(g[joint]) if abs(g[joint]) > 1 else 1.0        # moving down: against the torque that holds the arm
    d.qvel[dof[joint]] = -sgn * speed * w_max
    q0 = q.copy()
    for _ in range(20000):
        v = d.qvel[dof[joint]]
        if -sgn * v <= 0:
            break
        tau = d.qfrc_bias[dof].copy() + 4e4 * (q0 - d.qpos[qa]) - 400 * d.qvel[dof]
        tau[joint] = sgn * peak[joint]
        d.qfrc_applied[dof] = tau
        mujoco.mj_step(m, d)
    return float(d.time)


for j, load, ext, sp, t_pub, s_pub in P["targets"]["stop"]["rows"]:
    t, s, info = brake(j, load, ext, sp)
    tm = brake_mujoco(j, load, ext, sp)
    what = f"joint {j}, {load:g} kg, {ext:.0%} extension, {sp:.0%} speed"
    add("safe stop", "UR5e", what + ": time", "s", t_pub, t, measured=True, mujoco=round(tm, 4), **info)
    if s_pub:
        add("safe stop", "UR5e", what + ": distance", "m", s_pub, s, measured=True)

# round 2: one friction identified from one stop, the other 14 predicted
from robotnode.design_tests import brake as brake2  # noqa: E402

ident = [0, 5.0, 1.0, 1.0]
q_id, _ = ur_pose(1.0)
Jid = ku.jacobian(q_id)[:3]
I0 = (ku.mass_matrix(q_id) + np.diag(UR["jref"]) + 5.0 * Jid.T @ Jid)[0, 0]
t0 = next(r[4] for r in P["targets"]["stop"]["rows"] if r[:4] == ident)
fric = float(I0 * w_max / t0 - peak[0])
for j, load, ext, sp, t_pub, s_pub in P["targets"]["stop"]["rows"]:
    r = brake2(ku, ur_pose(ext)[0], j, UR["jref"], peak, sp * w_max, load, fric)
    used = [j, load, ext, sp] == ident
    what = f"joint {j}, {load:g} kg, {ext:.0%} extension, {sp:.0%} speed"
    add("stop, round 2", "UR5e", what + ": time", "s", t_pub, r["time"], measured=True, evidence=not used, limited_by=r["limited_by"])

# does the choice of that one stop matter? each stop in turn as the identified one (joints 0 and 1), the others predicted
robust = []
S = P["targets"]["stop"]["rows"]
for ji, li, ei, si, ti, _ in S:
    if ji > 1:
        continue
    qi, _ = ur_pose(ei)
    Ji = ku.jacobian(qi)[:3]
    Ii = (ku.mass_matrix(qi) + np.diag(UR["jref"]) + li * Ji.T @ Ji)[ji, ji]
    gi = abs((ku.inverse_dynamics(qi, np.zeros(6), np.zeros(6)) + li * Ji.T @ np.array([0, 0, G]))[ji])
    fi = float(Ii * si * w_max / ti + gi - peak[ji])
    ok = [abs(brake2(ku, ur_pose(r[2])[0], r[0], UR["jref"], peak, r[3] * w_max, r[1], fi)["time"] / r[4] - 1) <= 0.25 for r in S if r[:4] != [ji, li, ei, si]]
    robust.append(dict(stop=[ji, li, ei, si], friction=round(fi, 1), ok=int(sum(ok)), of=len(ok)))

# round 3: the friction and inertia published for the UR5e (identified by others from the robot's own recordings); nothing fitted here
N = 101.0
J3 = np.array([6.6119, 4.6147, 7.9773, 1.2249, 1.1868, 1.1981]) * 1e-5 + np.array([10.7] * 3 + [.91] * 3) * 1e-5
KV, TREV = np.array([.475, 1.073, .382]) * 1e-3, np.array([.071, .113, .083])
SETS = {"Clochiatti 2024": (TREV * N, KV * N * N), "Gnad 2026, low": (np.full(3, 7.0), np.full(3, 9.0)), "Gnad 2026, high": (np.full(3, 12.0), np.full(3, 15.0))}


def stop3(joint, load, ext, speed, fc, fv, dt=1e-5):
    q, _ = ur_pose(ext)
    J = ku.jacobian(q)[:3]
    M = ku.mass_matrix(q) + np.diag(J3 * N * N) + load * J.T @ J
    g = ku.inverse_dynamics(q, np.zeros(6), np.zeros(6)) + load * J.T @ np.array([0, 0, G])
    hold = brake2(ku, q, joint, J3 * N * N, np.where(np.arange(6) == joint, 1e9, peak), 1.0, load)       # what the holding joints allow
    amax = 1.0 / hold["time"]
    w, t = speed * w_max, 0.0
    while w > 0:
        w -= dt * min(amax, (peak[joint] + fc[joint] + fv[joint] * w - abs(g[joint])) / M[joint, joint])
        t += dt
    return t


for name, (fc, fv) in SETS.items():
    for j, load, ext, sp, t_pub, _ in P["targets"]["stop"]["rows"]:
        add("stop, published friction" if name.startswith("Clo") else "stop, " + name, "UR5e", f"joint {j}, {load:g} kg, {ext:.0%} extension, {sp:.0%} speed: time", "s", t_pub,
            stop3(j, load, ext, sp, fc, fv), measured=True, evidence=name.startswith("Clo"))
# how much of the gain is the holding rule alone (no friction, the first inertia set)?
for j, load, ext, sp, t_pub, _ in P["targets"]["stop"]["rows"]:
    r = brake2(ku, ur_pose(ext)[0], j, UR["jref"], peak, sp * w_max, load, 0.0)
    add("stop, holding rule only", "UR5e", f"joint {j}, {load:g} kg, {ext:.0%} extension, {sp:.0%} speed: time", "s", t_pub, r["time"], measured=True, evidence=False)
steps = {}
for t in ("safe stop", "stop, holding rule only", "stop, published friction", "stop, round 2"):
    x = [r for r in rows if r["test"] == t and r["what"].endswith("time")]
    steps[t] = dict(ok=sum(r["ok"] for r in x), of=len(x), ok14=sum(r["ok"] for r in x if r["what"] != "joint 0, 5 kg, 100% extension, 100% speed: time"), median_error=round(float(np.median([abs(r["error"]) for r in x])), 3))
mean_fr = {n: [round(float(c + v * np.pi / 2), 1) for c, v in zip(fc, fv)] for n, (fc, fv) in SETS.items()}

# ---- 4. back-drive ----
b = P["targets"]["backdrive"][0]
add("back-drive", b["arm"], "torque to turn the joint by hand", "N m", b["published"], da.backdrive_torque([0.05 * b["rated"]], [b["ratio"]], [0.9], 0.02)[0], measured=True)

# ---- 5. stepper margin: from Forte to the PAROL6 ----
f = P["targets"]["stepper"]["forte"]
need = lambda m: G * (m * f["elbow_to_tip_m"] + f["forearm_kg"] * f["elbow_to_tip_m"] / 2)  # noqa: E731   the elbow's torque, forearm level
theory = (f["elbow_torque"] / G - f["forearm_kg"] * f["elbow_to_tip_m"] / 2) / f["elbow_to_tip_m"]
add("payload", "Forte", "holding torque, forearm level (elbow), against the authors' own theory", "kg", f["authors_theory_kg"], theory)
share = need(f["measured_kg"]) / f["elbow_torque"]
kp, ap = cfg_arm("examples/parol6_stepper/parol6_stepper.yaml")
Q = even_poses(kp)
full = [da.dyn_payload(kp, q, ap["armature"], np.array([0, 0, 1.0]), 2.0, ap["effort_limit"]) for q in Q]
part = [da.dyn_payload(kp, q, ap["armature"], np.array([0, 0, 1.0]), 2.0, share * ap["effort_limit"]) for q in Q]
pp = P["targets"]["stepper"]["parol6"]["published_kg"]
add("payload", "PAROL6", "rated payload at the full holding torque", "kg", pp, np.percentile(full, 10))
add("payload", "PAROL6", f"rated payload at Forte's usable share of the torque ({share:.0%})", "kg", pp, np.percentile(part, 10), share=round(share, 3))

ev = [r for r in rows if r["evidence"]]
def tally(test):
    x = [r for r in ev if r["test"] == test]
    return [sum(r["ok"] for r in x), len(x)]


res = dict(protocol="protocol.yaml", identified_friction=round(fric, 1), identified_from_each=robust, published_friction_mean_over_full_stop=mean_fr, stop_steps=steps, tally={t: tally(t) for t in dict.fromkeys(r["test"] for r in rows)}, hand_removed_kg=round(float(hand), 3), rows=rows, passed=sum(r["ok"] for r in ev), total=len(ev))
(OUT / "results.json").write_text(json.dumps(res, indent=1), encoding="utf-8")
for r in rows:
    print(f"{r['test']:10s} {r['arm'][:22]:22s} {r['what'][:74]:74s} pub {r['published']:<7g} pred {r['predicted']:<8.4g} {r['error']:+7.1%} {'ok' if r['ok'] else 'MISS':4s}"
          + (f" mj {r['mujoco']}" if "mujoco" in r else "") + ("" if r["evidence"] else "  (not evidence)"))
    ex = {k: v for k, v in r.items() if k in ("median", "first_limit", "at_wrist_kg", "at_wrist_limit", "torque_at_published", "inertia", "gravity", "others", "limits")}
    if ex and r["test"] == "payload":
        print("            ", ex)
print("identified friction", res["identified_friction"], "N m;", res["tally"])
print(steps)
for n in SETS:
    x = [r for r in rows if r["test"] == ("stop, published friction" if n.startswith("Clo") else "stop, " + n)]
    print(n, "friction averaged over a stop from full speed, joints 0-2:", mean_fr[n], "N m; within 25 %:", sum(r["ok"] for r in x), "of", len(x), "median error", round(float(np.median([abs(r["error"]) for r in x])), 3))
for t in ("safe stop", "stop, round 2"):
    x = [r for r in rows if r["test"] == t and r["what"].endswith("time")]
    print(t, "times: median error", round(float(np.median([abs(r["error"]) for r in x])), 3), sum(r["ok"] for r in x), len(x))
for r in robust:
    print("  identified from", r["stop"], "friction", r["friction"], "->", r["ok"], "of", r["of"])
