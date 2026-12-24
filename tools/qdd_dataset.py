"""A REAL quasi-direct drive pressing on moving tissue (arXiv 2410.03086) against the contact models (docs/design-validation/protocol.yaml, round 7).
PYTHONPATH=robotnode/src:linkmsg/src python tools/qdd_dataset.py  ->  docs/design-validation/qdd_dataset.json"""
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "robotnode/src"), str(ROOT / "linkmsg/src")]
from robotnode.contact import BodyContact  # noqa: E402

OUT = ROOT / "docs/design-validation"
D = json.loads((OUT / "data/qdd_ultrasound_fig6.json").read_text())
J, N, RP, KT, FRIC = 2.435e-5, 6, .04825, .078, 4.1
BELT, BM = 2013.8, .03
MM, CM = J * N ** 2 / RP ** 2, BM * N ** 2 / RP ** 2          # the motor seen at the probe: kg, N s/m
GAIN = {2.5: (.629, 8.85, .015), 5: (.529, 12.85, .015), 10: (.429, 8.85, .015), 15: (.429, 8.85, .015)}
LOOP, SENS, AMP, FREQ = 1 / 142.8, .01, .0099, 14.6 / 60
FORCE_PER_A = KT * N / RP


def run(goal, kind, k=3e3, probe=.3, fric=FRIC, gains=None, T=12.0, h=.0005, sensor=True):
    """The measured force (100 Hz) while the tissue breathes; kind: own, mj, default. sensor False: the current alone sets the force."""
    own = kind == "own"
    mass = probe
    m = mujoco.MjModel.from_xml_string(f"""<mujoco><option timestep="{h}" gravity="0 0 0" integrator="implicitfast"/><worldbody>
      <body name="tissue" mocap="true" pos="0 0 -.1"><geom name="top" type="box" size="1 1 .1" contype="{0 if own else 1}" conaffinity="{0 if own else 1}" condim="1" priority="1"/></body>
      <body name="probe" pos="0 0 .01"><joint name="z" type="slide" axis="0 0 1" /><geom type="sphere" size=".01" mass="{mass}" condim="1"/></body>
      <body name="motor" pos="1 0 0"><joint name="m" type="slide" axis="0 0 1" damping="{CM}" frictionloss="{fric}" solreffriction="{2 * h} 1"/><geom type="sphere" size=".01" mass="{MM}" contype="0" conaffinity="0"/></body></worldbody></mujoco>""")
    d = mujoco.MjData(m)
    if kind == "mj":
        m.geom_solref[0], m.geom_solimp[0] = (-k * m.body_invweight0[2, 0] * .999, -1e-6), (.001, .001, .001, .5, 2)
    c = BodyContact(k=k, m=None)
    kp, ki, kd = gains or GAIN[goal]
    F, f6, y, e0, integ, cur, tl, ts = [], np.zeros(6), 0.0, goal, 0.0, 0.0, 0.0, 0.0
    c.x = 0.0
    for i in range(int(T / h)):
        t = i * h
        zt = AMP * np.sin(2 * np.pi * FREQ * t)
        vt = AMP * 2 * np.pi * FREQ * np.cos(2 * np.pi * FREQ * t)
        d.mocap_pos[0, 2] = zt - .1
        if own:                                              # the surface moves: the contact sees the way and speed between the two
            f = c.step(float(d.qpos[0]) - zt, float(d.qvel[0]) - vt, h, mass)
        if t >= ts:
            y, ts = (F[-1] if F else 0.0), ts + SENS
        if t >= tl:
            e = goal - y
            integ += e * LOOP
            cur = kp * e + ki * integ + kd * (e - e0) / LOOP if sensor else goal / FORCE_PER_A
            e0, tl = e, tl + LOOP
        belt = BELT * (d.qpos[1] - d.qpos[0]) + 2.0 * (d.qvel[1] - d.qvel[0])
        d.qfrc_applied[0] = belt + (f if own else 0.0)
        d.qfrc_applied[1] = -belt - np.clip(cur, -9, 9) * FORCE_PER_A
        mujoco.mj_step(m, d)
        if not own:
            f = 0.0
            for j in range(d.ncon):
                mujoco.mj_contactForce(m, d, j, f6)
                f += f6[0]
        F.append(f)
    return np.array(F)[int(4 / h)::int(.01 / h)]


rms = lambda f, g: float(np.sqrt(np.mean((f - g) ** 2)))  # noqa: E731

if __name__ == "__main__":
    real = dict(zip((2.5, 5, 10, 15), D["table"]["qdd_rmse"]))
    arm = dict(zip((2.5, 5, 10, 15), D["table"]["ur3e_rmse"]))
    res = {"real_rms": real, "ur3e_rms": arm, "models": {}, "curves": {}}
    ks = np.geomspace(300, 60e3, 40)
    for n, kind in (("our contact", "own"), ("MuJoCo + stiffness", "mj"), ("MuJoCo, default", "default")):
        e = [abs(rms(run(5, kind, k), 5) - real[5]) for k in ks] if kind != "default" else [0]
        k = float(ks[int(np.argmin(e))])
        x = {"k": k if kind != "default" else None, "rms": {}, "mean": {}}
        for g in GAIN:
            f = run(g, kind, k)
            x["rms"][g], x["mean"][g] = rms(f, g), float(f.mean())
            res["curves"][f"{n}|{g}"] = np.round(f, 3).tolist()
        x["error"] = {g: x["rms"][g] / real[g] - 1 for g in GAIN}
        x["mass"] = {p: {g: rms(run(g, kind, k, probe=p), g) for g in GAIN} for p in (.15, .6)}
        res["models"][n] = x
        print(n, "k", x["k"] and round(k), "rms", {g: round(v, 2) for g, v in x["rms"].items()}, "real", real, "error %", {g: round(100 * v) for g, v in x["error"].items()}, "other probe mass", {p: {g: round(v, 2) for g, v in y.items()} for p, y in x["mass"].items()})
    k = res["models"]["our contact"]["k"]
    print("rms against stiffness (5 N, ours):", [(round(q), round(rms(run(5, "own", q), 5), 2)) for q in ks[::5]])
    print("no force sensor, current only:", {g: round(rms(run(g, "own", k, sensor=False), g), 2) for g in GAIN}, "without friction", {g: round(rms(run(g, "own", k, fric=.01), g), 2) for g in GAIN})
    (OUT / "qdd_dataset.json").write_text(json.dumps(res), newline="\n")
