"""Force control on a surface: MuJoCo's contact against the injected contact (robotnode.contact), judged by a published experiment.

A  Pham and Pham (arXiv 1909.04313), a real Denso arm: a PI force controller tuned for 0.17 s on foam is stable on foam (3 N/mm) and hard paper (20) and unstable on
   aluminium (60) and steel (80). Here the same loop: their measured robot (0.0437 s lag, 36 ms delay), sensor filter (73 Hz) and rate (125 Hz), 5 N. Their gains are not
   printed: ours are the PI with that time constant whose zero cancels the lag.
B  The reBot arm in the runner, force mode (10 N down, no force sensor in the loop), coming down on the surface at 0.1 m/s.
PYTHONPATH=robotnode/src:linkmsg/src python tools/force_contact_study.py [A] [B]  ->  docs/design-validation/force_contact.json"""
import json
import sys
from collections import deque
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "robotnode/src"), str(ROOT / "linkmsg/src")]
from robotnode.contact import BodyContact  # noqa: E402

SURF = {"foam": 3e3, "hard paper": 20e3, "aluminium": 60e3, "steel": 80e3}
REAL = {"foam": "stable", "hard paper": "stable", "aluminium": "unstable", "steel": "unstable"}
SOFT = 0.001                   # the impedance that makes MuJoCo's contact a plain spring
TAU, DELAY, FS, FC, GOAL, TC = .0437, .036, 125.0, 73.0, 5.0, .17


def solref(kind, k, inv, h):
    """(solref, solimp) of the surface; inv: the two bodies' inverse weight (MuJoCo's own number), which turns N/m into MuJoCo's units."""
    if kind == "MuJoCo, default":
        return (.02, 1), (.9, .95, .001, .5, 2)
    if kind == "MuJoCo, stiff":
        return (2 * h, 1), (.9, .95, .001, .5, 2)
    return (-k * inv * (1 - SOFT), -1e-6), (SOFT, SOFT, .001, .5, 2)


def normal_force(m, d, geom):
    f, f6 = 0.0, np.zeros(6)
    for i in range(d.ncon):
        if geom in (d.contact[i].geom1, d.contact[i].geom2):
            mujoco.mj_contactForce(m, d, i, f6)
            f += f6[0]
    return f


def loop(kind, k, mass=10.0, h=.001, T=8.0, ti=TAU, gain=1.0, ki=None, kp=None, gap=.0005, full=False):
    """Experiment A: the tool on a slide, held to the robot's lagged and delayed position; the surface's top at z = 0."""
    own = kind == "injected"
    m = mujoco.MjModel.from_xml_string(f"""<mujoco><option timestep="{h}" gravity="0 0 0" integrator="implicitfast"/><worldbody>
      <geom name="top" type="box" size="1 1 .1" pos="0 0 -.1" contype="{0 if own else 1}" conaffinity="{0 if own else 1}" condim="1" priority="1"/>
      <body name="tool" pos="0 0 .02"><joint name="z" type="slide" axis="0 0 1"/><geom type="sphere" size=".02" mass="{mass}" condim="1"/></body></worldbody>
      <actuator><position joint="z" kp="{mass * 400 ** 2}" dampratio="1"/></actuator></mujoco>""")
    if not own:
        m.geom_solref[0], m.geom_solimp[0] = solref(kind, k, float(m.body_invweight0[1, 0]), h)
    d = mujoco.MjData(m)
    c = BodyContact(k=k, m=None, gap=gap)
    d.qpos[0] = x = gap
    ki = gain / (TC * SURF["foam"]) if ki is None else ki
    kp = ki * ti if kp is None else kp
    seen = []
    line, integ, y, cmd, F = deque([x] * int(round(DELAY / h)), int(round(DELAY / h))), x, 0.0, x, []
    every = int(round(1 / FS / h))
    for i in range(int(T / h)):
        f = c.step(float(d.qpos[0]), float(d.qvel[0]), h) if own else normal_force(m, d, 0)
        y += h * 2 * np.pi * FC * (f - y)
        if i % every == 0:
            integ -= ki * (GOAL - y) / FS
            integ = float(np.clip(integ, -.05, .05))
            cmd = integ - kp * (GOAL - y)
            seen.append((i * h, y, float(d.qpos[0])))
        late = line[0]
        line.append(cmd)
        x += h * (late - x) / TAU
        d.ctrl[0] = x
        d.qfrc_applied[0] = f if own else 0.0
        mujoco.mj_step(m, d)
        F.append(f)
    if full:
        return np.array(seen)            # what their computer saw: time, filtered force, height, at 125 Hz
    F = np.array(F)
    a, b = F[int(-2 / h):], F[int(-4 / h):int(-2 / h)]
    return {"swing_n": float(np.ptp(a)), "peak_n": float(F.max()), "stable": bool(np.ptp(a) < .5 or np.ptp(a) < .5 * np.ptp(b)), "F": np.round(F[::max(1, int(.01 / h))], 2).tolist()}


def limit(ti=TAU, gain=1.0):
    """The stiffest surface the loop bears (N/mm), from its open loop (sampling as half a period of delay)."""
    w = np.linspace(1, 200, 200000)
    s = 1j * w
    L = gain / (TC * SURF["foam"]) * (1 + ti * s) / s * np.exp(-s * (DELAY + .5 / FS)) / (1 + TAU * s) / (1 + s / (2 * np.pi * FC))
    p = np.unwrap(np.angle(L))
    return float(1 / abs(L[np.argmax(p < -np.pi)]) / 1e3)


def press(kind, k, loss=0.0, dt=.002, speed_damp=100.0, force=10.0, gap=.02, T=2.5):
    """Experiment B: the reBot's force mode in the runner."""
    import robotnode.runner.mujoco as rm
    from robotnode.config import load
    from robotnode.control import ControllerNode
    from robotnode.link import Bus
    from robotnode.push_test import _body_for
    from robotnode.runner import Runner, make_robot

    quiet = lambda *a: None  # noqa: E731
    cfg = load(ROOT / "examples/rebot_b601_rs/rebot_b601_rs_mit.yaml")
    cfg.runner.dt, cfg.runner.speed, cfg.runner.kind, cfg.controller.kind = dt, 0.0, "mujoco", "teleop"
    cfg.world.objects, cfg.world.ground = [], False
    from robotnode.control.kinematics import Kinematics

    kin = Kinematics(cfg.robot.urdf, cfg.robot.joints, cfg.robot.tip)
    p0, _ = kin.tip_pose(np.asarray(cfg.robot.initial, float))
    old = rm.add_world

    def world(w, c, assets=True):
        old(w, c, assets)
        for b in w.bodies:
            if b.name.endswith("/link6"):
                at = kin.frame_pose(np.asarray(cfg.robot.initial, float), "link6")
                b.add_geom(name="study/tool", type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[.01, 0, 0], pos=(at[1].T @ (p0 - at[0])).tolist(), mass=0, contype=4, conaffinity=4, condim=1)
        on = 0 if kind == "injected" else 4
        w.worldbody.add_geom(name="study/top", type=mujoco.mjtGeom.mjGEOM_BOX, size=[.3, .3, .05], pos=[p0[0], p0[1], p0[2] - .01 - gap - .05], contype=on, conaffinity=on, condim=1, priority=1)

    rm.add_world = world
    try:
        bus = Bus()
        runner = Runner(cfg, make_robot(cfg, quiet), bus=bus, log=quiet)
    finally:
        rm.add_world = old
    node = ControllerNode(cfg, bus=bus, log=quiet)
    r = runner.robot
    m, d = r.m, r.d
    tool, top = m.geom("study/tool").id, m.geom("study/top").id
    if kind != "injected":
        m.geom_solref[top], m.geom_solimp[top] = solref(kind, k, float(m.body_invweight0[m.geom_bodyid[tool], 0]), dt)
    c = BodyContact(k=k, m=None, loss=loss, gap=1.0)
    link = _body_for(r, kin, cfg.robot.tip)
    up, F, Z, t = np.array([0, 0, 1.0]), [], [], []
    zt = p0[2] - gap                                        # the ball's centre when it touches
    runner.run(duration=.3, poll=node.poll)
    node.ctrl.start_task("compliance", mode="force", axes=["z"], wrench=[0, 0, -force, 0, 0, 0], damping=[40, 40, speed_damp, .3, .3, .3])
    for i in range(int(round(T / dt))):
        at = d.geom_xpos[tool].copy()
        z = float(at[2])
        if kind == "injected":
            v, ma = r.point_motion(link, at, up)
            if c.x is None:
                c.gap = z - zt
            f = c.step(z, v, dt, ma)
            _, _, com = r.link_frame(link)
            r.set_wrenches({link: (f * up, np.cross(at - com, f * up))})
        runner.tick()
        node.poll()
        F.append(f if kind == "injected" else normal_force(m, d, top))
        Z.append(zt - z)
        t.append(i * dt)
    F, Z = np.array(F), np.array(Z)
    touch = int(np.argmax(F > 0)) if np.any(F > 0) else 0
    late = slice(int(-.3 / dt), None)
    f_end = float(F[late].mean())
    off = np.nonzero(np.abs(F[touch:] - f_end) > .1 * max(f_end, 1e-9))[0]
    air = (F[touch:] <= 0).astype(int)
    return {"peak_n": float(max(c.peak, F.max())), "end_n": f_end, "depth_mm": float(1e3 * Z[late].mean()), "bounces": int(np.sum(np.diff(air) == 1)), "settle_ms": float(1e3 * dt * off[-1]) if off.size else 0.0,
            "speed_mm_s": float(1e3 * (Z[touch] - Z[touch - 5]) / (5 * dt)) if touch > 5 else None, "mass_kg": r.point_motion(link, d.geom_xpos[tool], up)[1], "t0": touch * dt, "F": np.round(F[max(touch - 5, 0):touch + int(.4 / dt)], 2).tolist()}


KINDS = ("injected", "MuJoCo, measured stiffness", "MuJoCo, default", "MuJoCo, stiff")
if __name__ == "__main__":
    out = ROOT / "docs/design-validation/force_contact.json"
    res = json.loads(out.read_text()) if out.exists() else {}
    want = sys.argv[1:] or ["A", "B"]
    if "A" in want:
        res["A"] = {"limit_n_mm": limit(), "limit_range": [limit(ti, g) for ti in (0.0, TAU) for g in (.8, 1.0, 1.2)], "real": REAL, "rows": []}
        print("the loop's own limit:", round(limit(), 1), "N/mm; range", [round(x, 1) for x in res["A"]["limit_range"]])
        for kind in KINDS:
            for mass in (2.0, 10.0, 30.0):
                row = {s: loop(kind, k, mass) for s, k in SURF.items()}
                right = sum((r["stable"] and REAL[s] == "stable") or (not r["stable"] and REAL[s] == "unstable") for s, r in row.items())
                res["A"]["rows"].append({"model": kind, "mass": mass, "right": right, "surfaces": row})
                print(f"{kind:28s} tool {mass:4.0f} kg  right {right}/4  " + "  ".join(f"{s}: {'stable' if r['stable'] else 'UNSTABLE'} ({r['swing_n']:.1f} N)" for s, r in row.items()), flush=True)
    if "B" in want:
        res["B"] = []
        for kind, loss, dt in (("injected", 0.0, .002), ("injected", 5.0, .002), ("MuJoCo, measured stiffness", 0.0, .002), ("MuJoCo, default", 0.0, .002), ("MuJoCo, stiff", 0.0, .002)):
            for s, k in SURF.items():
                r = press(kind, k, loss, dt)
                res["B"].append({"model": kind, "loss": loss, "dt_ms": dt * 1e3, "surface": s, **r})
                print(f"{kind:28s} loss {loss:g} dt {dt * 1e3:g}  {s:11s}", {a: (round(b, 2) if b is not None else b) for a, b in r.items() if a != "F"}, flush=True)
    out.write_text(json.dumps(res), newline="\n")
