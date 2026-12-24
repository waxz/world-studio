"""The co-design metrics' equations against two simulators, MuJoCo and Isaac Sim (PhysX), on the same cases in one process. Isaac's Python runs it (it has both).
Every engine gets the same URDF: the arm, its hand's fingers fixed, the load a small ball at the tool point; the drives' rotor inertia, no friction, no contacts.
  model        joint inertia and weight torque: Isaac's own matrices against the equations' (Pinocchio)
  movement     the torques the equations ask for 2 m/s^2 up with the load, put in for 10 ms: the acceleration each simulator gives
               (the torques stay those of the first pose, so a little off 2)
  stop         the controller of robotnode/codesign.py (torque limit and all) from the job's speed: the tool's largest way, all directions of every pose
OMNI_KIT_ACCEPT_EULA=YES PYTHONPATH=robotnode/src:linkmsg/src ~/.venv-isaac/bin/python tools/isaac_check.py [poses] [step in ms]  ->  docs/design-validation/isaac_check.json"""
import json
import os
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import exprec  # noqa: E402
from robotnode import codesign as cd
from robotnode import drive_arch as da
from robotnode.config import load
from robotnode.control.kinematics import Kinematics
from robotnode.design_tests import even_poses
from robotnode.runner.mujoco import actuator

ROOT = Path(__file__).resolve().parents[1]
N, DT = int(sys.argv[1]) if len(sys.argv) > 1 else 12, 1e-3 * float(sys.argv[2]) if len(sys.argv) > 2 else 2e-4
STEPS = round(.01 / DT)                                                    # PhysX's joint speeds jitter by some 0.004 rad/s: the acceleration over 10 ms
SMALL = {"zone_min": .1, "zone_max": .35, "speed": .5}
CASES = [("reBot RS, 2 kg", "rebot_reference/rebot_reference", {}, True), ("reBot RS, empty", "rebot_reference/rebot_reference", {"load": 0}, True), ("reBot DM, 0.5 kg", "rebot_b601_dm/rebot_b601_dm", {"load": .5}, False),
         ("PAROL6, 0.3 kg", "parol6_mit/parol6_mit", {"load": .3, **SMALL}, False), ("UR5e, 3 kg", "robots/ur5e_teleop", {"load": 3.0, "zone_max": .8}, False)]


def urdf(cfg, kg, out):
    """The arm for all three: no shapes, other joints than the arm's fixed, a ball of kg at the tool point."""
    t = ET.parse(cfg.robot.urdf)
    r = t.getroot()
    for k in r.findall("link"):
        for x in k.findall("visual") + k.findall("collision"):
            k.remove(x)
    for j in r.findall("joint"):
        if j.get("name") not in cfg.robot.joints and j.get("type") != "fixed":
            j.set("type", "fixed")
            for x in ("axis", "limit", "mimic", "dynamics"):
                for e in j.findall(x):
                    j.remove(e)
    if kg > 0:
        I = .4 * kg * .02 ** 2
        k = ET.SubElement(r, "link", name="load_ball")
        i = ET.SubElement(k, "inertial")
        ET.SubElement(i, "origin", xyz="0 0 0", rpy="0 0 0"), ET.SubElement(i, "mass", value=repr(kg))
        ET.SubElement(i, "inertia", ixx=repr(I), iyy=repr(I), izz=repr(I), ixy="0", ixz="0", iyz="0")
        j = ET.SubElement(r, "joint", name="load_joint", type="fixed")
        ET.SubElement(j, "parent", link=cfg.robot.tip), ET.SubElement(j, "child", link="load_ball"), ET.SubElement(j, "origin", xyz="0 0 0", rpy="0 0 0")
    t.write(out)
    return out


class Mujoco:
    def __init__(self, path, names, jr):
        import mujoco as mj
        s = mj.MjSpec.from_file(str(path))
        s.option.timestep, s.option.integrator = DT, mj.mjtIntegrator.mjINT_IMPLICITFAST
        self.mj, self.m = mj, s.compile()
        self.d = mj.MjData(self.m)
        self.adr = np.array([self.m.jnt_dofadr[self.m.joint(j).id] for j in names])
        self.m.jnt_limited[:], self.m.dof_damping[:], self.m.dof_frictionloss[:] = 0, 0, 0
        self.m.dof_armature[self.adr] = jr

    def set(self, q, dq):
        self.d.qpos[self.adr], self.d.qvel[self.adr], self.d.qacc_warmstart[:] = q, dq, 0

    def get(self):
        return self.d.qpos[self.adr].copy(), self.d.qvel[self.adr].copy()

    def step(self, tau):
        self.d.qfrc_applied[self.adr] = tau
        self.mj.mj_step(self.m, self.d)


class Isaac:
    def __init__(self, cfg, path, jr, pk):
        import copy

        from robotnode.runner.isaac import IsaacRobot
        c = copy.deepcopy(cfg)
        c.robot.urdf, c.runner.dt, c.sensors, c.world.ground, c.world.objects, c.world.assets = Path(path), DT, [], False, [], []
        c.runner.actuator = dict(kind="pd_dc_motor", kp=0.0, kd=0.0, armature=[float(x) for x in jr], friction=0.0, damping=0.0, effort_limit=[float(x) for x in pk])
        self.r = IsaacRobot(c, lambda *a: None)
        L = np.tile(np.array([-50.0, 50.0], np.float32), (1, self.r.nd, 1))
        self.r.av.set_dof_limits(L, self.r.idx)                           # no end stops, as in the other two: near one, a stop would be the hit, not the brake

    def set(self, q, dq):
        a = self.r
        a.av.set_dof_positions(a._full(q), a.idx), a.av.set_dof_velocities(a._full(dq), a.idx)

    def get(self):
        return self.r._q()

    def step(self, tau):
        a = self.r
        a.av.set_dof_actuation_forces(a._full(tau), a.idx)
        a.t += a.dt
        a.physx.update_simulation(a.dt, a.t)

    def matrices(self):
        a, i = self.r, self.r.ids
        M = np.asarray(a.av.get_generalized_mass_matrices(), float).squeeze()
        k = len(M) - a.nd                                                 # (the base's six rows first, where PhysX gives them)
        return M[np.ix_(i + k, i + k)], np.asarray(a.av.get_gravity_compensation_forces(), float).reshape(-1)[-a.nd:][i]


def stop(sim, kin, q0, dq0, kp, kd, pk):
    sim.set(q0, dq0)
    p0, far, since, z = kin.tip_pose(q0)[0], 0.0, 0.0, 0 * q0
    while since < .06 and far < 1:
        q, dq = sim.get()
        sim.step(np.clip(kp * (q0 - q) - kd * dq + kin.inverse_dynamics(q, z, z), -pk, pk))
        d = float(np.linalg.norm(kin.tip_pose(sim.get()[0])[0] - p0))
        far, since = (d, 0.0) if d > far + 1e-7 else (far, since + DT)
    return far


def main(REC):
    rows, out, tmp = [], {}, Path(os.environ.get("TMPDIR", "/tmp")) / "isaac_check"
    tmp.mkdir(exist_ok=True)
    for name, f, over, full in CASES:
        t0, cfg, j = time.time(), load(ROOT / f"examples/{f}.yaml"), cd.job(over)
        if full:
            cfg.runner.actuator["current"] = 1.0
        a, names = actuator(cfg), list(cfg.robot.joints)
        jr, pk, kp, kd = (np.asarray(a[k], float) for k in ("armature", "effort_limit", "kp", "kd"))
        p = urdf(cfg, j["load"], tmp / f"{Path(f).name}_{j['load']:g}.urdf")
        kin, z = Kinematics(p, names, cfg.robot.tip), np.zeros(len(names))
        sims = {"MuJoCo": Mujoco(p, names, jr), "Isaac": Isaac(cfg, p, jr, pk)}
        Q = even_poses(kin, 600, 7)
        r = np.array([np.hypot(*kin.tip_pose(q)[0][:2]) for q in Q])
        Q = Q[(r >= j["zone_min"]) & (r <= j["zone_max"])]
        Q = np.array([q for q in Q if np.linalg.svd(kin.jacobian(q), compute_uv=False)[-1] > .02 and (np.abs(kin.inverse_dynamics(q, z, z)) < pk).all()][:N])
        E = dict(inertia_pct=[], weight_pct=[], accel={n: [] for n in sims})
        for q in Q:
            sims["Isaac"].set(q, z)
            M, g = kin.mass_matrix(q), kin.inverse_dynamics(q, z, z)
            Mi, gi = sims["Isaac"].matrices()
            Mi = Mi - np.diag(jr) if np.abs(np.diag(Mi) - np.diag(M) - jr).max() < np.abs(np.diag(Mi) - np.diag(M)).max() else Mi       # (with or without the rotors)
            E["inertia_pct"].append(100 * np.abs(Mi - M).max() / np.abs(M).max()), E["weight_pct"].append(100 * np.abs(gi - g).max() / np.abs(g).max())
            J = kin.jacobian(q)
            dd = da.tip_qdd(J, np.array([0, 0, 2.0]))
            tau = (M + np.diag(jr)) @ dd + g
            for n, s in sims.items():
                s.set(q, z)
                for _ in range(STEPS):
                    s.step(tau)
                E["accel"][n].append(float((J[:3] @ s.get()[1])[2] / (STEPS * DT)))
        S = cd.Stops(kin, Q, jr, kp, kd, pk)
        V = S.V * j["speed"]
        W = {"equation": 1e3 * cd.stop_way(S.M, S.g, S.J, V, kp, kd, pk)} | {n: 1e3 * np.array([stop(s, kin, Q[i], v, kp, kd, pk) for i, v in zip(S.of, V)]) for n, s in sims.items()}
        ok = np.all([w < 500 for w in W.values()], axis=0)
        pc = lambda x, y: np.percentile(100 * (W[x][ok] / W[y][ok] - 1), [0, 10, 50, 90, 100]).round(1).tolist()  # noqa: E731
        o = dict(poses=len(Q), stops=int(len(ok)), left_out={n: int((w >= 500).sum()) for n, w in W.items()}, inertia_worst_pct=float(max(E["inertia_pct"])), weight_worst_pct=float(max(E["weight_pct"])),
                 accel={n: [float(min(v)), float(np.median(v)), float(max(v))] for n, v in E["accel"].items()}, stop_p50={n: float(np.percentile(w[ok], 50)) for n, w in W.items()}, stop_p90={n: float(np.percentile(w[ok], 90)) for n, w in W.items()},
                 isaac_vs_mujoco_pct=pc("Isaac", "MuJoCo"), equation_vs_isaac_pct=pc("equation", "Isaac"), equation_vs_mujoco_pct=pc("equation", "MuJoCo"), ways_mm={n: w.round(3).tolist() for n, w in W.items()}, seconds=round(time.time() - t0))
        out[name] = o
        E_ = [list(cd.directions(kin.tip_pose(q)[0])) for q in Q]
        for k, (i, v) in enumerate(zip(S.of, S.V)):
            e = kin.jacobian(Q[i])[:3] @ v
            rows.append((name, int(i), ("out", "in", "left", "right", "up", "down")[int(np.argmax([e @ x for x in E_[i]]))], *[float(w[k]) for w in W.values()], *Q[i][:6]))
        print("@@", name, json.dumps({k: v for k, v in o.items() if k != "ways_mm"}), flush=True)
    (ROOT / "docs/design-validation/isaac_check.json").write_text(json.dumps(dict(step_ms=1e3 * DT, cases=out), indent=1), newline="\n")
    C = list(zip(*rows))
    REC.table("stops", dict(case=np.array(C[0]), pose=np.array(C[1]), direction=np.array(C[2]), equation_mm=np.array(C[3]), mujoco_mm=np.array(C[4]), isaac_mm=np.array(C[5]), isaac_vs_mujoco_pct=100 * (np.array(C[5]) / np.array(C[4]) - 1), equation_vs_isaac_pct=100 * (np.array(C[3]) / np.array(C[5]) - 1), **{f"q{j + 1}": np.array(C[6 + j]) for j in range(6)}),
              units=dict(equation_mm="mm", mujoco_mm="mm", isaac_mm="mm", isaac_vs_mujoco_pct="%", equation_vs_isaac_pct="%", **{f"q{j + 1}": "rad" for j in range(6)}),
              about=dict(case="arm and load", pose="number of the pose", direction="direction of the tool's speed", equation_mm="stop by the equation", mujoco_mm="stop in MuJoCo", isaac_mm="stop in Isaac Sim (PhysX)", isaac_vs_mujoco_pct="Isaac Sim against MuJoCo", equation_vs_isaac_pct="equation against Isaac Sim", **{f"q{j + 1}": f"angle of joint {j + 1}" for j in range(6)}), note="One row a stop: the same start in all three.")
    for k, n in (("equation_mm", "equation"), ("mujoco_mm", "MuJoCo"), ("isaac_mm", "Isaac Sim")):
        REC.metric(f"p90_{k}", "stops", k, "p90", by="case", unit="mm", label=f"Stop, 90 % of the stops, {n}")
    REC.metric("isaac_mujoco", "stops", "isaac_vs_mujoco_pct", "median", by="case", unit="%", label="Isaac Sim against MuJoCo, typical"), REC.metric("isaac_mujoco_min", "stops", "isaac_vs_mujoco_pct", "min", by="case", unit="%", label="Isaac Sim against MuJoCo, lowest"), REC.metric("isaac_mujoco_max", "stops", "isaac_vs_mujoco_pct", "max", by="case", unit="%", label="Isaac Sim against MuJoCo, highest")
    REC.metric("equation_isaac", "stops", "equation_vs_isaac_pct", "median", by="case", unit="%", label="Equation against Isaac Sim, typical")
    REC.chart("scatter", "stops", x="mujoco_mm", y="isaac_mm", by="case", title="The same stop in two simulators"), REC.chart("curve", "stops", y="equation_vs_isaac_pct", by="case", title="Equation against Isaac Sim, every stop"), REC.chart("bars", metric="isaac_mujoco", title="Isaac Sim against MuJoCo, typical stop")
    REC.finding("Single directions of few poses, joint end stops off: not the page's 90 % value.")


if __name__ == "__main__":
    from robotnode import actuator_library as lib_
    with exprec.run("isaac-mujoco-equation", question="Do the equations, MuJoCo and Isaac Sim give the same stop distance?", inputs=sorted({ROOT / f"examples/{f}.yaml" for _, f, _, _ in CASES}) + [lib_.FILE],
                    settings=dict(cases=[dict(name=n, config=f, job=o, full_peak=p) for n, f, o, p in CASES], poses=N, pose_seed=7, step_s=DT)) as REC_:
        main(REC_)
    print("@@ done", flush=True)
    os._exit(0)                                                            # (Isaac Sim's own shutdown can hang)
