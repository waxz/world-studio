"""An audit of robotnode/codesign.py on the workspace's designs, by another engine (MuJoCo, from the same URDF):
  load    a mass P(q) put on the tool: the joint torques of mj_inverse at 2 m/s^2 up, over the peak: the worst joint must be at 1.00
  press   the static torques with the push F on the tool: the worst joint at 1.00
  stop    the same controller on the full, changing dynamics (mass matrix, Coriolis, weight as the arm moves): its way against stop_way's
PYTHONPATH=robotnode/src:linkmsg/src python tools/codesign_audit.py [samples]"""
import sys
from pathlib import Path

import mujoco as mj
import numpy as np

from robotnode import codesign as cd
from robotnode import drive_arch as da
from robotnode.config import load
from robotnode.control.kinematics import Kinematics
from robotnode.design_tests import even_poses
from robotnode.runner.mujoco import actuator
from robotnode.urdf.mujoco import load_robot

EX = Path(__file__).resolve().parents[1] / "examples"
N = int(sys.argv[1]) if len(sys.argv) > 1 else 60
JOBS = {"rebot_reference/rebot_reference": {}, "rebot_b601_dm/rebot_b601_dm": {"load": .5}, "parol6_mit/parol6_mit": {"load": .3, "zone_min": .1, "zone_max": .35, "speed": .5}, "robots/ur5e_teleop": {"load": 3.0, "zone_min": .3, "zone_max": .8}}


def model(cfg, jr, tip_body_p, load_kg):
    spec = load_robot(Path(cfg.robot.urdf), "fixed")
    spec = spec[0] if isinstance(spec, tuple) else spec
    spec.compiler.fusestatic = False
    spec.option.timestep, spec.option.integrator = 2e-4, mj.mjtIntegrator.mjINT_IMPLICITFAST
    body, p = tip_body_p
    if load_kg:
        b = spec.body(body).add_body(name="load__", pos=p)
        b.mass, b.ipos, b.inertia, b.explicitinertial = load_kg, [0, 0, 0], [1e-9] * 3, True
    m = spec.compile()
    m.geom_contype[:] = m.geom_conaffinity[:] = 0
    m.jnt_limited[:] = 0
    adr = [m.jnt_dofadr[m.joint(j).id] for j in cfg.robot.joints]
    m.dof_armature[:], m.dof_damping[:], m.dof_frictionloss[:] = 0, 0, 0
    m.dof_armature[:] = 1e6                                             # (the hand's fingers: held)
    m.dof_armature[adr] = jr
    m.eq_active0[:] = 0
    return m, mj.MjData(m), np.array(adr)


for name, over in JOBS.items():
    cfg = load(EX / f"{name}.yaml")
    a, j = actuator(cfg), cd.job(over)
    kin = Kinematics(cfg.robot.urdf, list(cfg.robot.joints), cfg.robot.tip)
    jr, pk = np.asarray(a["armature"], float), np.asarray(a["effort_limit"], float)
    kp, kd = (np.asarray(a[k], float) for k in ("kp", "kd"))
    if not np.all(np.isfinite(kp) & np.isfinite(kd)):
        print(name, "no gains"); continue
    # the tool point on the last link MuJoCo knows
    m, d, adr = model(cfg, jr, ("x", [0, 0, 0]), 0)
    last = m.body(int(m.jnt_bodyid[m.joint(cfg.robot.joints[-1]).id])).name
    d.qpos[adr] = 0
    mj.mj_forward(m, d)
    tip0 = kin.tip_pose(np.zeros(len(adr)))[0]
    R = d.body(last).xmat.reshape(3, 3)
    at = R.T @ (tip0 - (d.body(last).xpos))
    Q = even_poses(kin, 1200, 7)
    T = np.array([kin.tip_pose(q)[0] for q in Q])
    r = np.hypot(T[:, 0], T[:, 1])
    Q, T = Q[(r >= j["zone_min"]) & (r <= j["zone_max"])][:N], T[(r >= j["zone_min"]) & (r <= j["zone_max"])][:N]
    wl, wp, fk = [], [], []
    for q, t in zip(Q, T):
        P = da.dyn_payload(kin, q, jr, np.array([0, 0, 1.0]), 2.0, pk)
        ml, dl, _ = model(cfg, jr, (last, at), max(P, 1e-9))
        dl.qpos[adr] = q
        mj.mj_forward(ml, dl)
        fk.append(np.linalg.norm(dl.body("load__").xpos - t))
        use = 0.0
        for up in (2.0, -2.0):                                           # up and down: the worse limits the load
            dl.qacc[:] = 0
            dl.qacc[adr] = da.tip_qdd(kin.jacobian(q), np.array([0, 0, up]))
            mj.mj_inverse(ml, dl)
            use = max(use, np.max(np.abs(dl.qfrc_inverse[adr]) / pk))
        if P > 0:
            wl.append(use)
        F = da.push_capacity(kin.inverse_dynamics(q, 0 * q, 0 * q), kin.jacobian(q)[2], pk, -1.0)     # the reaction pushes the tool down with F: the arm pushes up
        d.qpos[adr], d.qvel[:] = q, 0
        mj.mj_forward(m, d)
        J = np.zeros((3, m.nv))
        mj.mj_jac(m, d, J, None, d.body(last).xpos + d.body(last).xmat.reshape(3, 3) @ at, m.body(last).id)
        if 0 < F < 1e6:
            wp.append(np.max(np.abs(d.qfrc_bias[adr] + F * J[2, adr]) / pk))
    S = cd.Stops(kin, Q, jr, kp, kd, pk)
    ml, dl, _ = model(cfg, jr, (last, at), j["load"])
    s = S.V * j["speed"]
    mine = cd.stop_way(S.M + j["load"] * np.einsum("nki,nkj->nij", S.J, S.J), S.g + j["load"] * 9.81 * S.J[:, 2], S.J, s, kp, kd, pk)
    e, hard = [], [0, 0, 0]
    for k in np.random.default_rng(0).permutation(len(s))[:N * 2]:
        q = Q[S.of[k]]
        dl.qpos[adr], dl.qvel[adr] = q, s[k]
        mj.mj_forward(ml, dl)
        p0, far = dl.body("load__").xpos.copy(), 0.0
        for _ in range(5000):
            mj.mj_forward(ml, dl)
            bias = dl.qfrc_bias[adr]
            grav = kin.inverse_dynamics(dl.qpos[adr], 0 * q, 0 * q) + j["load"] * 9.81 * kin.jacobian(dl.qpos[adr])[2]
            dl.qfrc_applied[adr] = np.clip(kp * (q - dl.qpos[adr]) - kd * dl.qvel[adr] + grav, -pk, pk)
            mj.mj_step(ml, dl)
            far = max(far, np.linalg.norm(dl.body("load__").xpos - p0))
            if far > 1:
                break
        a_, b_ = np.isfinite(mine[k]), far < .5
        if a_ and b_:
            e.append(100 * (mine[k] / far - 1))
        else:
            hard[0 if a_ == b_ else 1 if a_ else 2] += 1
    print(f"{name:32s} tool point off {1e3 * max(fk):.4f} mm | worst joint at the load {np.min(wl):.4f} to {np.max(wl):.4f} | at the push {np.min(wp):.4f} to {np.max(wp):.4f} | stop, {len(e)} compared: % off "
          f"{np.percentile(e, [0, 10, 50, 90, 100]).round(1) if e else '-'}; neither stops {hard[0]}, only ours stops {hard[1]}, only MuJoCo stops {hard[2]}", flush=True)
