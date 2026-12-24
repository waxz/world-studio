"""The studies' arms in MuJoCo: an independent engine for torque, load, cycle and stop. Built from the same URDF of the design (masses, centres, inertia, axes), with the parts on the upper arm and the load as own bodies. Nothing is run here."""
import os
import tempfile
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
import study_core as sc


def model(arm, load=0.0, dt=2e-4, lock=()):
    """(m, d, dof addresses, tip body). lock: joints held by a huge rotor."""
    fd, p = tempfile.mkstemp(suffix=".urdf")
    os.close(fd)
    try:
        sc.do.urdf(arm.d, p)
        t = ET.parse(p)
        r = t.getroot()
        for l in r.findall("link"):                                                       # noqa: E741
            for k in ("visual", "collision"):
                for e in l.findall(k):
                    l.remove(e)
        for j in r.findall("joint"):
            if j.get("type") == "prismatic":
                j.set("type", "fixed")
        s = mj.MjSpec.from_string(ET.tostring(r, encoding="unicode"))
    finally:
        os.unlink(p)
    s.compiler.fusestatic = False
    s.option.timestep, s.option.integrator = dt, mj.mjtIntegrator.mjINT_IMPLICITFAST
    add = lambda b, pos, m: (lambda x: (setattr(x, "mass", m), setattr(x, "ipos", [0, 0, 0]), setattr(x, "inertia", [1e-9] * 3), setattr(x, "explicitinertial", True)))(s.body(b).add_body(name=f"add_{b}", pos=pos))  # noqa: E731
    if load:
        add("gripper_end", [0, 0, 0], load)
    if arm.ch.get("parts"):
        add("link2", [-.118 * arm.d["lu"], 0, -.03], arm.ch["parts"])
    m = s.compile()
    m.jnt_limited[:] = 0
    adr = np.array([m.jnt_dofadr[m.joint(f"joint{i}").id] for i in range(1, 7)])
    m.dof_damping[:] = m.dof_frictionloss[:] = 0
    m.dof_armature[:] = 0
    for j in lock:
        m.dof_armature[adr[j - 1]] = 1e6
    return m, mj.MjData(m), adr, m.body("gripper_end").id


def inverse(M, q, dq, ddq):
    """Joint torques (without rotors)."""
    m, d, a, _ = M
    d.qpos[a], d.qvel[a], d.qacc[a] = q, dq, ddq
    mj.mj_inverse(m, d)
    return d.qfrc_inverse[a].copy()


def motor_torque(arm, M, q, dq, ddq):
    """Torque at the motors with their rotors, from MuJoCo's joint torque."""
    return arm.Gi.T @ inverse(M, q, dq, ddq) + arm.jref * (arm.G @ ddq)


def stop(arm, M, q, vel, lim, load, T=.6):
    """Full changing dynamics: the position controller of the studies at the motors, its torque cut at lim; the tool's largest way (mm). vel: joint speeds. The rotors: their inertia G^T Jm G is put into the joint equations by hand."""
    m, d, a, b = M
    mj.mj_resetData(m, d)
    d.qpos[a], d.qvel[a] = q, vel
    mj.mj_forward(m, d)
    p0, far = d.xpos[b].copy(), 0.0
    J, g = arm.kin.jacobian(q), arm.kin.inverse_dynamics(q, sc.Z6, sc.Z6)
    ff = g + load * sc.G0 * J[2]
    R = arm.G.T @ np.diag(arm.jref) @ arm.G
    full, dt, n = np.zeros((m.nv, m.nv)), m.opt.timestep, 0
    x = np.array(q, float)
    v = np.array(vel, float)
    base = arm.kin.k if isinstance(arm.kin, sc.Sprung) else None                          # a spring: its torque at the present angle
    sp = lambda y: arm.kin.inverse_dynamics(y, sc.Z6, sc.Z6) - base.inverse_dynamics(y, sc.Z6, sc.Z6) if base is not None else sc.Z6  # noqa: E731
    for _ in range(int(T / dt)):
        mj.mj_forward(m, d)
        mj.mj_fullM(m, d, full)
        u = np.clip(ff - arm.K @ (arm.G @ (x - q)) - arm.D @ (arm.G @ v), -lim, lim)
        acc = np.linalg.solve(full[np.ix_(a, a)] + R, arm.G.T @ (u - sp(x)) - d.qfrc_bias[a])
        v = v + dt * acc
        x = x + dt * v
        d.qpos[a], d.qvel[a] = x, v
        w = np.linalg.norm(d.xpos[b] - p0)
        n = 0 if w > far + 1e-7 else n + 1
        far = max(far, w)
        if n > .06 / dt:
            break
    return 1e3 * far
