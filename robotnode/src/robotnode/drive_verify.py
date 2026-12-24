"""Check the drive-architecture numbers (robotnode/drive_arch.py) against physics computed another way.

drive_arch works on Pinocchio's rigid-body model with closed-form formulas. Here every headline number is found again without them:

    model        Pinocchio's mass matrix (with the rotors' reflected inertia), gravity torque and tip Jacobian against MuJoCo's, a separate
                 implementation compiled from the same URDF
    static hold  MuJoCo, simulated: a torque-limited servo (gravity feed-forward + PD, clipped at the rated torque) holds the pose while a constant
                 push acts on the tip; the largest push it holds without the arm running away, found by bisection
    payload      MuJoCo: a point mass at the tip; the joint torque its inverse dynamics needs for the tip to accelerate, the largest mass within the limits
                 by bisection; then forward dynamics with that torque gives the tip acceleration back
    back-drive   MuJoCo, simulated: the drives unpowered with the weight carried (no gravity), each joint's back-drive torque as dry friction
                 (frictionloss); the smallest push, and twist, that moves the tip, by bisection
    tip mass     MuJoCo, simulated: a short force impulse on the tip at rest, m = F dt / (u . v)
    contact      two masses meeting through a spring, integrated numerically: the peak force
    monitor      the torque each joint feels from the predicted push (MuJoCo's own projection of a force at a point) against its threshold
    clamp        MuJoCo, simulated: the arm moving down at speed meets a body spring under the tool; the drives push with their most until the
                 simulated monitor (joint torque over threshold) trips, then stop after the reaction time, the back-drive friction as dry friction;
                 the peak body force, and the force left: the push along -u that back-drives the arm, by bisection

Each check gives the model's value, the independent one and their relative difference; a check passes within its tolerance.
"""
from __future__ import annotations

import numpy as np

from robotnode.mechanism import read

TOL = {"model": 1e-6, "static hold": 0.01, "payload": 0.02, "payload accel": 0.01, "back-drive push": 0.02, "back-drive twist": 0.02,
       "tip mass": 0.02, "contact": 0.01, "monitor": 0.01, "clamp peak": 0.03, "clamp left": 0.02}


def mujoco_arm(urdf, joints, jref=None, tip_body=None, tip_off=None, servo=False):
    """The arm in MuJoCo, every joint not in `joints` welded (a gripper's fingers), the rotors' reflected inertia as joint armature; with tip_body, a
    massless body at tip_off on it for a payload (its mass set per test). servo: an actuator servo/<joint> on every joint, its gains 0."""
    import mujoco

    from robotnode.urdf.mujoco import load_robot

    mech = read(urdf)
    if mech.couplings or mech.loops:
        raise ValueError(f"{urdf}: the drive check welds every joint the config does not drive: not for coupled motors or closed loops")
    spec = load_robot(urdf, "fixed")[0]
    spec.compiler.fusestatic = False      # keep the payload body (a body without a joint would be merged into its parent)
    gone = {j.name for j in spec.joints if j.name not in joints}
    for e in [e for e in spec.equalities if e.name1 in gone or e.name2 in gone]:   # a mimic between fingers: the fingers are welded
        spec.delete(e)
    for j in [j for j in spec.joints if j.name in gone]:
        spec.delete(j)
    if jref is not None:
        for j, a in zip(joints, jref):
            spec.joint(j).armature = float(a)
    if tip_body is not None:
        b = spec.body(tip_body).add_body(name="__payload", pos=[float(x) for x in tip_off], mass=1e-9, inertia=[1e-12, 1e-12, 1e-12])
        b.ipos = [0.0, 0.0, 0.0]          # the point mass at the body's origin, the tip (not left where the compiler would put it)
        b.explicitinertial = True
    for j in joints if servo else ():
        spec.add_actuator(name=f"servo/{j}", target=j, trntype=mujoco.mjtTrn.mjTRN_JOINT, gaintype=mujoco.mjtGain.mjGAIN_FIXED, biastype=mujoco.mjtBias.mjBIAS_AFFINE)
    m = spec.compile()
    # only the drives may hold the arm: no self-collision, no joint limits (a pose near a limit would lean on it), no friction or damping from the URDF
    m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT | mujoco.mjtDisableBit.mjDSBL_LIMIT
    m.dof_frictionloss[:] = 0.0
    m.dof_damping[:] = 0.0
    return m, mujoco.MjData(m), np.array([m.jnt_dofadr[m.joint(j).id] for j in joints]), np.array([m.jnt_qposadr[m.joint(j).id] for j in joints])


class _Arm:
    """MuJoCo's view of the arm: the tip as a point fixed on the body of the tip frame's joint, a payload body there."""

    def __init__(self, kin, urdf, joints, jref, servo=False):
        import mujoco

        self.mj = mujoco
        self.kin = kin
        self.n = len(joints)
        m, d, dof, adr = mujoco_arm(urdf, joints, jref)
        fr = kin.model.frames[kin.tip]
        name = m.body(m.jnt_bodyid[m.joint(kin.model.names[fr.parentJoint]).id]).name
        q0 = np.zeros(self.n)
        d.qpos[adr] = q0
        mujoco.mj_forward(m, d)
        bid = m.body(name).id
        off = d.xmat[bid].reshape(3, 3).T @ (kin.tip_pose(q0)[0] - d.xpos[bid])
        self.m, self.d, self.dof, self.adr = mujoco_arm(urdf, joints, jref, name, off, servo)
        self.body, self.off, self.pay = self.m.body(name).id, off, self.m.body("__payload").id

    def set(self, q, qd=None):
        d = self.d
        d.qpos[:] = 0
        d.qvel[:] = 0
        d.qpos[self.adr] = q
        if qd is not None:
            d.qvel[self.dof] = qd
        d.qacc[:] = 0
        d.qfrc_applied[:] = 0
        d.xfrc_applied[:] = 0
        self.mj.mj_forward(self.m, d)

    def tip(self):
        R = self.d.xmat[self.body].reshape(3, 3)
        return self.d.xpos[self.body] + R @ self.off

    def jac(self):
        jp, jr = np.zeros((3, self.m.nv)), np.zeros((3, self.m.nv))
        self.mj.mj_jac(self.m, self.d, jp, jr, self.tip(), self.body)
        return jp[:, self.dof], jr[:, self.dof]

    def mass(self):
        out = np.zeros((self.n, self.n))
        for k, i in enumerate(self.dof):
            e = np.zeros(self.m.nv)
            e[i] = 1.0
            r = np.zeros(self.m.nv)
            self.mj.mj_mulM(self.m, self.d, r, e)
            out[:, k] = r[self.dof]
        return out

    def ext(self, force=None, torque=None):
        """The joint torque a force and a moment at the tip put on the joints (MuJoCo's mj_applyFT)."""
        q = np.zeros(self.m.nv)
        self.mj.mj_applyFT(self.m, self.d, np.zeros(3) if force is None else np.asarray(force, float), np.zeros(3) if torque is None else np.asarray(torque, float),
                           self.tip(), self.body, q)
        return q[self.dof]


def _bisect(ok, lo, hi, iters=24):
    """The largest x in [lo, hi] with ok(x) (ok monotone: true below, false above)."""
    if not ok(lo):
        return lo
    if ok(hi):
        return hi
    for _ in range(iters):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if ok(mid) else (lo, mid)
    return 0.5 * (lo + hi)


def _rel(a, b):
    a, b = float(a), float(b)
    if not (np.isfinite(a) and np.isfinite(b)):
        return 0.0 if a == b else float("inf")
    s = max(abs(a), abs(b))
    return 0.0 if s < 1e-12 else abs(a - b) / s


# ---- the simulations ---------------------------------------------------------------------------------------------------------------
def sim_hold(arm: _Arm, q0, push, lim, t=2.0, ramp=0.6, dt=2e-4, kp=None) -> bool:
    """A constant push (N, a 3-vector) on the tip; a servo holds q0 with gravity feed-forward and PID, every joint's torque clipped at lim (the integral
    held inside the limit: no wind-up). The integral removes the servo's sag, so the arm is held at q0 itself, the pose the formula is about, whenever
    the torque it needs there is within the limits. The push comes on smoothly over `ramp` s, as a load is put on in a hold test: a step would jolt the
    arm and ask more than the static torque for a moment. Held: back at q0 and at rest at the end; not held: a clipped joint gives way, or the error stays."""
    mj, m, d = arm.mj, arm.m, arm.d
    old = m.opt.timestep
    m.opt.timestep = dt
    arm.set(q0)
    M = arm.mass()
    w = 2 * np.pi * 25.0                                  # 25 Hz per joint: stiff, stable at dt
    kp = np.diag(M) * w ** 2 if kp is None else np.asarray(kp, float)
    kd = 2.0 * 0.9 * np.sqrt(kp * np.diag(M))
    ki = kp * w / 5.0
    lim = np.asarray(lim, float)
    integ = np.zeros(arm.n)
    held = True
    push = np.asarray(push, float)
    for k in range(int(t / dt)):
        mj.mj_forward(m, d)
        q, qd = d.qpos[arm.adr], d.qvel[arm.dof]
        g = (d.qfrc_bias - d.qfrc_spring)[arm.dof]        # gravity (+ Coriolis) of the arm as it is, less what the URDF's springs carry
        f = 0.5 - 0.5 * np.cos(np.pi * min(1.0, k * dt / ramp))
        e = q0 - q
        integ = np.clip(integ + ki * e * dt, -2 * lim, 2 * lim)
        tau = np.clip(g + kp * e - kd * qd + integ, -lim, lim)
        d.qfrc_applied[:] = 0
        d.qfrc_applied[arm.dof] = tau + arm.ext(force=f * push)
        mj.mj_step(m, d)
        if np.max(np.abs(d.qpos[arm.adr] - q0)) > 0.2:
            held = False
            break
    if held:
        held = bool(np.max(np.abs(d.qvel[arm.dof])) < 1e-3 and np.max(np.abs(d.qpos[arm.adr] - q0)) < 2e-3)
    m.opt.timestep = old
    return held


def sim_breakaway(arm: _Arm, q0, B, force=None, torque=None, t=0.1, dt=2e-4, vtol=1e-6) -> bool:
    """The drives off with the weight carried (gravity off), each joint's back-drive torque B as dry friction; a constant push (or twist) on the tip.
    True when a joint gives way within t (its speed past vtol rad/s). vtol 1e-6: a heavy joint (a UR5e's shoulder, ~4 kg m^2) pushed just past
    its friction speeds up slowly, and 1e-4 rad/s in 0.1 s read its breakaway ~10 % high; below 1e-6 the solver's own noise trips it."""
    mj, m, d = arm.mj, arm.m, arm.d
    old = (m.opt.timestep, m.opt.gravity.copy(), m.dof_frictionloss.copy(), m.dof_damping.copy(), m.opt.noslip_iterations, m.dof_solimp.copy(), m.dof_solref.copy(), m.opt.disableflags)
    m.opt.disableflags |= mj.mjtDisableBit.mjDSBL_SPRING   # (the springs' pull is part of the weight that is carried)
    m.opt.timestep, m.opt.gravity[:] = dt, 0.0
    m.opt.noslip_iterations = 100                # dry friction that sticks: MuJoCo's soft constraint would let a joint creep below its friction
    m.dof_solimp[:] = [0.9999, 0.9999, 0.001, 0.5, 2.0]
    m.dof_solref[:] = [2 * dt, 1.0]
    m.dof_frictionloss[:] = 0.0
    m.dof_frictionloss[arm.dof] = B
    m.dof_damping[:] = 0.0
    arm.set(q0)
    moved = False
    for k in range(int(t / dt)):
        d.qfrc_applied[:] = 0
        d.qfrc_applied[arm.dof] = arm.ext(force=force, torque=torque)
        mj.mj_step(m, d)
        if k > 20 and np.max(np.abs(d.qvel[arm.dof])) > vtol:      # stuck joints stay at rest (hard dry friction); a joint that gives speeds up
            moved = True
            break
    m.opt.timestep, m.opt.gravity[:] = old[0], old[1]
    m.dof_frictionloss[:] = old[2]
    m.dof_damping[:] = old[3]
    m.opt.noslip_iterations = old[4]
    m.dof_solimp[:] = old[5]
    m.dof_solref[:] = old[6]
    m.opt.disableflags = old[7]
    return moved


def sim_tip_mass(arm: _Arm, q0, u, F=1.0, t=1e-3, dt=1e-5) -> float:
    """The apparent mass along u: a short push F along u on the tip at rest, gravity off, no friction; m = F t / (u . v_tip)."""
    mj, m, d = arm.mj, arm.m, arm.d
    old = (m.opt.timestep, m.opt.gravity.copy(), m.dof_frictionloss.copy())
    m.opt.timestep, m.opt.gravity[:] = dt, 0.0
    m.dof_frictionloss[:] = 0.0
    arm.set(q0)
    for _ in range(int(round(t / dt))):
        d.qfrc_applied[:] = 0
        d.qfrc_applied[arm.dof] = arm.ext(force=F * np.asarray(u, float))
        mj.mj_step(m, d)
    mj.mj_forward(m, d)
    Jv, _ = arm.jac()
    v = float(np.asarray(u) @ (Jv @ d.qvel[arm.dof]))
    m.opt.timestep, m.opt.gravity[:] = old[0], old[1]
    m.dof_frictionloss[:] = old[2]
    return F * t / v if v > 0 else float("inf")


def sim_clamp(arm: _Arm, q0, u, speed, k, f_drive, threshold, reaction, B, dt=1e-5, t_max=0.25) -> dict:
    """The clamp of drive_arch.clamp_event, simulated on the whole arm: the joints start moving as a force along u moves them, at `speed` along u; a
    body spring k (N/m) under the tool from the start point on; the drives cancel the arm's weight (and Coriolis) and push back along u as hard as the body
    pushes (the speed held), at most f_drive, until the monitor, the largest joint torque from the body's force over its threshold, trips, and `reaction`
    s after that only carry the arm, the joints' back-drive torque B now dry friction. Returns the peak body force and the times."""
    mj, m, d = arm.mj, arm.m, arm.d
    old = (m.opt.timestep, m.dof_frictionloss.copy(), m.opt.noslip_iterations, m.dof_solimp.copy(), m.dof_solref.copy())
    m.opt.timestep = dt
    m.opt.noslip_iterations = 100
    m.dof_solimp[:] = [0.9999, 0.9999, 0.001, 0.5, 2.0]
    m.dof_solref[:] = [2 * dt, 1.0]
    m.dof_frictionloss[:] = 0.0
    u = np.asarray(u, float)
    th = np.where(np.asarray(threshold, float) > 0, np.asarray(threshold, float), np.inf)
    arm.set(q0)
    Jv, _ = arm.jac()
    a = Jv.T @ u
    w = np.linalg.solve(arm.mass(), a)
    arm.set(q0, speed * w / float(a @ w))
    p0 = arm.tip().copy()
    peak, t_det, t_stop, t = 0.0, None, None, 0.0
    trace, step = [], 0
    while t < t_max:
        mj.mj_forward(m, d)
        x = float((arm.tip() - p0) @ u)
        F = k * max(0.0, x)
        Jv, _ = arm.jac()
        vel = float(u @ (Jv @ d.qvel[arm.dof]))
        peak = max(peak, F)
        if step % 20 == 0:
            trace.append((t, F))
        step += 1
        tau_b = arm.ext(force=-F * u)
        if t_det is None and np.max(np.abs(tau_b) / th) >= 1.0:
            t_det, t_stop = t, t + reaction
        stopped = t_stop is not None and t >= t_stop
        if stopped and m.dof_frictionloss[arm.dof[0]] == 0.0 and np.any(B > 0):
            m.dof_frictionloss[arm.dof] = B
        if t > 1e-4 and vel <= 0.0 or (t_det is None and t > 0.05 and vel <= 1e-3 * speed):
            break
        d.qfrc_applied[:] = 0
        d.qfrc_applied[arm.dof] = d.qfrc_bias[arm.dof] + tau_b + (0.0 if stopped else arm.ext(force=min(F, max(f_drive, 0.0)) * u))
        mj.mj_step(m, d)
        t += dt
    m.opt.timestep, m.opt.noslip_iterations = old[0], old[2]
    m.dof_frictionloss[:] = old[1]
    m.dof_solimp[:] = old[3]
    m.dof_solref[:] = old[4]
    trace.append((t, F))
    return {"peak": peak, "t_detect": t_det, "t_stop": t_stop, "trace": trace}


def ode_contact_peak(m_robot, speed, k, m_body, steps=40000) -> float:
    """Two masses meeting through a spring (the robot at speed, the body region at rest), integrated: the peak spring force."""
    w = np.sqrt(k * (1 / m_robot + 1 / m_body))
    dt = (np.pi / w) / steps * 1.5
    x1 = x2 = 0.0
    v1, v2, peak = float(speed), 0.0, 0.0
    for _ in range(steps):
        f = k * max(0.0, x1 - x2)
        v1 -= f / m_robot * dt
        v2 += f / m_body * dt
        x1 += v1 * dt
        x2 += v2 * dt
        peak = max(peak, f)
    return peak


def payload_mujoco(arm: _Arm, q0, u, accel, lim, m_hi=50.0):
    """The largest point mass at the tip the joints carry while the tip accelerates at accel along +u and -u from rest (the worse), MuJoCo's inverse
    dynamics with the mass on the tip body; and the tip acceleration forward dynamics gives back with that torque."""
    mj, m, d = arm.mj, arm.m, arm.d
    b = arm.pay
    lim = np.asarray(lim, float)

    def need(mass, sgn):
        m.body_mass[b] = max(mass, 1e-9)
        arm.set(q0)
        Jv, Jw = arm.jac()
        J = np.vstack([Jv, Jw])
        acc = sgn * accel * np.asarray(u, float)          # the tip's linear acceleration first, then no turning in the joints left over (MuJoCo's Jacobians)
        U_, s_, Vt_ = np.linalg.svd(Jv, full_matrices=False)
        Pv = (Vt_.T * np.where(s_ > 1e-9, 1 / np.maximum(s_, 1e-300), 0.0)) @ U_.T
        Nv = np.eye(arm.n) - Pv @ Jv
        q1 = Pv @ acc
        U_, s_, Vt_ = np.linalg.svd(Jw @ Nv, full_matrices=False)
        qdd = q1 + Nv @ ((Vt_.T * np.where(s_ > 1e-9, 1 / np.maximum(s_, 1e-300), 0.0)) @ U_.T) @ (-(Jw @ q1))
        d.qacc[:] = 0
        d.qacc[arm.dof] = qdd
        mj.mj_inverse(m, d)
        return d.qfrc_inverse[arm.dof].copy(), qdd

    best, back = np.inf, None
    for sgn in (1.0, -1.0):
        tau0, _ = need(0.0, sgn)
        if np.any(np.abs(tau0) > lim):
            best = 0.0
            continue
        mm = _bisect(lambda x: bool(np.all(np.abs(need(x, sgn)[0]) <= lim)), 0.0, m_hi, iters=30)
        if mm < best:
            best = mm
            tau, _ = need(mm, sgn)
            m.body_mass[b] = max(mm, 1e-9)
            arm.set(q0)
            d.qfrc_applied[arm.dof] = tau
            mj.mj_forward(m, d)
            Jv, _ = arm.jac()
            back = (float(sgn * np.asarray(u) @ (Jv @ d.qacc[arm.dof])), accel)
    m.body_mass[b] = 1e-9
    return best, back


# ---- the checks --------------------------------------------------------------------------------------------------------------------
def verify(kin, urdf, joints, d: dict, poses, accel=2.0, detect=None, rotor_drag=0.02, contact=None, speed=0.5, dirs=("z",), sim=True, clamp=None) -> dict:
    """The checks for one design at the given poses. d: per joint jref (armature), friction, ratio, efficiency, rated (N m). Returns {rows, checks}: a row
    per check and pose (model, independent, relative difference, pass), and per check the worst difference and whether all passed."""
    import mujoco

    from robotnode import drive_arch as da

    n = len(joints)
    jref = np.asarray(d["jref"], float)
    lim = np.asarray(d["rated"], float)
    lim_pk = np.asarray(d.get("peak", d["rated"]), float)
    B = da.backdrive_torque(d["friction"], d.get("ratio"), d.get("efficiency"), rotor_drag)
    det = detect or {"noise": 0.01, "sigma": 3.0, "unc": 0.3}
    C = {**da.CONTACT, **(contact or {})}
    arm = _Arm(kin, urdf, joints, jref)
    # a payload body on the tip's body, at the tip point (mass set per test)
    rows = []
    traces = []

    def add(check, pose, model, indep, how):
        e = _rel(model, indep)
        rows.append({"check": check, "pose": pose, "model": float(model), "independent": float(indep), "rel": e, "ok": bool(e <= TOL[check]), "how": how})

    for p, q in enumerate(np.atleast_2d(np.asarray(poses, float))):
        arm.set(q)
        # the model itself
        Mp = kin.mass_matrix(q) + np.diag(jref)
        add("model", p, float(np.abs(Mp).max()), float(np.abs(Mp).max()) + float(np.abs(arm.mass() - Mp).max()), "mass matrix with the rotors' inertia: Pinocchio vs MuJoCo")
        g = kin.inverse_dynamics(q, np.zeros(n), np.zeros(n))
        th = da.detect_torque(B, d.get("ratio"), det["noise"], det["sigma"], det["unc"], d.get("efficiency"), g)     # the monitor's threshold at this pose
        add("model", p, float(np.abs(g).max()), float(np.abs(g).max()) + float(np.abs(arm.d.qfrc_bias[arm.dof] - g).max()), "gravity torque: Pinocchio vs MuJoCo")
        J = kin.jacobian(q)
        Jv, Jw = arm.jac()
        add("model", p, float(np.abs(J).max()), float(np.abs(J).max()) + float(max(np.abs(Jv - J[:3]).max(), np.abs(Jw - J[3:]).max())), "tip Jacobian: Pinocchio vs MuJoCo")
        for dn in dirs:
            u = da.direction(dn)
            a = J[:3].T @ u
            # static hold within the rated torque, the worse sense of the push
            cap = min(da.push_capacity(g, a, lim, 1.0), da.push_capacity(g, a, lim, -1.0))
            if sim and np.isfinite(cap):
                sims = []
                for s in (1.0, -1.0):
                    hi = max(4.0 * cap, 1.0) if cap > 0 else 1.0
                    sims.append(_bisect(lambda F: sim_hold(arm, q, s * F * u, lim), 0.0, hi, iters=14))
                add("static hold", p, cap, min(sims), f"push along ±{dn} held at rated torque: closed form vs a clipped servo in MuJoCo")
            # dynamic payload
            if sim:
                for L_, word in ((lim, "rated"), (lim_pk, "peak")) if np.any(np.abs(lim_pk - lim) > 1e-9) else ((lim, "rated"),):
                    mp = da.dyn_payload(kin, q, jref, u, accel, L_, g)
                    ms, back = payload_mujoco(arm, q, u, accel, L_)
                    add("payload", p, min(mp, 50.0), ms, f"payload accelerating {accel:g} m/s² along ±{dn} at the {word} torque: closed form vs MuJoCo inverse dynamics with the mass on the tip")
                    if back:
                        add("payload accel", p, back[1], back[0], "the tip acceleration MuJoCo's forward dynamics gives with that torque")
            # tip mass
            mt = da.analyse(kin, q, jref, None, u)["mass"]["total"]
            if mt:
                msim = sim_tip_mass(arm, q, u) if sim else mt
                add("tip mass", p, mt, msim, f"apparent mass along {dn}: 1/(u Jv M⁻¹ Jvᵀ u) vs a force impulse in MuJoCo")
                add("contact", p, float(da.impact_force(mt, speed, C["k"], C["m"])), ode_contact_peak(msim, speed, C["k"], C["m"]),
                    f"transient contact at {speed:g} m/s (ISO/TS 15066, k {C['k']:g} N/m, m {C['m']:g} kg): v√(kμ) vs integrated masses and spring")
        # back-drive: the easiest push and twist over the sphere, and the hardest twist
        U = np.vstack([da.sphere_dirs(120), *da.hardest_dirs(J[:3], B), *da.hardest_dirs(J[3:], B), *da.hardest_dirs(J[:3], th)])
        fb, _ = da.breakaway(U @ J[:3], B)
        mb, _ = da.breakaway(U @ J[3:], B)
        for name, vals, side in (("back-drive push", fb, "force"), ("back-drive twist", mb, "torque")):
            for which, k in (("easiest", int(np.nanargmin(np.where(np.isfinite(vals), vals, np.nan)))), ("hardest", int(np.nanargmax(np.where(np.isfinite(vals), vals, np.nan))))):
                if side == "force" and which == "hardest":
                    continue
                val, u = float(vals[k]), U[k]
                if sim:
                    kw = (lambda F: {"force": F * u}) if side == "force" else (lambda F: {"torque": F * u})
                    found = _bisect(lambda F: not sim_breakaway(arm, q, B, **kw(F)), 0.0, 3.0 * val, iters=14)
                    add(name, p, val, found, f"{which} {'push' if side == 'force' else 'twist'}: min Bᵢ/|aᵢ| vs dry friction in MuJoCo, drives off")
        # the monitor: the predicted push in the least sensitive direction, projected by MuJoCo onto the joints, against the thresholds
        dv, _ = da.breakaway(U @ J[:3], th)
        k = int(np.nanargmax(np.where(np.isfinite(dv), dv, np.nan)))
        tau = arm.ext(force=dv[k] * U[k])
        add("monitor", p, 1.0, float(np.max(np.abs(tau) / np.where(th > 0, th, np.inf))), "the push the monitor needs in its least sensitive direction: the largest joint torque / its threshold (1 = just seen)")
        # the clamp: a body trapped under the tool, the monitor stopping the drives
        if clamp is not None:
            cl = {"speed": 0.25, "reaction": 0.01, "dir": "-z", **clamp}
            ce = da.clamp_event(kin, q, jref, lim_pk, B, th, cl["dir"], cl["speed"], C["k"], cl["reaction"], g)
            if ce and sim:
                u = -da.direction(cl["dir"][1:]) if cl["dir"].startswith("-") else da.direction(cl["dir"])
                sc = sim_clamp(arm, q, u, cl["speed"], C["k"], ce["f_drive"], th, cl["reaction"], B)
                if p == 0:
                    te, Fe = da.clamp_trace(ce, ce["mass"], cl["speed"], C["k"], ce["f_drive"], ce["f_friction"], 120)
                    tr = sc["trace"][:: max(1, len(sc["trace"]) // 60)]
                    traces.append({"pose": p, "equation": {"t": te.tolist(), "F": Fe.tolist()}, "simulation": {"t": [x[0] for x in tr], "F": [x[1] for x in tr]},
                                   "t_detect": ce["t_detect"], "t_stop": ce["t_stop"], "t_detect_sim": sc["t_detect"], "peak": ce["peak"], "peak_sim": sc["peak"],
                                   "f_drive": ce["f_drive"], "f_detect": ce["f_detect"], "mass": ce["mass"]})
                add("clamp peak", p, ce["peak"], sc["peak"], f"body trapped under the tool at {cl['speed']:g} m/s, stop {1000 * cl['reaction']:g} ms after the monitor trips: closed form vs the whole arm in MuJoCo")
                bd = _bisect(lambda F: not sim_breakaway(arm, q, B, force=-F * u), 0.0, 3.0 * ce["f_backdrive"] + 1.0, iters=14)
                left = min(sc["peak"], bd) if sc["t_detect"] is not None else max(ce["f_drive"], 0.0)
                add("clamp left", p, ce["residual"], left, "force left on the body after the stop: min(peak, back-drive push along -u) vs MuJoCo")
    checks = {}
    for r in rows:
        c = checks.setdefault(r["check"], {"n": 0, "worst": 0.0, "ok": True, "tol": TOL[r["check"]], "how": r["how"]})
        c["n"] += 1
        c["worst"] = max(c["worst"], r["rel"])
        c["ok"] = c["ok"] and r["ok"]
    return {"rows": rows, "checks": checks, "mujoco": mujoco.__version__, "clamp_traces": traces}

