"""Every metric by its equation, in a SIMPLE and in a DETAILED MuJoCo time simulation, for the current arm and design B.

  simple    the equations' own assumptions: torque clipped at the limit, a stiff servo with feed-forward, no friction (but in the smallest force), no delay.
            It checks the arithmetic.
  detailed  the drive as this project models it: the config's PD gains (kp 300 450 300 60 60 30, kd 15 22 15 3 3 1.5) with feed-forward, dry friction and 0.1 N m s/rad of damping
            at the joints, 2 ms on the command, 1 ms on the measurement, a current loop of 2 ms, position, speed and torque in 16, 12 and 12 bits, 5 arcmin of
            play at the encoder. It checks the assumptions. The delay, current-loop, bit and play values are TYPICAL ones, not measured (rebot_b601_rs_actuator_mit.yaml).
Rules, set before the run: simple: held = within 2 mrad after 2 s, moved = within 2 mm of the path; detailed: the tool never more than 10 mm off. The motor "feels" a push
when a joint's torque command has changed by 0.2 N m. Agreement: within 5 %, else explained.
The play is a wrong reading at the encoder (half of it, to the side of the torque), not a rattle; it is left out where the motor feels a push. No torque loss with speed, no bending, no heating.
PYTHONPATH=robotnode/src:linkmsg/src python tools/metric_agreement.py [poses]  ->  docs/design-validation/metric_agreement.json"""
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import design_optimize as do  # noqa: E402
import payload_cases as pc  # noqa: E402

KP, KD = np.array([300, 450, 300, 60, 60, 30.0]), np.array([15, 22, 15, 3, 3, 1.5])
DT, CMD, MEAS, TAU, PLAY, V, KH = 2.5e-4, 2e-3, 1e-3, 2e-3, 5 / 60 * np.pi / 180, .25, 75e3
OFF = 10e-3
G0 = 9.81


class Drive:
    """The six drives of the detailed simulation: call(q*, dq*, feed-forward, q, dq) -> the torque at the joints."""

    def __init__(self, peak, play=PLAY):
        self.play = play
        self.peak, self.cmd, self.meas, self.tau, self.u = peak, [], [], np.zeros(6), np.zeros(6)

    def __call__(self, qr, dqr, ff, q, dq):
        self.cmd.append((qr, dqr, ff))
        self.meas.append((q, dq))
        c = self.cmd[max(0, len(self.cmd) - 1 - int(CMD / DT))]
        x, v = self.meas[max(0, len(self.meas) - 1 - int(MEAS / DT))]
        x = np.round((x + .5 * self.play * np.sign(self.tau)) / (25.14 / 2 ** 16)) * (25.14 / 2 ** 16)
        v = np.round(v / (66 / 2 ** 12)) * (66 / 2 ** 12)
        u = c[2] + KP * (c[0] - x) + KD * (c[1] - v)
        s = 2 * self.peak / 2 ** 12
        self.u = np.clip(np.round(u / s) * s, -self.peak, self.peak)
        self.tau = self.tau + DT / TAU * (self.u - self.tau)
        return self.tau


def begin(arm, q, B, qd=None, load=0.0, tau0=None, peak=None):
    m = arm.m
    m.opt.timestep = DT
    m.body_mass[arm.pay] = max(load, 1e-9)
    m.opt.noslip_iterations = 60
    m.dof_solimp[:] = [.999, .9999, .001, .5, 2]
    m.dof_solref[:] = [4 * DT, 1]
    m.dof_frictionloss[:] = 0
    m.dof_frictionloss[arm.dof] = B
    m.dof_damping[:] = 0
    m.dof_damping[arm.dof] = .1
    arm.set(q, qd)
    D = Drive(peak)
    D.tau = np.clip(arm.d.qfrc_bias[arm.dof].copy(), -peak, peak)
    return D


def clean(arm):
    arm.m.dof_frictionloss[:] = 0
    arm.m.dof_damping[:] = 0
    arm.m.opt.noslip_iterations = 0
    arm.m.body_mass[arm.pay] = 1e-9


def det_hold(arm, q, B, peak, load=0.0, push=None, t=1.5):
    D, p0, z = begin(arm, q, B, load=load, peak=peak), None, np.zeros(6)
    d = arm.d
    p0 = arm.tip().copy()
    for i in range(int(t / DT)):
        arm.mj.mj_forward(arm.m, d)
        f = min(1.0, i * DT / .5)
        e = np.zeros(6) if push is None else arm.ext(force=f * push)
        tau = D(q, z, d.qfrc_bias[arm.dof] - e, d.qpos[arm.adr].copy(), d.qvel[arm.dof].copy())      # the push is known to the controller, as a load is
        d.qfrc_applied[:] = 0
        d.qfrc_applied[arm.dof] = tau + e
        arm.mj.mj_step(arm.m, d)
        if np.linalg.norm(arm.tip() - p0) > OFF:
            return False
    return True


def det_move(arm, P, B, peak, load):
    D = begin(arm, P[0][0], B, P[0][1], load, peak=peak)
    d, k = arm.d, max(1, int(round(DT / pc.DT)))
    dt_path = pc.DT
    for i in range(int(len(P) * dt_path / DT)):
        q, qd, qdd, z = P[min(int(i * DT / dt_path), len(P) - 1)]
        arm.mj.mj_forward(arm.m, d)
        tau = D(q, qd, arm.mass() @ qdd + d.qfrc_bias[arm.dof], d.qpos[arm.adr].copy(), d.qvel[arm.dof].copy())
        d.qfrc_applied[:] = 0
        d.qfrc_applied[arm.dof] = tau
        arm.mj.mj_step(arm.m, d)
        if np.linalg.norm(arm.tip() - z) > OFF:
            return False
    return True


def det_feel(arm, q, B, peak, u, guess):
    D, z, d = begin(arm, q, B, peak=peak), np.zeros(6), arm.d
    D.play = 0.0                                    # at a joint without load the wrong reading flips from side to side: 0.2 N m of its own, no push
    N0, base = int(.3 / DT), None
    idle = []
    for i in range(int(2.3 / DT)):
        arm.mj.mj_forward(arm.m, d)
        F = 4 * guess * max(0, i - N0) * DT / 2.0
        tau = D(q, z, d.qfrc_bias[arm.dof].copy(), d.qpos[arm.adr].copy(), d.qvel[arm.dof].copy())
        if i <= N0:
            idle.append(D.u.copy())
        if i == N0:
            base = np.mean(idle[-int(.1 / DT):], 0)             # the still arm's command, a mean of 0.1 s (one sample had its noise)
            run = base.copy()
        if i > N0:
            run = run + DT / .02 * (D.u - run)                               # the command's 20 ms mean: its bits and noise taken out
            if np.max(np.abs(run - base)) > .2:
                return F
        d.qfrc_applied[:] = 0
        d.qfrc_applied[arm.dof] = tau + arm.ext(force=F * u)
        arm.mj.mj_step(arm.m, d)
    return None


def simple_stop(arm, kin, q, j, peak, w0, dt=1e-4):
    """Joint j at its full torque against the motion, the others held by a stiff servo, all within the peak: nothing told about the equation's result."""
    mj, m, d = arm.mj, arm.m, arm.d
    m.opt.timestep = dt
    arm.set(q)
    s = -1.0 if d.qfrc_bias[arm.dof[j]] >= 0 else 1.0
    d.qvel[arm.dof[j]] = s * w0
    path, last, w = 0.0, arm.tip().copy(), 300.0
    for i in range(int(1 / dt)):
        mj.mj_forward(m, d)
        x, v = d.qpos[arm.adr], d.qvel[arm.dof]
        if s * v[j] <= 0:
            break
        # the braking joint gives its peak; what the others must give so that they do not move, from the arm's own dynamics
        M, h, oth = arm.mass(), d.qfrc_bias[arm.dof], [k for k in range(6) if k != j]
        aj = (-s * peak[j] - h[j]) / M[j, j]
        want = np.zeros(6)
        want[oth] = w * w * (q - x)[oth] - 2 * w * v[oth]
        want[j] = aj
        tau = M @ want + h
        tau[j] = -s * peak[j]
        d.qfrc_applied[:] = 0
        d.qfrc_applied[arm.dof] = np.clip(tau, -peak, peak)
        mj.mj_step(m, d)
        path += float(np.linalg.norm(arm.tip() - last))
        last = arm.tip().copy()
    return 1e3 * path


def det_stop(arm, q, j, B, peak, w0):
    v0 = np.zeros(6)
    g = None
    arm.set(q)
    s = -1.0 if arm.d.qfrc_bias[arm.dof[j]] >= 0 else 1.0
    v0[j] = s * w0
    D, d, far = begin(arm, q, B, v0, peak=peak), arm.d, 0.0
    p0, z = arm.tip().copy(), np.zeros(6)
    D.cmd = [(q + v0 * (i - 8) * DT, v0, d.qfrc_bias[arm.dof].copy()) for i in range(8)]        # before the stop: the motion, still on its way to the drive
    for i in range(int(.6 / DT)):
        arm.mj.mj_forward(arm.m, d)
        tau = D(q, z, d.qfrc_bias[arm.dof].copy(), d.qpos[arm.adr].copy(), d.qvel[arm.dof].copy())
        d.qfrc_applied[:] = 0
        d.qfrc_applied[arm.dof] = tau
        arm.mj.mj_step(arm.m, d)
        far = max(far, float(np.linalg.norm(arm.tip() - p0)))
    return 1e3 * far


def det_hit(arm, q, B, peak, dt=DT / 5):
    global DT
    d = arm.d
    arm.set(q)
    Jv, _ = arm.jac()
    J6 = np.vstack(arm.jac())
    v0 = np.linalg.lstsq(J6, np.array([0, 0, -V, 0, 0, 0.0]), rcond=.05)[0]
    v0 *= -V / float(Jv[2] @ v0)
    old, DT = DT, dt
    try:
        D, F0 = begin(arm, q, B, v0, peak=peak), 0.0
        z0 = float(arm.tip()[2])
        for i in range(int(.01 / dt)):
            arm.mj.mj_forward(arm.m, d)
            F = KH * max(0.0, z0 - float(arm.tip()[2]))
            F0 = max(F0, F)
            tau = D(q + v0 * i * dt, v0, d.qfrc_bias[arm.dof].copy(), d.qpos[arm.adr].copy(), d.qvel[arm.dof].copy())
            d.qfrc_applied[:] = 0
            d.qfrc_applied[arm.dof] = tau + arm.ext(force=np.array([0, 0, F]))
            arm.mj.mj_step(arm.m, d)
        return F0
    finally:
        DT = old


def one(a):
    from robotnode import drive_arch as da
    from robotnode.drive_verify import _bisect, sim_breakaway, sim_clamp, sim_hold

    d, q, seed = a
    kin, c, arm = pc.setup(d)
    v = do.drives(d)
    B = da.backdrive_torque(*(np.array([x[k] for x in v], float) for k in ("fr", "N", "eta")), .02)
    pk, rt, z = c["peak"], c["rated"], np.array([0, 0, 1.0])
    o = dict(r=float(np.hypot(*kin.tip_pose(q)[0][:2])))
    ok0 = {}

    def big(f, e):                                                                    # the largest number that f accepts
        hi = 1.6 * e + .5
        return 0.0 if not f(0.0) else float(_bisect(f, 0.0, hi, iters=10))

    def hold(x, lim):
        clean(arm)
        arm.m.body_mass[arm.pay] = max(x, 1e-9)
        return sim_hold(arm, q, np.zeros(3), lim)

    for n, lim in (("hold_hours", rt), ("hold_seconds", pk)):
        e = float(da.dyn_payload(kin, q, c["jref"], z, 0.0, lim))
        o[n] = [e, big(lambda x: hold(x, lim), e), big(lambda x: det_hold(arm, q, B, lim, load=x), e)]
        clean(arm)
    P = pc.path(kin, q)
    if max(np.abs(p[1]).max() for p in P) <= pc.QD_MAX:
        e = float(min(da.dyn_payload(kin, p[0], c["jref"], z, pc.A, pk) for p in P[::60]))
        clean(arm)
        s = big(lambda x: pc.moved(arm, P, x, pk), e)
        o["move"] = [e, s, big(lambda x: det_move(arm, P, B, pk, x), e)]
        clean(arm)
    J = kin.jacobian(q)[:3]
    g = kin.inverse_dynamics(q, np.zeros(6), np.zeros(6))
    t = kin.tip_pose(q)[0]
    out = np.array([t[0], t[1], 0]) / o["r"]
    side = np.array([-out[1], out[0], 0])
    e, F = min(((da.push_capacity(g, J.T @ u, pk, s), s * u) for u, s in ((z, -1.0), (z, 1.0), (out, 1.0), (out, -1.0), (side, 1.0), (side, -1.0))), key=lambda x: x[0])
    clean(arm)
    o["press"] = [float(e), big(lambda x: sim_hold(arm, q, x * F, pk), e), big(lambda x: det_hold(arm, q, B, pk, push=x * F), e)]
    o["press_direction"] = F.round(2).tolist()
    clean(arm)
    u = np.random.default_rng(seed).normal(size=3)
    u /= np.linalg.norm(u)
    e = float(np.min(B / np.maximum(np.abs(J.T @ u), 1e-9)))
    s = float(_bisect(lambda x: not sim_breakaway(arm, q, B, force=x * u), 0.0, 2 * e, iters=11))
    clean(arm)
    o["feel"] = [e, s, det_feel(arm, q, B, pk, u, e)]
    clean(arm)
    M = kin.mass_matrix(q) + np.diag(c["jref"])
    e = float(V * np.sqrt(KH / (J[2] @ np.linalg.solve(M, J[2]))))
    s = sim_clamp(arm, q, -z, V, KH, 0.0, np.zeros(6), 1.0, np.zeros(6), dt=2e-5)["peak"]
    clean(arm)
    o["hit"] = [e, float(s), float(det_hit(arm, q, B, pk))]
    return o


def stops(d):
    from robotnode import drive_arch as da
    from robotnode.design_tests import brake, level_pose

    kin, c, arm = pc.setup(d)
    v = do.drives(d)
    B = da.backdrive_torque(*(np.array([x[k] for x in v], float) for k in ("fr", "N", "eta")), .02)
    q = level_pose(kin)
    J, R = kin.jacobian(q)[:3], float(np.hypot(*kin.tip_pose(q)[0][:2]))
    js = [j for j in range(6) if np.linalg.norm(J[:, j]) > .1 * R]
    e = {j: 1e3 * brake(kin, q, j, c["jref"], c["peak"], 1 / np.linalg.norm(J[:, j]))["path"] for j in js}
    w = max(e, key=e.get)
    clean(arm)
    s = simple_stop(arm, kin, q, w, c["peak"], 1 / np.linalg.norm(J[:, w]))
    clean(arm)
    det = {j: det_stop(arm, q, j, B, c["peak"], 1 / np.linalg.norm(J[:, j])) for j in js}
    clean(arm)
    arm.set(q)
    return dict(stop=[e[w], s, max(det.values())], stop_joint=w + 1, detailed_by_joint={j + 1: x for j, x in det.items()}, reach=[R, float(np.hypot(*arm.tip()[:2])), None])


if __name__ == "__main__":
    import contact_design as cd

    from robotnode.design_tests import even_poses

    n = int(sys.argv[1]) if len(sys.argv) > 1 else 40
    C = json.load(open(do.OUT / "design_six_checked.json"))["chosen"]
    out = {}
    with ProcessPoolExecutor(min(14, os.cpu_count())) as ex:
        for name, d in (("current arm", do.BUILT), ("design B", C["equal"]["design"])):
            kin = cd.model(d)
            Q = [q for q in even_poses(kin, 500, 21) if .3 <= np.hypot(*kin.tip_pose(q)[0][:2]) <= .65 and np.linalg.cond(kin.jacobian(q)[:3]) < 25 and kin.tip_pose(q)[0][2] > .05][:n]
            R = list(ex.map(one, [(d, q, i) for i, q in enumerate(Q)]))
            o = dict(poses=len(R), rows=R, **stops(d))
            o["summary"] = {}
            for k in ("hold_hours", "hold_seconds", "move", "press", "feel", "hit"):
                x = np.array([[np.nan if y is None else y for y in r[k]] for r in R if k in r and r[k][0] > .1], float)
                pct = 100 * (x[:, 1:] / x[:, :1] - 1)
                o["summary"][k] = dict(n=len(x), median=np.nanmedian(x, 0).tolist(), simple_pct=np.nanpercentile(pct[:, 0], [10, 50, 90]).tolist(), detailed_pct=np.nanpercentile(pct[:, 1], [10, 50, 90]).tolist(), detailed_missing=int(np.isnan(x[:, 2]).sum()))
            out[name] = o
            print("==", name, len(R), "poses")
            for k, s in o["summary"].items():
                print(f"  {k:13s} n {s['n']:3d} equation/simple/detailed", np.round(s["median"], 2), "simple %", np.round(s["simple_pct"], 2), "detailed %", np.round(s["detailed_pct"], 1), "missing", s["detailed_missing"])
            print("  stop", np.round(o["stop"], 1), "by joint", {k: round(v, 1) for k, v in o["detailed_by_joint"].items()}, "reach", o["reach"][:2], flush=True)
    # the drives at 85 % of their datasheet peak, as this project's own config runs them (rebot_b601_rs_actuator.yaml): by equation
    import design_task as dt

    for name, d in (("current arm", do.BUILT), ("design B", C["equal"]["design"])):
        full = (dt.job(d, 3000), do.evaluate(d, 300)["stop_mm"])
        keep, do.CAT = do.CAT, {k: {**x, "peak": .85 * x["peak"]} for k, x in do.CAT.items()}
        low = (dt.job(d, 3000), do.evaluate(d, 300)["stop_mm"])
        do.CAT = keep
        out[name]["current_85"] = dict(load=[full[0]["load_kg"], low[0]["load_kg"]], press=[full[0]["force_n"], low[0]["force_n"]], stop=[full[1], low[1]])
        print(name, "at 85 % of the peak", {k: np.round(v, 2).tolist() for k, v in out[name]["current_85"].items()})
    (do.OUT / "metric_agreement.json").write_text(json.dumps(out, indent=1), newline="\n")
