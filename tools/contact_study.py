"""A hand hit by the reBot arm: the contact force from MuJoCo's own contact and from robotnode.contact, against the same spring at a very small time step.
The arm coasts (drives at zero torque, no gravity, no friction): only the contact differs. The hand: 75 N/mm, 0.6 kg or trapped.
PYTHONPATH=robotnode/src:linkmsg/src python tools/contact_study.py  ->  docs/design-validation/contact.json"""
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "robotnode/src"), str(ROOT / "linkmsg/src")]
from robotnode.contact import HAND, BodyContact  # noqa: E402
from robotnode.urdf.mujoco import load_robot  # noqa: E402

URDF = ROOT / "examples/rebot_b601_rs/model/rebot_b601_rs.urdf"
JREF = [.00998] * 3 + [.00157] * 3
MODELS = {}
V, R = 0.25, 0.02           # m/s; the ball at the tool and at the hand


def build(solref=None, solimp=None, hand=None):
    """compiled() once for each kind of hand (the arm's meshes load slowly), the contact's numbers set in it, and fresh data."""
    key = (solref is not None, hand)
    if key not in MODELS:
        MODELS[key] = compiled(solref, solimp, hand)
    m = MODELS[key]
    if solref is not None:
        g = m.geom("hand").id
        m.geom_solref[g], m.geom_solimp[g] = solref, solimp
    return m, mujoco.MjData(m)


def compiled(solref=None, solimp=None, hand=None, body="link6"):
    """The arm; with solref also a hand (a ball on a slide along the free direction set later)."""
    s = load_robot(URDF, "fixed")[0]
    s.option.gravity = [0, 0, 0]
    s.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    for g in s.geoms:
        g.contype = g.conaffinity = 0
    s.body(body).add_geom(name="tool", type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[R, 0, 0], mass=0, contype=1, conaffinity=1, condim=1)
    if solref is not None:
        b = s.worldbody.add_body(name="hand", mass=hand or 1.0, inertia=[1e-4] * 3, explicitinertial=True)
        if hand is not None:
            b.add_joint(name="hand", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[0, 0, 1])
        b.add_geom(name="hand", type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[R, 0, 0], mass=hand or 1.0, contype=1, conaffinity=1, condim=1, solref=solref, solimp=solimp, priority=1)
    s.compiler.fusestatic = False
    m = s.compile()
    for i in range(m.njnt):
        if m.joint(i).name != "hand":
            m.dof_armature[m.jnt_dofadr[i]] = JREF[int(m.joint(i).name[-1]) - 1]
            m.dof_damping[m.jnt_dofadr[i]] = m.dof_frictionloss[m.jnt_dofadr[i]] = 0
    m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_LIMIT
    return m


def arm_state(m, d, q, u):
    """Put the arm at q; its apparent mass along u at the tool, and the joint speeds that move the tool at -V along u (as a force along u would)."""
    n = len(q)
    d.qpos[:n] = q
    mujoco.mj_forward(m, d)
    J = np.zeros((3, m.nv))
    mujoco.mj_jac(m, d, J, None, d.body("link6").xpos, d.body("link6").id)
    a = J.T @ u
    w = np.zeros((1, m.nv))
    mujoco.mj_solveM(m, d, w, a[None])
    a, w = a[:n], w[0, :n]
    return 1.0 / (a @ w), -V * w / (a @ w)


def ours(q, u, h, hand, T=.06, inside=True):
    m, d = build()
    m.opt.timestep = h
    mu, dq = arm_state(m, d, q, u)
    d.qvel[:6] = dq
    b = d.body("link6")
    c = BodyContact(m=hand)
    F, J, w = [], np.zeros((3, m.nv)), np.zeros((1, m.nv))
    for _ in range(int(round(T / h))):
        x = float(b.xpos @ u)
        if inside:
            mujoco.mj_jac(m, d, J, None, b.xpos, b.id)
            a = u @ J
            mujoco.mj_solveM(m, d, w, a[None])
            f = c.step(x, float(a @ d.qvel), h, 1.0 / float(a @ w[0]))
        else:
            f = c.step(x, 0.0, h)
        d.qfrc_applied[:] = 0
        mujoco.mj_applyFT(m, d, f * u, np.zeros(3), b.xpos, b.id, d.qfrc_applied)
        mujoco.mj_step(m, d)
        mujoco.mj_kinematics(m, d)
        mujoco.mj_comPos(m, d)
        mujoco.mj_crb(m, d)
        mujoco.mj_factorM(m, d)
        F.append(f)
    return np.array(F), c.peak


def engine(q, u, h, hand, solref, solimp=(.9, .95, .001, .5, 2), T=.06, overlap=0.0):
    m, d = build(list(solref), list(solimp), hand)
    m.opt.timestep = h
    mu, dq = arm_state(m, d, q, u)
    p = d.body("link6").xpos.copy() - u * (2 * R - overlap)
    k = m.body("hand").id
    m.body_pos[k] = p
    if hand is not None:
        m.jnt_axis[m.joint("hand").id] = u
    d.qvel[:6] = dq
    F, f6 = [], np.zeros(6)
    for _ in range(int(round(T / h))):
        mujoco.mj_step(m, d)
        f = 0.0
        for i in range(d.ncon):
            mujoco.mj_contactForce(m, d, i, f6)
            f += f6[0]
        F.append(f)
    return np.array(F), mu


def tuned(mu_arm, hand, d=.9999):
    """The direct solref (stiffness, damping) that makes MuJoCo's contact the hand's spring at this apparent mass: MuJoCo's stiffness is per unit of reduced mass."""
    mu = 1 / (1 / mu_arm + (0 if hand is None else 1 / hand))
    return (-HAND["k"] * d / mu, -1e-3), (d, d, .001, .5, 2)


def spring(hand, d=.001):
    """The plain spring in MuJoCo, one setting for every pose: a very low impedance d, where the contact force is stiffness / (the bodies' inverse weights, constants
    of the model) x depth."""
    m, _ = build([.02, 1], [.9, .95, .001, .5, 2], hand)
    inv = sum(float(m.body_invweight0[m.geom(g).bodyid[0], 0]) for g in ("tool", "hand"))
    return (-HAND["k"] * inv * (1 - d), -1e-6), (d, d, .001, .5, 2)


if __name__ == "__main__":
    rng = np.random.default_rng(3)
    probe, _ = build()
    lo, hi = np.maximum(probe.jnt_range[:6, 0], -3), np.minimum(probe.jnt_range[:6, 1], 3)
    P = []
    pm, pd = build()
    while len(P) < 24:
        q, u = rng.uniform(lo + .1, hi - .1), rng.normal(size=3)
        u /= np.linalg.norm(u)
        if arm_state(pm, pd, q, u)[0] < 25:
            P.append((q, u))
    res = {"speed": V, "hand": HAND, "poses": len(P), "rows": [], "mass": [float(arm_state(pm, pd, q, u)[0]) for q, u in P]}
    traces = {}
    for name, hand in (("free hand", HAND["m"]), ("trapped hand", None)):
        exact = [ours(q, u, 2e-5, hand, inside=False)[0] for q, u in P]
        ex = np.array([f.max() for f in exact])
        eq = np.array([V * np.sqrt(HAND["k"] / (1 / mu + (0 if hand is None else 1 / hand))) for mu in res["mass"]])
        res["rows"].append({"case": name, "model": "equation V sqrt(k mu)", "h_ms": None, "err_pct": (100 * (eq / ex - 1)).tolist()})
        mid = float(np.median(res["mass"]))
        for h in (.0005, .001, .002, .004):   # (this contact: the peak it solved inside the step)
            for model, fn in (("this contact", lambda q, u: ours(q, u, h, hand)),
                              ("this contact, no mass", lambda q, u: ours(q, u, h, hand, inside=False)[0]),
                              ("MuJoCo, default", lambda q, u: engine(q, u, h, hand, (.02, 1))[0]),
                              ("MuJoCo, stiff (2 dt)", lambda q, u: engine(q, u, h, hand, (2 * h, 1))[0]),
                              ("MuJoCo, plain spring", lambda q, u: engine(q, u, h, hand, *spring(hand))[0]),
                              ("MuJoCo, tuned once", lambda q, u: engine(q, u, h, hand, *tuned(mid, hand))[0]),
                              ("MuJoCo, tuned per pose", lambda q, u: engine(q, u, h, hand, *tuned(arm_state(pm, pd, q, u)[0], hand))[0])):
                F = [fn(q, u) for q, u in P]
                pk = [f[1] if isinstance(f, tuple) else float(f.max()) for f in F]
                F = [f[0] if isinstance(f, tuple) else f for f in F]
                e = 100 * (np.array(pk) / ex - 1)
                res["rows"].append({"case": name, "model": model, "h_ms": h * 1e3, "err_pct": e.tolist(), "peak": pk})
                print(f"{name:13s} {model:24s} dt {h * 1e3:3.1f} ms   peak force error: median {np.median(e):7.1f} %   worst {e[np.argmax(abs(e))]:8.1f} %", flush=True)
                if h == .002:
                    traces[f"{name}|{model}"] = F[0].tolist()
        traces[f"{name}|exact"] = exact[0][::10].tolist()
        res["exact_peak_" + name.split()[0]] = ex.tolist()
    # two shapes that already overlap by 5 mm, the arm at rest: as when a contact is switched on, or a hand model is placed badly
    V0, V = V, 0.0
    o = [[float(engine(q, u, .002, HAND["m"], s, overlap=.005)[0].max()) for q, u in P] for s in ((.02, 1), (.004, 1))]
    res["overlap_5mm_at_rest"] = {"MuJoCo, default": o[0], "MuJoCo, stiff (2 dt)": o[1], "this contact": [float(ours(q, u, .002, HAND["m"])[0].max()) for q, u in P]}
    for k, v in res["overlap_5mm_at_rest"].items():
        print(f"overlap 5 mm, at rest: {k:22s} median {np.median(v):8.1f} N, worst {max(v):8.1f} N")
    V = V0
    res["traces"] = {"dt_ms": 2.0, "exact_dt_ms": .2, "F": traces}
    (ROOT / "docs/design-validation/contact.json").write_text(json.dumps(res), newline="\n")
