"""Single hits of a REAL UR10e on a 75 N/mm force device (Svarny et al. 2021) against the contact models (docs/design-validation/protocol.yaml, round 6).
PYTHONPATH=robotnode/src:linkmsg/src python tools/hit_dataset.py  ->  docs/design-validation/hit_dataset.json"""
import json
import re
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "robotnode/src"), str(ROOT / "linkmsg/src")]
from robotnode.contact import BodyContact  # noqa: E402

OUT = ROOT / "docs/design-validation"
D = json.loads((OUT / "data/svarny2021_ur10e.json").read_text())
JREF = [3.74, 3.74, 1.77, .07, .23, .44]
K, H, R = 75e3, .001, .01
UP = np.array([0, 0, 1.0])


def build():
    s = mujoco.MjSpec.from_string(re.sub(r"<(key|general|position)[^>]*name=[^>]*/>", "", re.sub(r'<geom [^>]*mesh[^>]*/>|<mesh [^>]*/>', "", (OUT / "data/ur10e_menagerie.xml").read_text())))
    for g in s.geoms:
        g.contype = g.conaffinity = 0
    site = [x for x in s.sites if x.name == "attachment_site"][0]
    site.parent.add_geom(name="tool", type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[R, 0, 0], pos=site.pos, mass=0, contype=1, conaffinity=1, condim=1)
    s.worldbody.add_body(name="top", mocap=True).add_geom(name="top", type=mujoco.mjtGeom.mjGEOM_BOX, size=[.3, .3, .05], contype=1, conaffinity=1, condim=1, priority=1)
    s.option.gravity = [0, 0, 0]
    m = s.compile()
    m.opt.timestep = H
    m.dof_armature[:] = JREF
    m.dof_damping[:] = 0
    mujoco.mj_setConst(m, mujoco.MjData(m))
    return m


M = build()
TOOL, TOP = M.geom("tool").id, M.geom("top").id
BODY = M.geom_bodyid[TOOL]


LIM = np.array([330, 330, 150, 56, 56, 56.0])


def hit(pose, v, kind, k=K, T=.15, loss=0.0, drive=None, react=.05):
    """The force (N) at every ms from the first touch. drive: the drives' frequency (rad/s) as they hold the line down (None: they coast); react: when they pull back (s)."""
    m, d = M, mujoco.MjData(M)
    own = kind == "own"
    m.geom_contype[TOP] = m.geom_conaffinity[TOP] = 0 if own else 1
    if kind == "default":
        m.geom_solref[TOP], m.geom_solimp[TOP] = (.02, 1), (.9, .95, .001, .5, 2)
    elif kind == "stiff":
        m.geom_solref[TOP], m.geom_solimp[TOP] = (2 * H, 1), (.9, .95, .001, .5, 2)
    else:
        m.geom_solref[TOP], m.geom_solimp[TOP] = (-k * m.body_invweight0[BODY, 0] * .999, -1e-6), (.001, .001, .001, .5, 2)
    d.qpos[:6] = pose
    mujoco.mj_forward(m, d)
    p = d.geom_xpos[TOOL].copy()
    d.mocap_pos[0] = [p[0], p[1], p[2] - R - .05]
    J, Jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
    mujoco.mj_jac(m, d, J, Jr, p, BODY)
    d.qvel[:] = np.linalg.solve(np.vstack([J, Jr]), [0, 0, -v, 0, 0, 0])
    qr, dr = d.qpos.copy(), d.qvel.copy()
    if drive:
        A = np.zeros((m.nv, m.nv))
        for i in range(m.nv):
            e = np.zeros(m.nv)
            e[i] = 1
            y = np.zeros(m.nv)
            mujoco.mj_mulM(m, d, y, e)
            A[:, i] = y
        kp = np.diag(A) * drive ** 2
        kd = 2 * np.diag(A) * drive
    c, F, f6, w = BodyContact(k=k, m=None, loss=loss), [], np.zeros(6), np.zeros((1, m.nv))
    for n in range(int(T / H)):
        push = 0.0
        if drive:
            u = dr if n * H < react else -dr
            qr = qr + H * u
            push = np.clip(kp * (qr - d.qpos) + kd * (u - d.qvel), -LIM, LIM)
            d.qfrc_applied[:] = push
        if own:
            q = d.geom_xpos[TOOL].copy()
            mujoco.mj_jac(m, d, J, None, q, BODY)
            a = UP @ J
            mujoco.mj_solveM(m, d, w, a[None])
            f = c.step(float(q[2]), float(a @ d.qvel), H, 1 / float(a @ w[0]))
            d.qfrc_applied[:] = a * f + push
        mujoco.mj_step(m, d)
        if own:
            mujoco.mj_kinematics(m, d)
            mujoco.mj_comPos(m, d)
            mujoco.mj_crb(m, d)
            mujoco.mj_factorM(m, d)
        else:
            f = 0.0
            for i in range(d.ncon):
                mujoco.mj_contactForce(m, d, i, f6)
                f += f6[0]
        F.append(f)
    return np.array(F)


def curve(s, v):
    """The mean measured curve of a condition, 1 kHz, from the first touch."""
    x = D["curves"].get(f"{s}0|{v}")
    return None if x is None else np.mean([np.array(c) for c in x], axis=0)


def mass(pose):
    d = mujoco.MjData(M)
    d.qpos[:6] = pose
    mujoco.mj_forward(M, d)
    J, w = np.zeros((3, 6)), np.zeros((1, 6))
    mujoco.mj_jac(M, d, J, None, d.geom_xpos[TOOL], BODY)
    mujoco.mj_solveM(M, d, w, (UP @ J)[None])
    return 1 / float(UP @ J @ w[0])


def pad(s=0, v=200):
    """The stiffness (N/m) of spring and pad together from the first 8 ms of one hit: force over the way at the set speed."""
    f = curve(s, v)
    t = np.arange(9) * 1e-3
    return float(np.polyfit(t, f[:9], 1)[0] / (v / 1e3))


if __name__ == "__main__":
    kt = pad()
    print("spring and pad together, from one hit:", round(kt / 1e3, 1), "N/mm")
    models = {"our contact, 75 N/mm": ("own", K), "our contact, with pad": ("own", kt), "MuJoCo + same stiffness": ("mj", kt), "MuJoCo, default": ("default", K), "MuJoCo, stiff": ("stiff", K)}
    real = {k: float(np.mean(v)) for k, v in D["peaks"].items() if np.mean(v) < 500 and k.split("|")[0] in D["poses"]}
    res = {"k_with_pad": kt, "hits": len(real), "measurements": sum(len(D["peaks"][k]) for k in real), "mass": {k: mass(p["q"]) for k, p in D["poses"].items()}, "real": real, "models": {}, "curves": {}}
    print(len(real), "conditions,", res["measurements"], "measured hits; apparent mass kg", {k: round(v, 1) for k, v in res["mass"].items() if k[1] in "04"})
    for n, (kind, k) in models.items():
        pk, tt, rm = {}, [], []
        for c in real:
            sh, v = c.split("|")
            f = hit(D["poses"][sh]["q"], int(v) / 1e3, kind, k)
            pk[c] = float(f[:100].max())
            r = curve(int(sh[0]), int(v)) if sh[1] == "0" else None
            if r is not None:
                a = int(np.argmax(r))
                i = int(np.argmax(f > 0))
                g = np.r_[f[i:], np.zeros(i)]
                tt.append([a, int(np.argmax(g[:100]))])
                rm.append(float(np.sqrt(np.mean((g[:a + 1] - r[:a + 1]) ** 2)) / r.max()))
                if c in ("00|200", "20|300", "40|300", "60|400", "50|300"):
                    res["curves"][f"{n}|{c}"] = np.round(g[:100], 1).tolist()
                    res["curves"][f"real|{c}"] = np.round(r[:100], 1).tolist()
        e = np.array([pk[c] / real[c] - 1 for c in real])
        res["models"][n] = {"peak": pk, "within_25": int(np.sum(np.abs(e) <= .25)), "median_abs": float(np.median(np.abs(e))), "median": float(np.median(e)), "worst": float(e[np.argmax(np.abs(e))]), "time_to_peak_ms": tt, "curve_error": float(np.median(rm)),
                            "by_place": {s: float(np.median([pk[c] / real[c] - 1 for c in real if c[0] == s])) for s in "0123456"}}
        x = res["models"][n]
        tt = np.array(tt)
        print(f"{n:26s} within 25 %: {x['within_25']}/{len(real)}  typical {100 * x['median_abs']:.0f} % (bias {100 * x['median']:+.0f} %) worst {100 * x['worst']:+.0f} %  curve error {100 * x['curve_error']:.0f} %  time to peak real {np.median(tt[:, 0]):.0f} sim {np.median(tt[:, 1]):.0f} ms  by place", {a: round(100 * b) for a, b in x["by_place"].items()}, flush=True)
    # step 2: contact and drives from two hits
    from scipy.optimize import minimize

    def laid(f, r, n):
        i = int(np.argmax(f >= r[0])) if np.any(f >= r[0]) else 0
        return np.r_[f[i:], np.zeros(i)][:n]

    train = [("0", 200), ("6", 200)]
    res["step2"] = {}
    for n, kind in (("our contact", "own"), ("MuJoCo + stiffness", "mj"), ("MuJoCo, default", "default"), ("MuJoCo, stiff", "stiff")):
        fit_k = kind in ("own", "mj")

        def par(x):
            q = dict(drive=float(np.exp(x[0])), react=float(np.clip(x[1], .005, .12)))
            return {**q, "k": float(np.exp(x[2])), **({"loss": float(abs(x[3]))} if kind == "own" else {})} if fit_k else q

        def cost(x):
            e = 0.0
            for s, v in train:
                r = curve(s, v)
                f = hit(D["poses"][s + "0"]["q"], v / 1e3, kind, **par(x))
                e += np.mean((laid(f, r, 75) - r[:75]) ** 2) / r.max() ** 2
            return float(np.sqrt(e / len(train)))
        best = None
        for w0 in (10., 30., 60.):
            for t0 in (.03, .05):
                x0 = [np.log(w0), t0] + ([np.log(5e4), .5] if fit_k else [])
                o = minimize(cost, x0, method="Nelder-Mead", options=dict(maxfev=160, xatol=1e-3, fatol=1e-4, initial_simplex=np.array([x0] + [[x + (d if i == j else 0) for i, x in enumerate(x0)] for j, d in enumerate([.5, .01, .3, 1.0][:len(x0)])])))
                if best is None or o.fun < best[0]:
                    best = (o.fun, o.x)
        P = par(best[1])
        pk, tt, rm, early, first = {}, [], [], [], []
        for c in real:
            sh, v = c.split("|")
            f = hit(D["poses"][sh]["q"], int(v) / 1e3, kind, **P)
            pk[c] = float(f.max())
            r = curve(int(sh[0]), int(v)) if sh[1] == "0" else None
            if r is not None:
                g = laid(f, r, 100)
                if (sh[0], int(v)) not in train:
                    tt.append([int(np.argmax(r)), int(np.argmax(g))])
                    rm.append(float(np.sqrt(np.mean((g[:75] - r[:75]) ** 2)) / r.max()))
                    early.append(float(np.sqrt(np.mean((g[:16] - r[:16]) ** 2)) / np.mean(r[:16])))      # the contact's own part (chosen after seeing the curves)
                    first.append([float(r[2]), float(g[2])])
                if c in ("00|300", "20|300", "40|300", "60|400", "50|300", "30|400", "00|200", "60|200"):
                    res["curves"][f"{n}, step 2|{c}"] = np.round(g, 1).tolist()
                    res["curves"][f"real|{c}"] = np.round(r[:100], 1).tolist()
        test = [c for c in real if c not in ("00|200", "60|200")]
        e = np.array([pk[c] / real[c] - 1 for c in test])
        tt = np.array(tt)
        x = res["step2"][n] = {"fit": P, "fit_error": best[0], "tested": len(test), "peak": pk, "within_25": int(np.sum(np.abs(e) <= .25)), "within_10": int(np.sum(np.abs(e) <= .1)), "median_abs": float(np.median(np.abs(e))), "median": float(np.median(e)),
                               "worst": float(e[np.argmax(np.abs(e))]), "curve_error": float(np.median(rm)), "first_15ms_error": float(np.median(early)), "after_2ms_n": np.median(first, axis=0).tolist(), "curves_tested": len(rm), "peak_time_error_ms": float(np.median(np.abs(tt[:, 0] - tt[:, 1]))), "by_height": {h: float(np.median([pk[c] / real[c] - 1 for c in test if c[1] == h])) for h in "01234"},
                               "by_place": {s: float(np.median([pk[c] / real[c] - 1 for c in test if c[0] == s])) for s in "0123456"}}
        print(f"\nstep 2 {n}: {({a: round(b, 3) for a, b in P.items()})} fit error {best[0]:.3f}\n   other {len(test)} conditions: within 25 % {x['within_25']}, within 10 % {x['within_10']}, typical {100 * x['median_abs']:.0f} % (bias {100 * x['median']:+.0f} %), worst {100 * x['worst']:+.0f} %; first 15 ms {100 * x['first_15ms_error']:.0f} %, after 2 ms real / sim {x['after_2ms_n']}, whole curve {100 * x['curve_error']:.0f} % ({x['curves_tested']}), peak time off by {x['peak_time_error_ms']:.0f} ms; height",
              {a: round(100 * b) for a, b in x["by_height"].items()}, "place", {a: round(100 * b) for a, b in x["by_place"].items()}, flush=True)
    (OUT / "hit_dataset.json").write_text(json.dumps(res), newline="\n")
