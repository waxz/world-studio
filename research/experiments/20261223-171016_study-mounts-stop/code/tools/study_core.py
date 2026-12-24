"""Shared parts of the technical studies (tools/study_*.py): the job from tools/study_job.yaml, one arm with ANY change (motor, reduction, peak or rated torque, lengths, walls, motor place,
transmission, spring), and the same metrics for all of them. Nothing is run here. Builds on tools/report_core.py (stop, brake), report_job.py (tasks, postures).

A change is a dict:  d: design keys (m1..m6: motor id, "id@N" = that motor with total reduction N; lu lf la lb: lengths; wu wf: wall of the tube; elbow_at, wrist_at, m4_at)
  ground: elbow motor on the base side; loss: share of the moved elbow drive's torque lost besides the 5 % of the search; parts, fore: kg on the upper arm, on the forearm; window: range of the elbow (deg from, to)
  bend: gripper mounted turned (deg), see turn_gripper; wrist_loss: the same for joints 4 to 6; couple: signs with which motors 5 and 6 act on joint 4
  peak, rated: {joint: factor}; spring: dict(kg: load balanced besides the arm, fr: friction N m); usd: price of added parts (ASSUMED)
Speed limit of a motor: its rated speed at rated voltage (the only speed value that every maker gives); the no-load speed is higher."""
import sys
from pathlib import Path

import numpy as np
import pinocchio as pin
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import report_core as rc  # noqa: E402
import report_job as rj  # noqa: E402

from robotnode import actuator_library as lib  # noqa: E402

cd, cm, da, dd, do, dt, ee, er = rc.cd, rc.cm, rc.da, rc.dd, rc.do, rc.dd.dt, rc.ee, rj.er
JOBFILE = Path(__file__).with_name("study_job.yaml")
if "--job" in sys.argv:                                                                 # --job FILE: another job file (tools/study_job_*.yaml)
    _i = sys.argv.index("--job")
    JOBFILE = Path(sys.argv[_i + 1]).resolve()
    del sys.argv[_i:_i + 2]
JOB = yaml.safe_load(JOBFILE.read_text(encoding="utf8"))
SHARE, LOAD, OUT, Z6, G0 = JOB["torque_share"], JOB["load_kg"], JOB["places"]["outer_m"], np.zeros(6), 9.81
REBOT = dict(dd.REBOT)
MOTORS = lib.motors()
RPM = {k: m["rated_speed"] * 2 * np.pi / 60 for k, m in MOTORS.items() if m.get("rated_speed")}
PRICE = {k: v[0] for k, v in dt.PRICE.items()}
IDS = [i for i in do.IDS if i in PRICE]
TUBE = dict(link2=(.20, np.array([-.118, .045, -.03]), "lu", "wu"), link3=(.43, np.array([.114, -.036, -.03]), "lf", "wf"))   # kg and centre of the machined tube part (area x length x 2700: cnc2, cnc3)


def _add_ratio(i):
    """Motor "id@N": the catalogue motor with another total reduction, by robotnode's documented rule: torque x N (0.9 a planetary stage of up to 10:1), speed / N, rotor inertia x N^2, friction with the
    output torque, 0.0023 kg per N m for each added stage. The price is left as it is (no such product is sold)."""
    if i in do.CAT or "@" not in i:
        return i
    b, n = i.split("@")
    p = lib.preset(b, float(n), None)
    do.CAT[i] = dict(name=i, N=p["ratio"], eta=p["efficiency"], jref=p["armature"], fr=p["friction"], rated=p["rated_torque"], peak=p["peak_torque"], m=p["mass"])
    RPM[i], PRICE[i], dd.SIZE[i] = RPM[b] * MOTORS[b]["ratio"] / float(n), PRICE[b], dd.SIZE[b]
    return i


_lumps = do.lumps


def lumps(d):
    """report 3's masses, but only the tube part of a link changes with its length and wall; what sits at the joints (housings, bearings, screws) keeps its mass. At factor 1 nothing changes."""
    out = _lumps(d | dict(lu=1.0, lf=1.0, tu=1.0, tf=1.0))
    for link, (m, c, L, w) in TUBE.items():
        f, t = d.get(L, 1.0), d.get(w, 1.0)
        out[link] = [(a, np.array(b) + [((f - 1) * (-.236 if link == "link2" else .228)) if k and abs(b[0]) > .2 else (f - 1) * b[0] if k and abs(abs(b[0]) - .116) < .003 else 0, 0, 0], i) for k, (a, b, i) in enumerate(out[link])]
        out[link] += [(-m, c, -do.rod(m, .232)), (m * f * t, c * [f, 1, 1], do.rod(m * f * t, .232 * f))]
    if d.get("m4_at") == "elbow":                                                        # motor 4 at the elbow end of the same link (forearm), a belt to joint 4: 0.05 kg, 0.1 N m, 5 % as the search
        f, L3 = d.get("lf", 1.0), out["link3"]
        k = next(i for i, p in enumerate(L3) if i and abs(p[1][0]) > .2)
        out["link3"] = L3[:k] + [(L3[k][0], np.array([0, -.04, -.03]), L3[k][2])] + L3[k + 1:] + [(.05, np.array([.114 * f, -.04, -.03]), do.rod(.05, .23))]
    return out


_drives = do.drives


def drives(d):
    v = _drives(d)
    if d.get("m4_at") == "elbow":
        v[3]["fr"] += .1
        for k in ("rated", "peak", "eta"):
            v[3][k] *= .95
    return v


do.lumps, do.drives = lumps, drives


class Sprung(ee.Sprung):
    """One spring at the shoulder, K sin(q2 + c), fitted to the weight torque of joint 2 over the job tasks Q with kg in the hand."""

    def __init__(self, kin, Q, kg):                                                      # (kin: already in motor coordinates when the elbow motor is on the base)
        self.k, self.n = kin, 1
        W = np.array([kin.inverse_dynamics(q, Z6, Z6) + kg * G0 * kin.jacobian(q)[2] for q in Q])
        self.f = lambda q: np.c_[np.sin(q[:, 1]), np.cos(q[:, 1])]
        self.c = [np.linalg.lstsq(self.f(Q), W[:, 1], rcond=None)[0]]
        self.amp, self.left, self.most = float(np.hypot(*self.c[0])), float(np.abs(W[:, 1] - self.f(Q) @ self.c[0]).max()), float(np.abs(W[:, 1]).max())


def turn_gripper(k, deg):
    """The gripper (and all of link 6) mounted turned by deg, in the plane of the arm and to the side that lets it point down with joint 6 near zero; its length, 0.166 m, stays. Changes k."""
    f, R = k.model.frames[k.tip], pin.utils.rotate("y", -np.radians(deg))
    f.placement = pin.SE3(R @ f.placement.rotation, R @ f.placement.translation)
    k.model.inertias[6] = pin.SE3(R, np.zeros(3)).act(k.model.inertias[6])
    k.data = k.model.createData()
    return k


def seventh(k, kg, m):
    """A 7th motor between link 6 and the gripper, that turns the gripper about the tool axis: kg, and the length m that it adds. It holds still here: weight on the tool axis gives it no torque. Changes k."""
    f = k.model.frames[k.tip]
    t, I = f.placement.translation.copy(), k.model.inertias[6]
    e = t / np.linalg.norm(t)
    f.placement = pin.SE3(f.placement.rotation, t + m * e)
    k.model.inertias[6] = pin.SE3(np.eye(3), m * e).act(I) + pin.Inertia(kg, m / 2 * e, 2e-4 * np.eye(3))
    k.data = k.model.createData()
    return k


class Arm:
    def __init__(self, ch, Q=None, draw=None):
        self.ch, ch = ch, dict(ch)
        d = self.d = REBOT | ch.get("d", {})
        for j in range(1, 7):
            _add_ratio(d[f"m{j}"])
        self.joint, v = cd.model(d), do.drives(d)
        if ch.get("bend"):
            turn_gripper(self.joint, ch["bend"])
        if ch.get("j7"):
            seventh(self.joint, *ch["j7"])
        c = lambda k: np.array([x[k] for x in v], float)  # noqa: E731
        self.jref, self.peak, self.rated, self.fr, self.N, self.eta = (c(k) for k in ("jref", "peak", "rated", "fr", "N", "eta"))
        self.ids = [d[f"m{j}"] for j in range(1, 7)]
        self.speed = np.array([RPM[i] for i in self.ids])
        for k in ("peak", "rated"):
            for j, f in ch.get(k, {}).items():
                getattr(self, k)[j - 1] *= f
        self.loss = ch.get("loss", 0.0)
        if ch.get("parts"):
            rc.add_mass(self.joint, 1, ch["parts"], [-.118 * d["lu"], 0, -.03])
        if ch.get("fore"):
            rc.add_mass(self.joint, 2, ch["fore"], [.114 * d["lf"], -.04, -.03])
        if draw:                                                                       # one factor a motor type; the same draw for every arm
            base = [i.split("@")[0] for i in self.ids]
            self.peak, self.rated, self.jref, self.fr = (a * [draw[k][b] for b in base] for a, k in ((self.peak, "peak"), (self.rated, "rated"), (self.jref, "inertia"), (self.fr, "fr")))
            if ch.get("ground") or d["elbow_at"] == "shoulder":
                self.loss = draw["loss"] if self.loss else 0.0
        self.peak[2] *= 1 - self.loss
        self.rated[2] *= 1 - self.loss
        self.kin = ee.AtMotors(self.joint) if ch.get("ground") else self.joint
        for j in (3, 4, 5):
            self.peak[j] *= 1 - ch.get("wrist_loss", 0.0)
            self.rated[j] *= 1 - ch.get("wrist_loss", 0.0)
        if c4 := ch.get("couple"):                                                       # belts to joints 5 and 6 that run over joint 4: their motors' torque also acts on joint 4 (signs c4)
            if self.kin is self.joint:
                self.kin = ee.AtMotors(self.joint)
                self.kin.G = np.eye(6)
            self.kin.G[4, 3], self.kin.G[5, 3] = c4
            self.kin.Gi = np.linalg.inv(self.kin.G)
        self.Gi, self.G = getattr(self.kin, "Gi", np.eye(6)), getattr(self.kin, "G", np.eye(6))
        self.sfr = np.zeros(6)
        if s := ch.get("spring"):
            self.kin = Sprung(self.kin, Q[~np.isnan(Q).any(1)], s["kg"])
            self.sfr[1] = s["fr"] if not draw else s["fr"] * draw["spring"]
        self.K, self.D = self.Gi.T @ np.diag(rc.sm.KP) @ self.Gi, self.Gi.T @ np.diag(rc.sm.KD) @ self.Gi

    def usd(self):
        return float(sum(PRICE[i] for i in self.ids)) + self.ch.get("usd", 0.0)

    def kg(self):
        """Moving mass from link 2 on, with the tool; what stands on the base (motor 1, a spring) is not in it."""
        return float(sum(p[0] for q in do.lumps(self.d).values() for p in q)) + self.ch.get("parts", 0.0) + self.ch.get("fore", 0.0)


# ---- tasks and postures ----
def job_tasks(n=None, seed=None):
    """(place seen from the arm's base, tool axis, distance, height over the table, name of the direction). places.base_m: height of the arm's base over the table."""
    p, g, names = JOB["places"], np.random.default_rng(JOB["seed"] if seed is None else seed), list(JOB["directions_deg"])
    out = []
    for _ in range(n or JOB["tasks"]):
        r, z, k = g.uniform(*p["radius_m"]), g.uniform(*p["height_m"]), names[g.integers(len(names))]
        u, s = np.radians(JOB["directions_deg"][k] + g.uniform(-JOB["spread_deg"], JOB["spread_deg"])), np.radians(g.uniform(-JOB["spread_deg"], JOB["spread_deg"]))
        out.append((np.array([r, 0, z - p.get("base_m", 0.0)]), np.array([np.cos(u) * np.cos(s), np.sin(s), -np.sin(u) * np.cos(s)]), r, z, k))
    return out


GEO = ("lu", "lf", "la", "lb")


def geometry(ch):
    return tuple(round(ch.get("d", {}).get(k, 1.0), 4) for k in GEO)


def _solve(a):
    g, part, n, seed, warm = a
    kin, T = cd.model(REBOT | dict(zip(GEO, g))), job_tasks(n, seed)
    s = JOB["seed"] if seed is None else seed
    out = []
    for k, i in enumerate(part):
        rng, F = np.random.default_rng([s, i]), []
        if warm is not None and not np.isnan(warm[k]).any():
            F = rj.postures(kin, T[i][0], T[i][1], _Near(warm[k]), 1)                    # from the reBot's own posture for this task
        out.append(max(F, key=lambda q: rj.margin(kin, q)) if F else max(F2, key=lambda q: rj.margin(kin, q)) if (F2 := rj.postures(kin, T[i][0], T[i][1], rng, 16 if warm is None else 5)) else np.full(6, np.nan))
    return out


class _Near:
    """In place of a random generator: gives the start posture q."""

    def __init__(self, q):
        self.q = q

    def uniform(self, lo, hi):
        return self.q[:5] if np.ndim(lo) else self.q[0]


def angles(ex, geos, n=None, seed=None):
    """{geometry: joint angles of every task (nan: not reached)}. The first geometry is searched with 16 random starts; the others start from its posture, and where that fails or the first cannot reach, from 5 random ones."""
    n = n or JOB["tasks"]
    parts, out = [range(i, min(i + 25, n)) for i in range(0, n, 25)], {}
    for g in geos:
        w = out.get(geos[0])
        out[g] = np.array([q for c in ex.map(_solve, [(g, p, n, seed, None if w is None else w[p.start:p.stop]) for p in parts]) for q in c])
    return out


def bend_deg(q, lf=1.0):
    return er.bends(dict(lf=lf)) - np.degrees(q[:, 2])


# ---- load: all tasks at once ----
def load_terms(arm, Q, accel):
    """tau = T0 + m C at the motors, for the tool going up and down with accel: (n, 2, 6) each."""
    T0, C = np.full((len(Q), 2, 6), np.nan), np.full((len(Q), 2, 6), np.nan)
    for i, q in enumerate(Q):
        if np.isnan(q).any():
            continue
        J, M, g = arm.kin.jacobian(q), arm.kin.mass_matrix(q) + np.diag(arm.jref), arm.kin.inverse_dynamics(q, Z6, Z6)
        for k, s in enumerate((1.0, -1.0)):
            T0[i, k] = g + (M @ da.tip_qdd(J, s * accel * rc.UP) if accel else 0)
            C[i, k] = J[2] * (G0 + s * accel)
    return T0, C


def load(T0, C, lim):
    """(largest load kg, number of the motor that stops it)."""
    with np.errstate(divide="ignore", invalid="ignore"):
        m = np.where(np.abs(C) > 1e-12, np.where(C > 0, lim - T0, lim + T0) / np.abs(C), np.inf)
    m = np.where(np.abs(T0) > lim, 0.0, m).min(1)
    return np.where(np.isnan(T0[:, 0, 0]), np.nan, m.min(1)), m.argmin(1) + 1


# ---- the cycle ----
def cycles(Q, n=None):
    """Pairs of reached tasks and the turn of joint 1 (rad)."""
    c = JOB["cycle"]
    g, ok = np.random.default_rng(c["seed"]), np.flatnonzero(~np.isnan(Q).any(1))
    return [(*g.choice(ok, 2, replace=False), np.radians(g.uniform(*c["turn_deg"])) * g.choice([-1, 1])) for _ in range(n or c["count"])]


S = np.linspace(0, 1, 41)
P0, P1, P2 = 10 * S ** 3 - 15 * S ** 4 + 6 * S ** 5, 30 * S ** 2 - 60 * S ** 3 + 30 * S ** 4, 60 * S - 180 * S ** 2 + 120 * S ** 3


def move(kin, qa, qb):
    """Joint motion with a smooth quintic; its time is the shortest that keeps the tool's speed and acceleration within the job's: (time, q, dq, ddq)."""
    dq, X = qb - qa, None
    q = qa + P0[:, None] * dq
    J = [kin.jacobian(a)[:3] for a in q]
    v = np.linalg.norm([a @ dq * p for a, p in zip(J, P1)], axis=1).max()
    X = np.array([kin.tip_pose(a)[0] for a in q])
    h = S[1]
    acc = np.linalg.norm((X[2:] - 2 * X[1:-1] + X[:-2]) / h ** 2, axis=1).max()
    T = max(v / JOB["speed_m_s"], np.sqrt(acc / JOB["accel_m_s2"]), .1)
    return T, q, P1[:, None] * dq / T, P2[:, None] * dq / T ** 2


def cycle_terms(arm, Q, pairs):
    """Per cycle the motor torque as a + m b (b = 0 with an empty hand) at every sample with its weight in time, split into weight, load, acceleration, friction."""
    J, out, c = arm.joint, [], JOB["cycle"]
    base = arm.kin.k if isinstance(arm.kin, Sprung) else arm.kin
    w = np.r_[.5, np.ones(39), .5] / 40
    for a, b, turn in pairs:
        qa, qb = Q[a].copy(), Q[b].copy()
        if np.isnan(qa).any() or np.isnan(qb).any():
            out.append(None)
            continue
        qa[0], qb[0] = qa[0] - turn / 2, qb[0] + turn / 2
        T, q, dq, ddq = move(J, qa, qb)
        qs = np.concatenate([q, q[::-1], [qa, qb, qa]])
        dqs, ddqs = np.concatenate([dq, -dq[::-1], np.zeros((3, 6))]), np.concatenate([ddq, ddq[::-1], np.zeros((3, 6))])
        t = np.r_[T * w, T * w, c["hold_pick_s"], c["hold_place_s"], c["rest_s"]]
        on = np.r_[np.ones(41), np.zeros(41), 1, 1, 0]
        g = np.array([arm.kin.inverse_dynamics(x, Z6, Z6) for x in qs])
        dyn = np.array([base.inverse_dynamics(x, arm.G @ y, arm.G @ z) - base.inverse_dynamics(x, Z6, Z6) for x, y, z in zip(qs, dqs, ddqs)])
        rot = ddqs @ arm.G.T * arm.jref
        fr = np.sign(np.round(dqs @ arm.G.T, 9)) * (arm.fr + arm.sfr)
        Jt = [arm.kin.jacobian(x)[:3] for x in qs]
        X = np.array([J.tip_pose(x)[0] for x in q])
        acc = np.gradient(np.gradient(X, S, axis=0, edge_order=2), S, axis=0, edge_order=2) / T ** 2
        acc = np.concatenate([acc, acc[::-1], np.zeros((3, 3))])
        lg = np.array([x[2] * G0 for x in Jt])
        la = np.array([x.T @ y for x, y in zip(Jt, acc)])
        out.append(dict(T=T, t=t / t.sum(), on=on[:, None], weight=g, load=lg, accel=dyn + rot, load_accel=la, friction=fr, speed=np.abs(dqs @ arm.G.T).max(0), total=t.sum()))
    return out


def rms(c, m):
    tau = c["weight"] + c["accel"] + c["friction"] + m * c["on"] * (c["load"] + c["load_accel"])
    return np.sqrt((c["t"][:, None] * tau ** 2).sum(0)), np.abs(tau).max(0)


def cycle_load(c, rated):
    """The largest load that the cycle can go on with for ever: RMS torque <= rated torque for every motor; the RMS^2 is a square function of the load."""
    a, b, t = c["weight"] + c["accel"] + c["friction"], c["on"] * (c["load"] + c["load_accel"]), c["t"][:, None]
    A, B, C = (t * b * b).sum(0), 2 * (t * a * b).sum(0), (t * a * a).sum(0) - rated ** 2
    with np.errstate(divide="ignore", invalid="ignore"):
        m = np.where(A < 1e-12, np.where(C > 0, 0, np.inf), (-B + np.sqrt(np.maximum(B * B - 4 * A * C, 0))) / (2 * A))
    m = np.where(C > 0, 0.0, m)
    return float(m.min()), int(m.argmin()) + 1


# ---- touch ----
def ball(n=200):
    i = np.arange(n) + .5
    z, p = 1 - 2 * i / n, np.pi * (1 + 5 ** .5) * i
    return np.c_[np.sqrt(1 - z * z) * np.cos(p), np.sqrt(1 - z * z) * np.sin(p), z]


U = ball()


def touch(arm, Q):
    """Per task: (least push in the hardest direction, push that moves the shoulder motor in its best direction), N."""
    tf = da.backdrive_torque(arm.fr + arm.sfr, arm.N, arm.eta, .02)
    out = []
    for q in Q[~np.isnan(Q).any(1)]:
        J = arm.kin.jacobian(q)[:3]
        out.append(((tf / np.maximum(np.abs(U @ J), 1e-9)).min(1).max(), tf[1] / max(np.linalg.norm(J[:, 1]), 1e-9)))
    return np.array(out)


# ---- everything for one arm ----
def as_tasks(T):
    return [(i, None, t[0], None) for i, t in enumerate(T)]


def measure(a):
    """All metrics of one change on the job tasks. a = (name, change, Q, options). The stop is the slowest part: options stop=False leaves it out, stop_every=n takes every n-th task."""
    name, ch, Q, o = a
    arm, T = Arm(ch, Q, o.get("draw")), job_tasks()
    Q = Q.copy()
    if w := ch.get("window"):
        b = bend_deg(Q, arm.d["lf"])
        Q[~((b >= w[0]) & (b <= w[1]))] = np.nan
    r, lim = np.array([t[2] for t in T]), SHARE * arm.peak - arm.sfr
    ok, out = ~np.isnan(Q).any(1), {}
    o_ = r >= OUT
    Qo = np.where(o_[:, None], Q, np.nan)
    out["load"], out["load_joint"] = load(*load_terms(arm, Qo, JOB["accel_m_s2"]), lim)
    out["hold"], out["hold_joint"] = load(*load_terms(arm, Qo, 0.0), arm.rated - arm.sfr)
    c = cycle_terms(arm, Q, o["pairs"])
    x = [(np.nan, 0) if k is None else cycle_load(k, arm.rated) for k in c]
    out["cycle"], out["cycle_joint"] = np.array([k[0] for k in x]), np.array([k[1] for k in x])
    out["heat"] = np.array([np.full(6, np.nan) if k is None else rms(k, LOAD)[0] / arm.rated for k in c])
    if o.get("stop", True):
        A = rc.starts(arm, as_tasks(T), np.where((np.arange(len(Q)) % o.get("stop_every", 1) == 0)[:, None], Q, np.nan), LOAD)
        A["V"] = A["V"] * JOB["speed_m_s"]                                               # (the start states are made for 1 m/s)
        out["key"], out["way"] = A["key"], rc.stop(A, arm.K, arm.D, lim)
    if o.get("touch", True):
        out["push"] = touch(arm, Q[::3])
        n = np.zeros(6)
        V = []
        for q, t in zip(Q[ok], np.array([t[0] for t in T])[ok]):
            V.append(np.abs(da.tip_qdd(arm.kin.jacobian(q), cm.directions(t).T)).max(1))
        V = np.array(V) * JOB["speed_m_s"]
        out["fast"] = float(np.mean((V <= arm.speed).all(1)))
        out["fast_joint"] = (V > arm.speed).mean(0)
        del n
    out |= dict(reach=float(ok.mean()), usd=arm.usd(), kg=arm.kg(), room=float(dd.room(arm.d)), level=rc.level_reach(arm.d) if o.get("touch", True) else np.nan)
    if hasattr(arm.kin, "amp"):
        out["spring_nm"] = arm.kin.amp
    return name, out


def pct(x, p):
    x = x[~np.isnan(x)]
    return float(np.percentile(np.where(np.isfinite(x), x, 1e4), p)) if len(x) else np.nan


METRICS = {"load": ("load", 10, 1), "load_typical": ("load", 50, 1), "cycle": ("cycle", 10, 1), "cycle_typical": ("cycle", 50, 1), "hold_typical": ("hold", 50, 1), "stop": ("way", 90, -1), "stop_typical": ("way", 50, -1)}


def compare(a, b, n):
    """Percentiles of arm a and arm b on what both can do: {metric: (value a, value b, change %)}."""
    out = {}
    for k, (f, p, _) in METRICS.items():
        if f not in a or f not in b:
            continue
        if f == "way":
            keys = np.intersect1d(a["key"], b["key"])
            x, y = (rc.worst(o["key"], o["way"], n, keys) for o in (a, b))
        else:
            x, y = a[f], b[f]
        both = ~np.isnan(x) & ~np.isnan(y)
        u, v = pct(x[both], p), pct(y[both], p)
        out[k] = (u, v, 100 * (u / v - 1) if v > 1e-6 else np.nan)
    if "push" in a and "push" in b:
        u, v = np.median(a["push"], 0), np.median(b["push"], 0)
        out["push"], out["push_shoulder"] = (u[0], v[0], 100 * (u[0] / v[0] - 1)), (u[1], v[1], 100 * (u[1] / v[1] - 1))
    return out


def draw(rng):
    """One set of random errors: a factor for each motor type. Ranges ASSUMED (docs/design-metrics.md, motor uncertainty; rated torque: another cooling plate)."""
    f = lambda lo, hi, log=False: {i: float(np.exp(rng.uniform(np.log(lo), np.log(hi))) if log else rng.uniform(lo, hi)) for i in do.CAT if "@" not in i}  # noqa: E731
    return dict(peak=f(.9, 1.1), rated=f(.8, 1.1), inertia=f(.5, 2, True), fr=f(.3, 1.5), loss=float(rng.uniform(.05, .2)), spring=float(rng.uniform(.4, 2.0)))
