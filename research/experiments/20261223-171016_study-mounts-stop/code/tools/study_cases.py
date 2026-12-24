"""The changes of the studies S2 and S3, in one place (read by tools/study_changes.py, study_draws.py, study_pairs.py). ASSUMED prices of added parts (USD, to be quoted): belt set 60, bars 80, spring 40;
ASSUMED masses: belt parts 0.30 kg and bars 0.25 kg on the upper arm (besides 0.05 kg of the search), spring 0.3 kg on the base (does not move)."""
import json

import numpy as np
import study_core as sc

BELT_USD, BAR_USD, SPRING_USD, WRIST_USD = 60.0, 80.0, 40.0, 90.0
AT = dict(elbow_at="shoulder")
B = dict(d=AT, ground=True)
BELT = B | dict(loss=.1, parts=.30, usd=BELT_USD)
BAR = B | dict(loss=0.0, parts=.25, usd=BAR_USD, window=(28, 153))
FACT = (.5, .667, .8, 1.25, 1.5, 2.0)
SHORT = {"robstride_rs06": "RS06", "robstride_rs00": "RS00", "damiao_dm_j4310_2ec": "DM-J4310", "damiao_dm_j4340_2ec": "DM-J4340", "damiao_dm_j4340p_2ec_24v": "DM-J4340P", "damiao_dm_j8009p_2ec": "DM-J8009P", "cubemars_ak10_9_v3_kv60": "AK10-9", "cubemars_ak45_10_v3_kv75": "AK45-10", "cubemars_ak60_6_v3_kv80": "AK60-6",
         "cubemars_ak70_10_kv100": "AK70-10", "cubemars_ak70_9_v3_kv60": "AK70-9", "cubemars_ak80_8_kv60": "AK80-8", "cubemars_ak80_9_v3_kv100": "AK80-9", "cubemars_ake60_8_kv80": "AKE60-8", "cubemars_ake80_8_kv30": "AKE80-8", "myactuator_rmd_x6_6": "RMD-X6", "myactuator_rmd_x8_9": "RMD-X8"}


def level(lu, lf):
    return sc.rc.level_reach(sc.REBOT | dict(lu=lu, lf=lf))


def equal_reach(lu):
    """The forearm factor that keeps the level reach (halving)."""
    want, lo, hi = level(1, 1), .5, 1.6
    for _ in range(30):
        m = (lo + hi) / 2
        lo, hi = (m, hi) if level(lu, m) < want else (lo, m)
    return round((lo + hi) / 2, 4)


def motors(js):
    out, left = {}, []
    for j in js:
        for i in sc.IDS:
            if i == sc.REBOT[f"m{j}"]:
                continue
            ch = dict(d={f"m{j}": i})
            if sc.dd.room(sc.REBOT | ch["d"]) > 0:
                left.append((j, SHORT[i]))
                continue
            out[f"J{j} {SHORT[i]}"] = ch
    return out, left


def group(g):
    """{name: change}, notes."""
    if g in ("motors1", "motors2", "motors3"):
        return motors(dict(motors1=(1, 2), motors2=(3, 4), motors3=(5, 6))[g])
    if g == "ratio":
        n0 = {j: sc.MOTORS[sc.REBOT[f"m{j}"]]["ratio"] for j in range(1, 7)}
        return {f"J{j} N {n0[j]}->{n0[j] * f:.3g}": dict(d={f"m{j}": f"{sc.REBOT[f'm{j}']}@{n0[j] * f:.4g}"}) for j in range(1, 7) for f in FACT}, []
    if g == "limits":
        out = {f"J{j} {k} +20 %": {k: {j: 1.2}} for k in ("peak", "rated") for j in range(1, 7)}
        out |= {f"all peak x {f}": dict(peak={j: f for j in range(1, 7)}) for f in (.7, .85, 1 / .85)}
        return out | {f"all rated x {f}": dict(rated={j: f for j in range(1, 7)}) for f in (.7, .85, 1.2, 1.5)}, []
    if g in ("lengths1", "lengths2"):
        nm = dict(lu="upper arm", lf="forearm", la="wrist 4-5", lb="wrist 5-6")
        out = {f"{nm[k]} x {f}": dict(d={k: f}) for k, F in (("lu", (.8, .9, 1.1, 1.2)), ("lf", (.8, .9, 1.1, 1.2)), ("la", (.6, .8, 1.2)), ("lb", (1.2, 1.4))) for f in F}
        if g == "lengths1":
            return {k: v for k, v in out.items() if "wrist" not in k}, []
        return {k: v for k, v in out.items() if "wrist" in k} | {f"same reach: upper x {u}, fore x {(f := equal_reach(u)):.2f}": dict(d=dict(lu=u, lf=f)) for u in (.8, .9, 1.1, 1.2)}, []
    if g == "walls":
        out = {f"{n} wall x {f}": dict(d=dict.fromkeys(k, f)) for n, k in (("upper arm", ("wu",)), ("forearm", ("wf",)), ("both", ("wu", "wf"))) for f in (.5, .7, .85, 1.5, 2.0)}
        return out, []
    if g == "places":
        out = {"A: elbow motor on the upper arm": dict(d=AT, usd=BELT_USD), "B: base side, ideal": B, "B: belt (main)": BELT, "B: bars, 125 deg": BAR}
        out |= {f"B: belt, extra loss {f}": BELT | dict(loss=f) for f in (0.0, .05, .2)}
        return out | {"wrist motors at the elbow": dict(d=dict(wrist_at="elbow"), usd=WRIST_USD), "motor 4 at the elbow, belt": dict(d=dict(m4_at="elbow"), usd=40.0), "B belt + motor 4 at the elbow": BELT | dict(d=AT | dict(m4_at="elbow"), usd=BELT_USD + 40.0), "B belt + wrist motors at the elbow": BELT | dict(d=AT | dict(wrist_at="elbow"), usd=BELT_USD + WRIST_USD)}, []
    if g == "final":
        import study_pairs as sp                                                         # (chosen after case 1 was seen)
        return {" + ".join(k): sp.join(k) for k in (("spring", "J4 J4340P"), ("spring", "J4 J4340P", "J1 RS00"), ("wrist", "spring", "J4 J4340P", "J1 RS00"), ("spring", "J4 N12.5", "J1 RS00"), ("J2 J8009P", "J4 J4340P", "J1 RS00"))}, []
    if g == "wrists":
        W = dict(d=dict(wrist_at="elbow"), usd=WRIST_USD)
        out = {f"wrist motors at the elbow, extra loss {f}": W | dict(wrist_loss=f) for f in (0.0, .05, .1, .2)}
        out |= {f"the same, belts over joint 4, signs {a:+d} {b:+d}": W | dict(couple=(a, b)) for a in (1, -1) for b in (1, -1)}
        return out | {f"the same, {k} kg of parts more on the forearm": W | dict(fore=k) for k in (.2, .4)}, []
    if g == "springs":
        sp = lambda kg, fr: dict(spring=dict(kg=kg, fr=fr), usd=SPRING_USD)  # noqa: E731
        out = {f"spring for {kg} kg, friction {fr}": sp(kg, fr) for kg, F in ((0, (0, .5)), (1, (0, .25, .5, 1.0, 2.9)), (2, (0, .5))) for fr in F}
        return out | {f"B belt + spring for {kg} kg, friction {fr}": BELT | dict(spring=dict(kg=kg, fr=fr), usd=BELT_USD + SPRING_USD) for kg, fr in ((0, .5), (1, 0), (1, .5))}, []
    raise ValueError(g)


GROUPS = ("motors1", "motors2", "motors3", "ratio", "limits", "lengths1", "lengths2", "walls", "places", "wrists", "springs")
E_AL, YIELD, RHO, MIN_WALL = 69e9, 276e6, 2700, 2.0
SEC = json.loads((sc.do.OUT / "link_section.json").read_text())


def beam(ch, load=2.0, spring=0.0):
    """The two tubes as beams, wall factor on area and second moment (outer shape kept). Stress: the largest moment the drives can put in (shoulder peak and the spring; joint 4's peak carried back to the elbow), weak axis, plus the pull of a belt or bar.
    Bend at the tool: load and stretched arm, weak and strong axis. First frequency from this stiffness and the mass felt at the tool."""
    d = sc.REBOT | ch.get("d", {})
    arm = sc.Arm(ch | {"spring": None}) if ch.get("spring") else sc.Arm(ch)
    l = np.array([.236 * d["lu"], .228 * d["lf"]])                                        # noqa: E741
    a = .28 + 1e-3 * (104 * (d["la"] - 1) + 60.3 * (d["lb"] - 1))
    w = np.array([d.get("wu", 1.0), d.get("wf", 1.0)])
    pull = {0: 0.0}
    axial = 0.0 if not ch.get("ground") else 34.2 / .03 if "window" not in ch else 1850.0
    out = {}
    s = SEC["upper arm"], SEC["forearm"]
    Mb = np.array([arm.peak[1] + spring, arm.peak[3] / .29 * (.29 + l[1])])                      # link_section.py's cases with this arm's motors
    st0 = np.array([s[0]["stress_weak_mpa"] / 36.0, s[1]["stress_weak_mpa"] / SEC["forearm"]["moment_nm"]])
    area = np.array([s[0]["area_mm2"][0], s[1]["area_mm2"][0]])
    sig = st0 * Mb / w + np.array([axial, 0]) / (area * w)
    for n in ("weak", "strong"):
        I = np.array([x[f"I_{n}_mm4"][1] for x in s]) * 1e-12 * w
        c = (((a + l[1] + l[0]) ** 3 - (a + l[1]) ** 3) / I[0] + ((a + l[1]) ** 3 - a ** 3) / I[1]) / (3 * E_AL)
        out[n] = 1e3 * load * 9.81 * c
        out[f"k_{n}"] = 1 / c
    q = sc.rc.level_pose(arm.joint)
    J = arm.joint.jacobian(q)[:3]
    a_ = J[2]
    me = 1 / (a_ @ np.linalg.solve(arm.joint.mass_matrix(q) + np.diag(arm.jref) + load * J.T @ J, a_))
    del pull
    return dict(stress_mpa=float(sig.max()), safety=float(YIELD / 1e6 / sig.max()), bend_weak_mm=out["weak"], bend_strong_mm=out["strong"], f1_hz=float(np.sqrt(out["k_weak"] / me) / 2 / np.pi), wall_mm=float(2.8 * w.min()), drive_mm=float(1e3 * load * 9.81 * (a_ ** 2 / sc.rc.sm.KP).sum()))
