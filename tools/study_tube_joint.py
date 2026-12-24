"""What do the screws and pins between the straight plates and the aluminium tube of the closed links carry at the motors' peak torque?
Every fastener is a rigid spot of 9 mm across. A screw joins in all directions while friction holds; a pin only along the plate. Units N, mm, N m where named."""
import multiprocessing as mp
import os

os.environ.setdefault("OMP_NUM_THREADS", "8")
os.environ.setdefault("MKL_NUM_THREADS", "8")
import numpy as np

import fea_joint as fj
import study_links as L

NEXT = dict(upper=36., fore=14.)                     # N m: motor at the far end of the link (elbow; wrist)
STEP, MU, PEAK = 14., .15, 36.                       # second row this far from the first, towards the middle; friction assumed; N m of shoulder and elbow motor
SIDE = 48.                                           # N across the stretched arm at the tool: peak torque of the base motor over 0.75 m
HARD = 1e8                                           # N/mm, N mm/rad: stiffness of a fastener


def rows(link, long):
    a = L.ARM[link]
    s = list(a["sx"])
    if long:
        s = [s[0], s[1] + a["add"]] if link == "upper" else [s[0] - a["add"], s[1]]
    return s, [s[0] + STEP, s[1] - STEP], a["sy"], sum(a["sy"]) / 2


def spots(link, long):
    s, i, sy, m = rows(link, long)
    out = {}
    for v in (-1, 1):
        for k in (0, 1):
            for j in (0, 1):
                out[f"old{k}{j}{v:+d}"] = s[k], sy[j], v
                out[f"new{k}{j}{v:+d}"] = i[k], sy[j], v
            out[f"pin{k}{v:+d}"] = i[k], m, v
    return out


def body(job):
    link, kind, long, size = job
    if kind in L.ELBOW:
        return job, *L.body(("fore", kind, False, size))[1:3]
    a = L.ARM[link]
    P, T, mat, _ = L.mesh(f"{link}, {kind}", [lambda: L.plates(link, True) if kind == "plates" else L.core(link, 2.)], None, size)
    tip = a["tip"]
    if long:
        x0, x1 = a["cut"]
        P = P.copy()
        if link == "upper":
            P[:, 0] += np.clip((P[:, 0] - x0) / (x1 - x0), 0, 1) * a["add"]
            tip = tip[0] + a["add"], tip[1]
        else:
            P[:, 0] -= np.clip((x1 - P[:, 0]) / (x1 - x0), 0, 1) * a["add"]
            tip = tip[0] - a["add"], tip[1]
    names, sets = [], []
    def add(n, f, ref):
        names.append(n)
        sets.append((f, ref))
    if kind == "plates":
        if link == "upper":
            add("hub", L.near(*a["hub"], a["rh"]), (*a["hub"], 0))
        else:
            for v in (-1, 1):
                for k, q in enumerate(L.PAD):
                    add(f"pad{k}{v:+d}", L.near(*q, 4.6, v), (*q, v * (L.ZI + L.T0)))
                for k, q in enumerate(L.BAR):
                    add(f"bar{k}{v:+d}", L.near(*q, 4.6, v), (*q, v * L.ZI))
        add("tip", L.near(*tip, a["rt"]), (*tip, 0))
    for n, (x, y, v) in spots(link, long).items():
        add(kind[0] + n, (lambda X, f=L.near(x, y, 4.6, v): f(X) & (np.abs(X[2]) > L.ZI - 2.05)), (x, y, v * L.ZI))
    return job, names, L.condense(P, T, mat, (L.E_AL, 1.), sets)[0]


def solve(R, link, long, size, glue, pins):
    """forces of the fasteners. glue: screws that friction holds; pins: along the plate only; every screw always holds the plates against the tube (z)"""
    a = L.ARM[link]
    B = [R[link, k, long, size] for k in ("plates", "tube")] + ([R["fore", k, False, size] for k in L.ELBOW] if link == "fore" else [])
    names = list(dict.fromkeys(n for b in B for n in b[0]))
    at = lambda n: 6 * names.index(n)
    K = np.zeros((6 * len(names),) * 2)
    for n, k in B:
        i = np.concatenate([at(q) + np.arange(6) for q in n])
        K[np.ix_(i, i)] += k
    sp = [n for n in spots(link, long) if n[:3] in glue + pins or n[:3] == "old"]
    tie = {n: (0, 1, 2, 3, 4, 5) if n[:3] in glue else (0, 1) if n[:3] in pins else (2,) for n in sp}
    for n, d in tie.items():
        for q in d:
            i, j = at("p" + n) + q, at("t" + n) + q
            K[[i, j], [i, j]] += HARD
            K[[i, j], [j, i]] -= HARD
    fixed = {at("hub") + i for i in range(6)} | ({at("hub2") + i for i in range(3)} if link == "fore" else set())
    free = [i for i in range(len(K)) if i not in fixed]
    span = a["tip"][0] - a["hub"][0]
    span += np.sign(span) * a["add"] * long
    arm = a["out"] * (a["rest"] + (L.ARM["fore"]["add"] if long and link == "upper" else 0))       # from the tip to the tool
    t, G = at("tip"), np.zeros((len(K), 5))
    f = PEAK * 1000 / abs(span + arm)
    G[t + 1, 0], G[t + 5, 0] = f, f * arm                                                          # weight at the tool until the motor is at its peak
    G[t + 1, 1] = PEAK * 1000 / abs(span)                                                          # push at the next joint
    G[t + 5, 2] = NEXT[link] * 1000                                                                      # pure moment: the next motor at its peak
    G[t + 2, 3], G[t + 4, 3] = SIDE, -SIDE * arm                                                   # sideways at the tool
    G[t + 1, 4], G[t + 5, 4] = L.F, L.F * arm                                                      # 2 kg at rest
    u = np.zeros_like(G)
    u[free] = np.linalg.solve(K[np.ix_(free, free)], G[free])
    out = []
    for c, case in enumerate(("weight at the tool", "push at the next joint", "moment of the next motor", "sideways at the tool", "2 kg at rest")):
        w = {n: HARD * (u[at("p" + n):at("p" + n) + 3, c] - u[at("t" + n):at("t" + n) + 3, c]) for n in sp}
        side = {n: float(np.hypot(*q[:2])) for n, q in w.items() if n[:3] in glue + pins}
        out.append(dict(link=link, length="x 1.3" if long else "as built", load=case, screw_side_N=max([v for n, v in side.items() if n[:3] in glue], default=0.), pin_side_N=max([v for n, v in side.items() if n[:3] in pins], default=0.),
                        screw_pull_N=max(abs(float(w[n][2])) for n in w if 2 in tie[n]), move_mm=float(G[:, c] @ u[:, c] / max(abs(G[t + 1:t + 3, c]).max(), 1e-9)) if c != 2 else np.nan))
    return out


DESIGNS = [("8 screws (as drawn)", ("old",), ()), ("16 screws", ("old", "new"), ()), ("8 screws and 4 pins, friction holds", ("old",), ("pin",)), ("4 pins alone, friction gone", (), ("pin",)),
           ("8 pins in the second row alone, friction gone", (), ("new",)), ("8 screws and 8 pins, friction holds", ("old",), ("new",))]


def main(size=5.):
    import exprec
    jobs = [(k, n, g, size) for g in (False, True) for k in ("fore", "upper") for n in ("plates", "tube")] + [("fore", n, False, size) for n in L.ELBOW] + [("upper", n, False, size * .7) for n in ("plates", "tube")]
    with exprec.run("study-tube-joint", question="What do the fasteners between plates and tube of the closed links carry at the motors' peak torque, and which fix holds without relying on friction?",
                    inputs=[L.D / "Metal_Parts" / f"{n}.step" for n in ("2-RSM3-ROTATOR-L", "2-RSM3-ROTATOR-R", "2-SPACE-UP-2")], settings=dict(peak_Nm=PEAK, next_motor_Nm=NEXT, sideways_N=SIDE, friction=MU, second_row_mm=STEP, mesh_mm=size)) as x:
        with mp.get_context("spawn").Pool(3) as pool:
            R = {j: (n, k) for j, n, k in pool.imap_unordered(body, jobs, chunksize=1)}
        t = [dict(design=d) | r for d, g, p in DESIGNS for link in ("upper", "fore") for long in (False, True) for r in solve(R, link, long, size, g, p)]
        x.table("fasteners", {k: [r[k] for r in t] for k in t[0]}, units=dict(screw_side_N="N", pin_side_N="N", screw_pull_N="N", move_mm="mm"), note="largest fastener; 'friction gone': screws only keep the plates against the tube; move: of the tool or the loaded joint")
        fine = [dict(mesh_mm=s, design=d) | r for s in (size, size * .7) for d, g, p in (DESIGNS[0], DESIGNS[3], DESIGNS[4]) for r in solve(R, "upper", False, s, g, p)]
        x.table("mesh_check", {k: [r[k] for r in fine] for k in fine[0]}, note="the same with a finer mesh")
        for d, _, _ in DESIGNS:
            q = [r for r in t if r["design"] == d]
            for c in dict.fromkeys(r["load"] for r in q):
                print(d, "|", c, "|", " ".join(f"{r['link']} {r['length']}: {r['screw_side_N']:.0f}/{r['pin_side_N']:.0f}/{r['screw_pull_N']:.0f} {r['move_mm']:.2f};" for r in q if r["load"] == c))
        for r in fine:
            print(r["mesh_mm"], r["design"], r["load"], *(round(r[k]) for k in ("screw_side_N", "pin_side_N", "screw_pull_N")))
        grip = {g: MU * fj.preload(3, y)[0] for g, y in (("A2-70", 450.), ("8.8", 640.))}
        print("grip", grip)
        worst = lambda d, k: max(r[k] for r in t if r["design"] == d and r["load"] != "2 kg at rest")
        x.finding(f"At peak torque a screw of the 8 drawn ones must hold {worst(DESIGNS[0][0], 'screw_side_N'):.0f} N by friction and can hold {grip['8.8']:.0f} N (8.8) or {grip['A2-70']:.0f} N (A2-70). "
                  f"Without any friction, 4 pins would carry {worst(DESIGNS[3][0], 'pin_side_N'):.0f} N each and 8 pins {worst(DESIGNS[4][0], 'pin_side_N'):.0f} N.")


if __name__ == "__main__":
    main()
