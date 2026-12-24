"""S2: one change at a time on the reBot B601-RS, every change measured by the same metrics on the same job tasks (tools/study_job.yaml).
PYTHONPATH=robotnode/src:linkmsg/src python tools/study_changes.py GROUP      (motors1 motors2 motors3 ratio limits lengths1 lengths2 walls places springs: tools/study_cases.py)"""
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np
import study_cases as cs
import study_core as sc

import exprec

COL = ("load", "load_typical", "cycle", "cycle_typical", "hold_typical", "stop", "stop_typical", "push", "push_shoulder")
UNIT = dict(load="kg", load_typical="kg", cycle="kg", cycle_typical="kg", hold_typical="kg", stop="mm", stop_typical="mm", push="N", push_shoulder="N")
ABOUT = dict(load="largest load moved at 2 m/s2 in 90 % of the outer tasks, 85 % torque", load_typical="the same, median", cycle="load of an endless cycle (RMS torque = rated torque), 90 % of the cycles", cycle_typical="the same, median", hold_typical="load held still for ever, median of the outer tasks",
             stop="stop from 1 m/s with 2 kg, 90 % of the tasks, 85 % torque", stop_typical="the same, median", push="push that the arm feels in its hardest direction, median", push_shoulder="push that turns the shoulder motor, median")


def share(v, m):
    v = v[(v > 0) & ~np.isnan(m)]
    return [100 * float(np.mean(v == j)) for j in range(1, 7)]


def rows(names, R, base, n):
    out = []
    for k in names:
        a = R[k]
        c = sc.compare(a, base, n)
        r = dict(change=k, usd=a["usd"], extra_usd=a["usd"] - base["usd"], moving_kg=a["kg"], extra_kg=a["kg"] - base["kg"], reach_pct=100 * a["reach"], level_m=a["level"], fast_pct=100 * a["fast"])
        for m in COL:
            r[m], r[f"{m}_pct"] = c[m][0], c[m][2]
        for t, f in (("load", "load_joint"), ("cycle", "cycle_joint")):
            for j, v in enumerate(share(a[f], a[t])):
                r[f"{t}_limit_j{j + 1}"] = v
        out.append(r)
    return out


def show(r, base):
    lim = lambda t: " ".join(f"{j}:{r[f'{t}_limit_j{j}']:.0f}" for j in range(1, 7) if r[f"{t}_limit_j{j}"] > .5)  # noqa: E731
    return "%-46s $%+5.0f %+5.2fkg reach %4.1f fast %4.1f | load %5.2f %+4.0f%% typ %+4.0f%% | cycle %5.2f %+4.0f%% typ %5.2f %+4.0f%% | stop %6.1f %+4.0f%% typ %+4.0f%% | push %+4.0f%% sh %+4.0f%% | lim load %s cyc %s" % (r["change"][:46], r["extra_usd"], r["extra_kg"], r["reach_pct"], r["fast_pct"], r["load"], r["load_pct"], r["load_typical_pct"], r["cycle"], r["cycle_pct"], r["cycle_typical"], r["cycle_typical_pct"], r["stop"], r["stop_pct"], r["stop_typical_pct"], r["push_pct"], r["push_shoulder_pct"], lim("load"), lim("cycle"))


def raw(x, names, R):
    n = len(R[names[0]]["load"])
    rep = lambda f, m: (np.concatenate([[k] * m for k in names]), np.concatenate([R[k][f] for k in names]))  # noqa: E731
    a, v = rep("load", n)
    keep = ~np.isnan(v)
    x.table("outer", dict(change=a[keep], task=np.tile(np.arange(n), len(names))[keep], load_kg=v[keep], motor=rep("load_joint", n)[1][keep], hold_kg=rep("hold", n)[1][keep]), units=dict(load_kg="kg", hold_kg="kg"), about=dict(change="the change", task="number of the job task", load_kg=ABOUT["load"].split(" in 90")[0], motor="motor that stops it", hold_kg="load held still at the rated torque"))
    m = len(R[names[0]]["cycle"])
    a, v = rep("cycle", m)
    keep = ~np.isnan(v)
    x.table("cycles", dict(change=a[keep], cycle=np.tile(np.arange(m), len(names))[keep], load_kg=v[keep], motor=rep("cycle_joint", m)[1][keep]), units=dict(load_kg="kg"), about=dict(change="the change", cycle="number of the cycle", load_kg="load of an endless cycle", motor="motor that stops it"))
    W = [sc.rc.worst(R[k]["key"], R[k]["way"], n) for k in names]
    v = np.concatenate([np.where(np.isinf(w), 1e4, w) for w in W])
    keep = ~np.isnan(v)
    x.table("stops", dict(change=np.repeat(names, n)[keep], task=np.tile(np.arange(n), len(names))[keep], stop_mm=v[keep]), units=dict(stop_mm="mm"), about=dict(change="the change", task="number of the job task", stop_mm="stop with 2 kg, worst direction (10000: does not stop)"))


def table(x, out, name="changes"):
    x.table(name, {k: np.array([r[k] for r in out]) for k in out[0]}, units={k: u for k, u in UNIT.items()} | {f"{k}_pct": "%" for k in COL} | dict(usd="USD", extra_usd="USD", moving_kg="kg", extra_kg="kg", reach_pct="%", level_m="m", fast_pct="%"),
            about=dict(change="the change", usd="six motors and assumed parts", reach_pct="share of the drawn job tasks that are reached", level_m="level reach", fast_pct="share of tasks and directions where 1 m/s needs no more than the rated speed of any motor", moving_kg="links 2 to 5 with motors and parts") | ABOUT | {f"{k}_pct": "against the reBot, on what both arms can do" for k in COL} | {f"{t}_limit_j{j}": f"share of the {t} cases that motor {j} stops" for t in ("load", "cycle") for j in range(1, 7)})


if __name__ == "__main__":
    G = sys.argv[1]
    C, left = cs.group(G)
    C = {"reBot": {}} | C
    with exprec.run(f"study-changes-{G}", question=f"What does one change alone do to load, heat, stop, touch, price and mass? Group: {G}", inputs=[sc.do.BASE, sc.JOBFILE, sc.lib.FILE], settings=dict(job=sc.JOB, group=G, changes=C, left_out_no_room=left)) as x:
        with ProcessPoolExecutor(8) as ex:
            Q = sc.angles(ex, sorted({sc.geometry(c) for c in C.values()}, key=lambda g: g != (1.0,) * 4))
            pairs = sc.cycles(Q[(1.0,) * 4])
            R = dict(ex.map(sc.measure, [(k, c, Q[sc.geometry(c)], dict(pairs=pairs)) for k, c in C.items()]))
        out = rows(list(C), R, R["reBot"], sc.JOB["tasks"])
        for r in out:
            print(show(r, R["reBot"]))
        if left:
            print("no room:", left)
        if G in ("walls", "lengths1", "lengths2", "places", "final"):
            bm = {k: cs.beam(c, spring=R[k].get("spring_nm", 0.0)) for k, c in C.items()}
            x.table("beam", dict(change=np.array(list(bm))) | {f: np.array([v[f] for v in bm.values()]) for f in bm["reBot"]}, units=dict(stress_mpa="MPa", bend_weak_mm="mm", bend_strong_mm="mm", f1_hz="Hz", wall_mm="mm", drive_mm="mm"),
                    about=dict(change="the change", stress_mpa="largest stress, weak axis", safety="yield 276 MPa over stress", bend_weak_mm="bend of the two tubes at the tool under 2 kg, weak axis", bend_strong_mm="the same, strong axis", f1_hz="first frequency of the tubes with 2 kg", wall_mm="typical wall", drive_mm="give of the position controller under the same 2 kg"))
            for k, v in bm.items():
                print("%-46s" % k[:46], {a: round(b, 2) for a, b in v.items()})
        for k in C:
            if "spring_nm" in R[k]:
                print(k, "spring N m %.2f" % R[k]["spring_nm"])
        raw(x, list(C), R)
        table(x, out)
        x.metric("load", "outer", "load_kg", "p10", by="change", unit="kg", label="Load, 85 % torque", better="higher", reference="reBot"), x.metric("cycle", "cycles", "load_kg", "median", by="change", unit="kg", label="Load of an endless cycle, typical", better="higher", reference="reBot"), x.metric("stop", "stops", "stop_mm", "p90", by="change", unit="mm", label="Stop, 2 kg", better="lower", reference="reBot")
        x.finding("Calculated. Assumed: the cycle, efficiency 0.9 a stage, friction of most motors, prices and masses of added parts. No collisions.")
