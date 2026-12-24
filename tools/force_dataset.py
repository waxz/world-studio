"""Force control on a surface against REAL recorded forces (docs/design-validation/protocol.yaml, round 5): Pham and Pham 2019, Fig. 7, a Denso arm pressing with 5 N.
PYTHONPATH=robotnode/src:linkmsg/src python tools/force_dataset.py  ->  docs/design-validation/force_dataset.json"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import force_contact_study as study  # noqa: E402
from force_contact_study import loop  # noqa: E402

OUT = Path(__file__).resolve().parents[1] / "docs/design-validation"
D = json.loads((OUT / "data/pham2019_fig7.json").read_text())["CLf1"]
tf, F, tz, Z = (np.array(D[k]) for k in ("t_F", "F", "t_z", "z"))
# surface: stiffness N/m, landing seen in the record (s), the part looked at (s)
LAND = {"hard paper": (20e3, 7.0, 13.0), "carton": (4e3, 48.3, 52.2), "steel": (80e3, 14.7, 20.6), "aluminium": (60e3, 23.0, 28.7), "aluminium 2": (60e3, 31.6, 46.4)}
KINDS = {"our contact": "injected", "MuJoCo + stiffness": "MuJoCo, measured stiffness", "MuJoCo, default": "MuJoCo, default", "MuJoCo, stiff": "MuJoCo, stiff"}


def hits(t, f, level=2.5):
    """Of a bouncing record: the median peak (N) and the median time between hits (s); None when it does not bounce."""
    up = np.nonzero((f[:-1] < level) & (f[1:] >= level))[0]
    if len(up) < 5:
        return None
    pk = [f[a:b].max() for a, b in zip(up[:-1], up[1:])]
    return float(np.median(pk[1:])), float(np.median(np.diff(t[up])[1:]))


def landing(t, f):
    """The record from the first touch, on an even time axis of 1 s."""
    i = int(np.argmax(f > .3))
    return np.interp(np.arange(0, 1, .008), t[i:] - t[max(i - 1, 0)], f[i:])


def real(name):
    k, a, b = LAND[name]
    s = (tf >= a) & (tf <= b)
    return tf[s], F[s]


def swing(t, z):
    """How far the tool moves up and down (mm), the slow slope taken off."""
    return float(1e3 * np.ptp(z - np.polyval(np.polyfit(t, z, 1), t)))


def bench(kind, k, kp, ki, delay, kr, mass=10.0):
    """Peak (N), time between hits (s) and height swing (mm) of the loop with a robot that bends (kr, N/m) and an own total delay; no hits: the largest force."""
    old, study.DELAY = study.DELAY, delay
    try:
        S = loop(kind, 1 / (1 / k + 1 / kr), mass, T=8.0, ki=ki, kp=kp, gap=.002, full=True)
    finally:
        study.DELAY = old
    late = S[S[:, 0] > 5]
    h = hits(late[:, 0], late[:, 1]) if np.ptp(late[:, 1]) > 5 else None
    return {"bounces": h is not None, "peak_n": h[0] if h else float(S[:, 1].max()), "period_s": h[1] if h else None, "swing_mm": swing(late[:, 0], late[:, 2]), "S": S}


if __name__ == "__main__":
    air = [(21.3, 22.9), (29.5, 31.4), (47.1, 48.1)]                       # falling, no force
    v = [np.polyfit(np.linspace(a, b, 50), np.interp(np.linspace(a, b, 50), tz, Z), 1)[0] for a, b in air]
    ki = float(-np.median(v) / 5)
    print("speed in the air mm/s", np.round(np.array(v) * 1e3, 2), "-> integral gain", ki, "m/(N s)")
    R = {n: {"hits": hits(*real(n))} for n in LAND}
    print("real:", {n: r["hits"] and [round(x, 2) for x in r["hits"]] for n, r in R.items()})
    res = {"ki": ki, "real": {n: {"peak_n": r["hits"] and r["hits"][0], "period_s": r["hits"] and r["hits"][1]} for n, r in R.items()}, "models": {}, "curves": {}}
    for n in ("steel", "hard paper"):
        t, f = real(n)
        i = int(np.argmax(f > .3))
        res["curves"][f"real|{n}"] = [np.round(t[i - 1:] - t[i - 1], 3).tolist(), np.round(f[i - 1:], 2).tolist()]
    soft = ("hard paper", "carton")
    for name, kind in KINDS.items():
        def cost(kp, mass=10.0):
            e = [np.sqrt(np.mean((landing(*loop(kind, LAND[n][0], mass, T=3.0, ki=ki, kp=kp, gap=.002, full=True)[:, :2].T) - landing(*real(n))) ** 2)) for n in soft]
            return float(np.mean(e))
        grid = np.linspace(0, 3e-4, 31)
        c = [cost(kp) for kp in grid]
        kp = float(grid[int(np.argmin(c))])
        row = {"kp": kp, "soft_error_n": min(c), "surfaces": {}, "mass": {}}
        for n, (k, _, _) in LAND.items():
            S = loop(kind, k, 10.0, T=8.0, ki=ki, kp=kp, gap=.002, full=True)
            i = int(np.argmax(S[:, 1] > .3))
            h = hits(S[i:, 0], S[i:, 1])
            q = R[n]["hits"]
            late = S[S[:, 0] > 6, 1]
            bounce = h is not None and np.ptp(late) > 5
            row["surfaces"][n] = {"bounces": bool(bounce), "real_bounces": q is not None, "peak_n": h[0] if bounce else float(S[:, 1].max()), "period_s": h[1] if bounce else None,
                                  "peak_error": h[0] / q[0] - 1 if bounce and q else None, "period_error": h[1] / q[1] - 1 if bounce and q else None}
            if n in ("steel", "hard paper", "aluminium"):
                res["curves"][f"{name}|{n}"] = [np.round(S[i - 1:, 0] - S[i - 1, 0], 3).tolist(), np.round(S[i - 1:, 1], 2).tolist()]
        for mass in (2.0, 30.0):
            S = loop(kind, 80e3, mass, T=8.0, ki=ki, kp=kp, gap=.002, full=True)
            row["mass"][mass] = hits(S[:, 0], S[:, 1])
        s = row["surfaces"]
        row["right_state"] = sum(x["bounces"] == x["real_bounces"] for x in s.values())
        e = [abs(x[k]) if x[k] is not None else 9 for n, x in s.items() if x["real_bounces"] for k in ("peak_error", "period_error")]
        row["numbers_within_25"] = int(np.sum(np.array(e) <= .25))
        res["models"][name] = row
        print(f"\n{name}: kp {kp:.2e}, error on the soft ones {min(c):.2f} N; state right {row['right_state']}/5; numbers within 25 %: {row['numbers_within_25']}/6; steel with 2 / 30 kg {row['mass']}")
        for n, x in s.items():
            print("   ", n, {a: round(b, 3) if isinstance(b, float) else b for a, b in x.items()})
    # step 2: the robot's own delay and bending, from steel only
    for n in LAND:
        _, a, b = LAND[n]
        w = (tz > a + 1) & (tz < b - 1)
        res["real"][n]["swing_mm"] = swing(tz[w], Z[w]) if R[n]["hits"] else None
    res["step2"] = {}
    q = res["real"]["steel"]
    for name in ("our contact", "MuJoCo + stiffness"):
        kind, kp = KINDS[name], res["models"][name]["kp"]
        best = None
        for delay in np.arange(.036, .0721, .004):
            for kr in (40e3, 60e3, 80e3, 100e3, 150e3, 250e3, 1e9):
                x = bench(kind, 80e3, kp, ki, delay, kr)
                if x["bounces"]:
                    c = float(np.sqrt(np.mean([(x[m] / q[m] - 1) ** 2 for m in ("peak_n", "period_s", "swing_mm")])))
                    if best is None or c < best[0]:
                        best = (c, float(delay), kr)
        out = {"delay_s": best[1], "robot_n_mm": best[2] / 1e3, "steel_misfit": best[0], "surfaces": {}}
        print(f"\nstep 2, {name}: delay {best[1] * 1e3:.0f} ms, robot {best[2] / 1e3:g} N/mm, misfit on steel {best[0]:.2f}")
        for n, (k, _, _) in LAND.items():
            x = bench(kind, k, kp, ki, best[1], best[2])
            S, y = x.pop("S"), res["real"][n]
            if n in ("steel", "aluminium", "hard paper"):
                i = int(np.argmax(S[:, 1] > .3))
                res["curves"][f"{name}, step 2|{n}"] = [np.round(S[i - 1:, 0] - S[i - 1, 0], 3).tolist(), np.round(S[i - 1:, 1], 2).tolist()]
            x["errors"] = {m: x[m] / y[m] - 1 for m in ("peak_n", "period_s", "swing_mm")} if x["bounces"] and y["peak_n"] else None
            out["surfaces"][n] = x
            print("   ", n, "real", {a: b and round(b, 2) for a, b in y.items()}, "sim", {a: (round(b, 2) if isinstance(b, float) else b if not isinstance(b, dict) else {c: round(d, 2) for c, d in b.items()}) for a, b in x.items()})
        res["step2"][name] = out
    t, f = real("aluminium")
    i = int(np.argmax(f > .3))
    res["curves"]["real|aluminium"] = [np.round(t[i - 1:] - t[i - 1], 3).tolist(), np.round(f[i - 1:], 2).tolist()]
    (OUT / "force_dataset.json").write_text(json.dumps(res), newline="\n")
