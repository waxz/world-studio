"""Why the arm of Pham and Pham hits the metal every 0.3 s: one cycle taken apart, and what changes the time between hits (tools/force_dataset.py's step 2 model, aluminium).
PYTHONPATH=robotnode/src:linkmsg/src python tools/bounce_cycle.py  ->  docs/design-validation/bounce_cycle.json"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import force_dataset as fd  # noqa: E402

R = json.loads((fd.OUT / "force_dataset.json").read_text())
ki, kp = R["ki"], R["models"]["our contact"]["kp"]
delay, kr = R["step2"]["our contact"]["delay_s"], R["step2"]["our contact"]["robot_n_mm"] * 1e3


def phases(t, f, level=.3):
    """The median time in contact and in the air (s)."""
    c = f > level
    up, dn = t[1:][~c[:-1] & c[1:]], t[1:][c[:-1] & ~c[1:]]
    on = [dn[dn > u][0] - u for u in up if np.any(dn > u)]
    off = [up[up > x][0] - x for x in dn if np.any(up > x)]
    return float(np.median(on)), float(np.median(off))


if __name__ == "__main__":
    out = {"delay_s": delay, "real": {}, "scan": {}}
    for n in ("steel", "aluminium", "aluminium 2"):
        t, f = fd.real(n)
        g = np.arange(t[0] + .5, t[-1] - .5, .004)               # (the figure keeps the corners of the curve: straight lines between them)
        out["real"][n] = phases(g, np.interp(g, t, f))
        print("real", n, "contact %.2f s, air %.2f s" % out["real"][n])
    x = fd.bench("injected", 60e3, kp, ki, delay, kr)
    S = x["S"][x["S"][:, 0] > 5]
    on, off = phases(S[:, 0], S[:, 1])
    i = [k for k in range(1, len(S)) if S[k - 1, 1] < .3 <= S[k, 1]][1]
    C = S[i - 6:i + 60]
    out["sim"] = {"contact_s": on, "air_s": off, "period_s": x["period_s"], "highest_mm": 1e3 * float(S[:, 2].max()), "deepest_mm": -1e3 * float(S[:, 2].min()), "peak_n": x["peak_n"],
                  "cycle": {"t_ms": np.round(1e3 * (C[:, 0] - S[i - 1, 0]), 1).tolist(), "f": np.round(C[:, 1], 3).tolist(), "z_mm": np.round(1e3 * C[:, 2], 4).tolist()}}
    print({k: v for k, v in out["sim"].items() if k != "cycle"})

    def per(**k):
        a = {"kind": "injected", "k": 60e3, "kp": kp, "ki": ki, "delay": delay, "kr": kr, "mass": 10.0, **k}
        r = fd.bench(**a)
        return r["period_s"], r["peak_n"], r["bounces"]
    out["scan"]["delay_ms"] = [[d, *per(delay=d / 1e3)] for d in (16, 24, 32, 40, 48, 56, 64, 72, 80)]
    out["scan"]["mass_kg"] = [[m, *per(mass=m)] for m in (3.0, 10.0, 30.0)]
    out["scan"]["gain_x"] = [[g, *per(ki=ki * g, kp=kp * g)] for g in (.25, .5, .75, 1.0, 1.25)]
    out["scan"]["stiffness"] = [[k / 1e3, *per(k=k)] for k in (10e3, 20e3, 40e3, 60e3, 80e3)]
    for k, v in out["scan"].items():
        print(k, [[None if y is None else round(y, 3) for y in r] for r in v])
    m = 10.0
    k_ = 1 / (1 / 60e3 + 1 / kr)
    out["spring_mass_period_s"] = float(2 * np.pi * np.sqrt(m / k_))
    print("a 10 kg mass on this spring would swing in", round(out["spring_mass_period_s"], 3), "s")
    (fd.OUT / "bounce_cycle.json").write_text(json.dumps(out), newline="\n")
