"""Which drives, and where? The design tests (robotnode/design_tests.py) on the reBot B601-RS with its drives swapped and its wrist drives moved to the elbow.

    PYTHONPATH=robotnode/src:linkmsg/src python tools/design_study.py      (writes docs/design-validation/study.json)

Drive values: docs/hybrid-drive-study (datasheets; friction estimated as 5 % of rated). Moving a drive is not free: the belt or cable to the joint is ASSUMED to
weigh 0.05 kg (half-way along the forearm), to add 0.1 N m of friction and to lose 5 %.
"""
import json
from pathlib import Path

import numpy as np

from robotnode.config import load
from robotnode.control.kinematics import Kinematics
from robotnode.design_tests import add_mass, design_metrics
from robotnode.drive_arch import backdrive_torque

ROOT = Path(__file__).resolve().parents[1]
DRIVES = {"RS06": dict(N=9, rated=11, peak=36, jref=.00998, fr=.55, eta=.9, m=.621), "RS00": dict(N=10, rated=5, peak=14, jref=.00157, fr=.25, eta=.9, m=.310),
          "4340P": dict(N=40, rated=9, peak=27, jref=.039, fr=.45, eta=.81, m=.375)}
BUILT = ["RS06"] * 3 + ["RS00"] * 3
TYPES = {"All QDD (as built)": BUILT, "Hybrid: QDD arm, 40:1 wrist": ["RS06"] * 3 + ["4340P"] * 3, "All 40:1": ["4340P"] * 6}


def take_off(kin, joint, m):
    """A drive of m kg taken off the link after `joint`: the link's mass and inertia scaled down. (Its drive is most of what these links weigh, and the
    URDF does not say where in the link it sits.)"""
    b = kin.order[joint]
    Y = kin.model.inertias[b]
    f = (Y.mass - m) / Y.mass
    if f <= 0.02:
        raise ValueError(f"the link after joint {joint + 1} weighs {Y.mass:.3f} kg, less than its drive's {m} kg")
    kin.model.inertias[b] = kin.pin.Inertia(Y.mass * f, Y.lever, Y.inertia * f)
    kin.data = kin.model.createData()


cfg = load(ROOT / "examples/rebot_b601_rs/rebot_b601_rs_mit.yaml")
RELOC = dict(m=.05, fr=.1, loss=.05)


def evaluate(ds, moved, drives, reloc, n=300):
    kin = Kinematics(cfg.robot.urdf, list(cfg.robot.joints), cfg.robot.tip)
    d = [dict(drives[x]) for x in ds]
    for j in range(2, 6):          # joint j+1's drive sits on the link before it, at the joint (the first two on the base column: no lever, no matter)
        at = kin.model.jointPlacements[kin.order[j]].translation.copy()
        old, new = DRIVES[BUILT[j]]["m"], d[j]["m"]
        if moved and j >= 3:
            take_off(kin, j - 1, old)
            add_mass(kin, 2, new, [0, 0, 0])               # on the forearm, at the elbow's axis
            add_mass(kin, 2, reloc["m"], kin.model.jointPlacements[kin.order[3]].translation / 2)
            d[j]["fr"] += reloc["fr"]
            for k in ("rated", "peak", "eta"):
                d[j][k] *= 1 - reloc["loss"]
        elif new != old:
            take_off(kin, j - 1, old)
            add_mass(kin, j - 1, new, at)
    col = lambda k: np.array([x[k] for x in d], float)  # noqa: E731
    return design_metrics(kin, col("jref"), col("peak"), col("rated"), backdrive_torque(col("fr"), col("N"), np.minimum(col("eta"), 1.0), 0.02), n=n)


if __name__ == "__main__":
    out = []
    for name, ds in TYPES.items():
        for moved in (False, True):
            r = evaluate(ds, moved, DRIVES, RELOC)
            out.append(dict(design=name, wrist="at the elbow" if moved else "at the joints", **{k: None if v is None else round(v, 3) for k, v in r.items()}))
            print(f"{name:30s} {out[-1]['wrist']:14s}", {k: v for k, v in out[-1].items() if k not in ("design", "wrist")})
    # does the verdict survive wrong inputs? each drive's values off by a factor, the same for every design that uses the drive; the cost of moving x 0.5-2
    rng = np.random.default_rng(0)
    N = 100
    keys = ("payload_kg", "stop_mm", "push_hard_n", "tip_mass_kg")
    win = {}
    names = list(TYPES)
    for _ in range(N):
        dr = {x: {**v, **{k: v[k] * rng.uniform(.75, 1.25) for k in ("peak", "rated", "jref")}, "fr": v["fr"] * 2 ** rng.uniform(-1, 1)} for x, v in DRIVES.items()}
        rl = {k: v * 2 ** rng.uniform(-1, 1) for k, v in RELOC.items()}
        R = {(a, m): evaluate(TYPES[a], m, dr, rl, n=60) for a in names for m in (False, True)}
        q, h, g = names
        better = lambda x, y, k: x[k] is not None and (y[k] is None or (x[k] > y[k] if k == "payload_kg" else x[k] < y[k]))  # noqa: E731
        for label, x, y in ((f"wrist drives at the elbow beat at the joints ({q})", (q, True), (q, False)), (f"wrist drives at the elbow beat at the joints ({h})", (h, True), (h, False)),
                            ("all QDD beats the hybrid", (q, False), (h, False)), ("all QDD beats all 40:1", (q, False), (g, False))):
            for k in keys:
                win.setdefault(label, dict.fromkeys(keys, 0))[k] += int(better(R[x], R[y], k))
    print("share of", N, "draws with wrong inputs in which the first is better:")
    for k, v in win.items():
        print(" ", k, v)
    (ROOT / "docs/design-validation/study.json").write_text(json.dumps(dict(designs=out, draws=N, first_better=win), indent=1), encoding="utf-8")
