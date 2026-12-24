"""The hand force against published measurements (docs/design-validation/protocol.yaml, round 4): a Franka arm coming down on a spring with a load cell.
PYTHONPATH=robotnode/src:linkmsg/src python tools/validate_contact.py  ->  docs/design-validation/hand_force.json"""
import json
from pathlib import Path

import numpy as np
import yaml

from robotnode import drive_arch as da
from robotnode.control.kinematics import Kinematics

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "docs/design-validation"
T = yaml.safe_load((OUT / "protocol.yaml").read_text(encoding="utf-8"))["targets"]["hand_force"]["rows"]
JREF = np.array([.605721456] * 2 + [.462474144] * 2 + [.205544064] * 3)
PEAK = np.array([87.0] * 4 + [12.0] * 3)
kin = Kinematics(ROOT / "examples/robots/franka_fr3/fr3.urdf", [f"fr3_joint{i}" for i in range(1, 8)], "fr3_link8")
DOWN = np.diag([1.0, -1.0, -1.0])


def poses(x, z, n=60):
    rng, out = np.random.default_rng(1), []
    for _ in range(n * 6):
        try:
            q = kin.ik([x, 0, z], DOWN, q0=rng.uniform(kin.lower, kin.upper), restarts=1)[0]
        except ValueError:
            continue
        if np.linalg.norm(kin.tip_pose(q)[0] - [x, 0, z]) < 1e-3:
            out.append(np.asarray(q, float))
        if len(out) >= n:
            break
    return out


def mass(q, rotors):
    a = kin.jacobian(q)[2]
    return 1 / (a @ np.linalg.solve(kin.mass_matrix(q) + np.diag(JREF * rotors), a))


if __name__ == "__main__":
    res = {"rows": [], "mass": {}}
    P = {(x, z): poses(x, z) for x in (.498, .698) for z in (0.0, .1, .2, .3, .4)}
    M = {k: {r: [float(v) for v in np.percentile([mass(q, r) for q in Q], [10, 50, 90])] for r in (1, 0)} for k, Q in P.items() if Q}
    for k, v in M.items():
        print(k, len(P[k]), "poses  mass with rotors", np.round(v[1], 1), " links only", np.round(v[0], 1))
        res["mass"][f"x {k[0]} z {k[1]}"] = v
    for k, v, c, n in T:
        for name, x, f in (("C", .498, c), ("N", .698, n)):
            F = lambda z, r: v * np.sqrt(k * 1e3 * M[x, z][r][1])  # noqa: E731
            rng_ = [F(z, 1) for z in (0.0, .1, .2, .3, .4) if (x, z) in M]
            push = np.median([da.clamp_force(mass(q, 1), v, k * 1e3, da.push_capacity(kin.inverse_dynamics(q, np.zeros(7), np.zeros(7)), -kin.jacobian(q)[2], PEAK, -1.0), 100.0, .01)["peak"] for q in P[x, .2]])
            iso = v * np.sqrt(k * 1e3 / (1 / 5.54 + (1 / .6 if k == 75 else 1 / 40)))
            r = {"spring": k, "speed": v, "place": name, "measured": f, "predicted": F(.2, 1), "error": F(.2, 1) / f - 1, "over_height": [min(rng_), max(rng_)], "links_only": F(.2, 0), "with_drives": float(push), "iso_free_body": float(iso),
                 "implied_mass": (f / v) ** 2 / (k * 1e3)}
            res["rows"].append(r)
            print({a: (round(b, 2) if isinstance(b, float) else np.round(b, 0).tolist() if isinstance(b, list) else b) for a, b in r.items()})
    for key in ("predicted", "links_only", "with_drives", "iso_free_body"):
        e = np.array([r[key] / r["measured"] - 1 for r in res["rows"]])
        res[key] = {"within_25": int(np.sum(np.abs(e) <= .25)), "median_abs": float(np.median(np.abs(e))), "median": float(np.median(e))}
        print(key, res[key])
    (OUT / "hand_force.json").write_text(json.dumps(res, indent=1), newline="\n")
