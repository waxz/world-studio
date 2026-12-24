"""What a free elbow changes: the metrics of a seven-joint arm over its self-motion (research/arm-codesign/).
  arms       OpenArm 2.0 (Enactic, its URDF; motors as its page says) and the reBot B601-RS with one more joint, a roll of the upper arm about its length (RS00 or RS06, 0.15 kg of housing)
  tasks      the tool's place and direction of random poses in the work zone
  self-motion  the tool held, the elbow moved both ways until a joint limit, in steps of 0.03 rad (null space, corrected back to the task): one connected piece of all solutions
             P (load at 2 m/s^2, peak torque) along it: at the random start, the best, the least; the swivel angle's width (elbow about the line shoulder-wrist)
  reach      random tasks (place in the zone, any tool direction): the share the reBot reaches with six and with seven joints; the load of both at the tasks both reach, the best solution found
PYTHONPATH=robotnode/src:linkmsg/src python tools/seven_joints.py  ->  docs/design-validation/seven_joints.json"""
import json
import sys
import tempfile
import xml.etree.ElementTree as ET
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import exprec  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "docs/design-validation"
UP = np.array([0, 0, 1.0])


def arm(n):
    """(kin, rotor inertia, peak, [shoulder, elbow, wrist] frames)"""
    from robotnode import actuator_library as lib
    from robotnode.control.kinematics import Kinematics
    from robotnode.design_tests import add_mass
    if n == "OpenArm 2.0":
        ids = ["damiao_dm_j8009p_2ec"] * 2 + ["damiao_dm_j4340p_2ec_24v", "damiao_dm_j4340_2ec"] + ["damiao_dm_j4310_2ec"] * 3
        k, fr = Kinematics(ROOT / "examples/robots/openarm_v2/openarm_v2_left.urdf", [f"joint{i}" for i in range(1, 8)], "ee_base_link"), (1, 3, 5)
    else:
        base, six = ROOT / "examples/rebot_b601_rs/model/rebot_b601_rs.urdf", [f"joint{i}" for i in range(1, 7)]
        ids = ["robstride_rs06"] * 3 + ["robstride_rs00"] * 3
        if n == "reBot, 6 joints":
            k, fr = Kinematics(base, six, "gripper_end"), (1, 2, 4)
        else:
            t = ET.parse(base)
            r = t.getroot()
            j3 = next(j for j in r.findall("joint") if j.get("name") == "joint3")
            ET.SubElement(r, "link", name="roll")
            j = ET.SubElement(r, "joint", name="roll_joint", type="revolute")
            ET.SubElement(j, "parent", link="link2"), ET.SubElement(j, "child", link="roll"), ET.SubElement(j, "origin", xyz="-0.118 0 0", rpy="0 0 0")
            ET.SubElement(j, "axis", xyz="1 0 0"), ET.SubElement(j, "limit", lower="-2.6", upper="2.6", effort="14", velocity="10")
            j3.find("parent").set("link", "roll"), j3.find("origin").set("xyz", "-0.118 0 0")
            with tempfile.NamedTemporaryFile("wb", suffix=".urdf", delete=False) as f:
                t.write(f)
            k, fr = Kinematics(f.name, ["joint1", "joint2", "roll_joint", "joint3", "joint4", "joint5", "joint6"], "gripper_end"), (1, 3, 5)
            Path(f.name).unlink()
            big = n.endswith("RS06")
            ids.insert(2, "robstride_rs06" if big else "robstride_rs00")
            add_mass(k, 1, .15 + (.62 if big else .31), [-.09, 0, -.03])
            # (the elbow's motor turns with the roll in reality; it stays in link2's inertia here: the weight torques are the same but for its 30 mm offset)
    v = [lib.preset(i) for i in ids]
    return k, np.array([x["armature"] for x in v], float), np.array([x["peak_torque"] for x in v], float), fr


def place(k, q, j):
    pin = k.pin
    pin.forwardKinematics(k.model, k.data, k._q(q))
    return k.data.oMi[k.order[j]].translation.copy()


def err(k, q, p, R):
    p1, R1 = k.tip_pose(q)
    E = R @ R1.T
    return np.r_[p - p1, .5 * np.array([E[2, 1] - E[1, 2], E[0, 2] - E[2, 0], E[1, 0] - E[0, 1]])], np.trace(E)


def fix(k, q, p, R, it=8):
    for _ in range(it):
        e, tr = err(k, q, p, R)
        if np.abs(e).max() < 1e-6 and tr > 2.9:
            return q
        J = k.jacobian(q)
        q = q + J.T @ np.linalg.solve(J @ J.T + 1e-8 * np.eye(6), e)
    return None


def load(k, jr, pk, q):
    from robotnode.drive_arch import dyn_payload
    return dyn_payload(k, q, jr, UP, 2.0, pk)


def swivel(k, q, fr, ref=None):
    S, E, W = (place(k, q, j) for j in fr)
    n = (W - S) / np.linalg.norm(W - S)
    e = (E - S) - ((E - S) @ n) * n
    return n, e / max(np.linalg.norm(e), 1e-9)


def trace(a):
    name, seed, N, zone = a
    k, jr, pk, fr = arm(name)
    rng, R_ = np.random.default_rng(seed), []
    lo, hi = np.maximum(k.lower, -np.pi), np.minimum(k.upper, np.pi)
    while len(R_) < N:
        q0 = rng.uniform(lo, hi)
        p, R = k.tip_pose(q0)
        if not (zone[0] <= np.linalg.norm(p - place(k, q0, fr[0])) <= zone[1]) or np.linalg.svd(k.jacobian(q0), compute_uv=False)[5] < .03:
            continue
        P, width = [load(k, jr, pk, q0)], 0.0
        for s in (1, -1):
            q, last, (_, e0), turned = q0, None, swivel(k, q0, fr), 0.0
            for _ in range(400):
                nv = np.linalg.svd(k.jacobian(q))[2][-1]
                nv = nv * (s if last is None else np.sign(nv @ last) or 1)
                if last is None:
                    first = nv
                q1 = fix(k, q + .03 * nv, p, R)
                if q1 is None or (q1 < lo - 1e-9).any() or (q1 > hi + 1e-9).any():
                    break
                n1, e1 = swivel(k, q1, fr)
                turned += abs(np.arctan2(n1 @ np.cross(e0, e1), e0 @ e1))
                q, last, e0 = q1, nv, e1
                P.append(load(k, jr, pk, q))
                if turned > 2 * np.pi:
                    break
            width += turned
        R_.append((P[0], max(P), min(P), np.degrees(min(width, 2 * np.pi)), len(P), seed, *q0))
    return R_


def reach(a):
    seed, N = a
    A = {n: arm(n) for n in ("reBot, 6 joints", "reBot, 7 joints, RS06", "reBot, 7 joints, RS00")}
    rng, R_ = np.random.default_rng(seed), []
    for _ in range(N):
        r, f, z = np.sqrt(rng.uniform(.3 ** 2, .65 ** 2)), rng.uniform(-1.5, 1.5), rng.uniform(0, .7)
        Q = rng.normal(size=4)
        w, x, y, u = Q / np.linalg.norm(Q)
        R = np.array([[1 - 2 * (y * y + u * u), 2 * (x * y - u * w), 2 * (x * u + y * w)], [2 * (x * y + u * w), 1 - 2 * (x * x + u * u), 2 * (y * u - x * w)], [2 * (x * u - y * w), 2 * (y * u + x * w), 1 - 2 * (x * x + y * y)]])
        p, row = np.array([r * np.cos(f), r * np.sin(f), z]), []
        for n, (k, jr, pk, _) in A.items():
            lo, hi, best = np.maximum(k.lower, -np.pi), np.minimum(k.upper, np.pi), None
            for _ in range(24):
                q = rng.uniform(lo, hi)
                for _ in range(40):
                    e, tr = err(k, q, p, R)
                    if np.abs(e).max() < 1e-4 and tr > 2.9:
                        P = load(k, jr, pk, q)
                        best = P if best is None else max(best, P)
                        break
                    if tr < 0:                                            # far off: turn by a fixed step about the error's axis
                        e[3:] *= 1 / max(np.linalg.norm(e[3:]), .2)
                    J = k.jacobian(q)
                    dq = J.T @ np.linalg.solve(J @ J.T + 1e-3 * np.eye(6), e)
                    q = np.clip(q + dq * min(1, .4 / max(np.abs(dq).max(), 1e-9)), lo, hi)
            row.append(best)
        R_.append((*[np.nan if v is None else v for v in row], seed, *p, w, x, y, u))
    return R_


def main(REC):
    out = {}
    Z = {"OpenArm 2.0": (.25, .5), "reBot, 7 joints, RS00": (.3, .65), "reBot, 7 joints, RS06": (.3, .65)}
    with ProcessPoolExecutor(22) as ex:
        T = {n: [ex.submit(trace, (n, s, 40, z)) for s in range(12)] for n, z in Z.items()}
        V = [ex.submit(reach, (s, 90)) for s in range(24)]
        T = {n: np.array([r for f in F for r in f.result()]) for n, F in T.items()}
        V = [r for f in V for r in f.result()]
    names = ("reBot, 6 joints", "reBot, 7 joints, RS06", "reBot, 7 joints, RS00")
    A, F = np.array(V), np.concatenate([X for X in T.values()])
    REC.table("elbow", dict(arm=np.concatenate([[n] * len(X) for n, X in T.items()]), seed=F[:, 5].astype(int), random_kg=F[:, 0], best_kg=F[:, 1], least_kg=F[:, 2], swivel_deg=F[:, 3], positions=F[:, 4].astype(int), **{f"q{j + 1}": F[:, 6 + j] for j in range(7)}),
              units=dict(random_kg="kg", best_kg="kg", least_kg="kg", swivel_deg="deg", **{f"q{j + 1}": "rad" for j in range(7)}),
              about=dict(arm="the arm", seed="random seed of the task", random_kg="load at the elbow position drawn", best_kg="load at the best elbow position", least_kg="load at the worst elbow position", swivel_deg="how far the elbow can swivel", positions="elbow positions tried", **{f"q{j + 1}": f"joint {j + 1} of the pose drawn" for j in range(7)}),
              note="One row a task: the tool held still, the elbow moved until a joint limit.")
    REC.table("reach", dict(arm=np.repeat(names, len(A)), task=np.tile(np.arange(len(A)), 3), seed=np.tile(A[:, 3].astype(int), 3), x_m=np.tile(A[:, 4], 3), y_m=np.tile(A[:, 5], 3), z_m=np.tile(A[:, 6], 3), **{k: np.tile(A[:, 7 + i], 3) for i, k in enumerate(("qw", "qx", "qy", "qz"))},
                            reached=np.concatenate([(~np.isnan(A[:, i])).astype(int) for i in range(3)]), load_kg=np.concatenate([A[:, i] for i in range(3)])), units=dict(x_m="m", y_m="m", z_m="m", load_kg="kg"),
              about=dict(arm="the arm", task="number of the task", seed="random seed", x_m="tool's place", y_m="tool's place", z_m="tool's place", qw="tool's direction (quaternion)", qx="tool's direction", qy="tool's direction", qz="tool's direction", reached="1: a joint position was found", load_kg="best load of the solutions found; empty: not reached"))
    ok = ~np.isnan(A[:, :3]).any(1)
    REC.table("shared", dict(arm=np.repeat(names, ok.sum()), task=np.tile(np.flatnonzero(ok), 3), load_kg=np.concatenate([A[ok, i] for i in range(3)])), units=dict(load_kg="kg"), about=dict(arm="the arm", task="number of the task in `reach`", load_kg="best load of the solutions found"), note="The tasks all three arms reach.")
    REC.metric("reach", "reach", "reached", "share>=1", by="arm", unit="%", label="Random tool poses reached", better="higher", reference=names[0]), REC.metric("shared_p10", "shared", "load_kg", "p10", by="arm", unit="kg", label="Load in 90 % of the shared tasks", better="higher", reference=names[0])
    REC.metric("shared_p50", "shared", "load_kg", "median", by="arm", unit="kg", label="Load, typical shared task", better="higher", reference=names[0])
    for k, l in (("least_kg", "worst"), ("random_kg", "random"), ("best_kg", "best")):
        REC.metric(k, "elbow", k, "median", by="arm", unit="kg", label=f"Load with the {l} elbow position, typical task", better="higher")
    REC.metric("swivel", "elbow", "swivel_deg", "median", by="arm", unit="deg", label="Swivel of the elbow, typical task", better="higher")
    REC.chart("bars", metric="reach", title="Random tool poses reached"), REC.chart("curve", "shared", y="load_kg", by="arm", title="Load at the shared tasks"), REC.chart("scatter", "elbow", x="least_kg", y="best_kg", by="arm", title="Best against worst elbow position"), REC.chart("curve", "elbow", y="swivel_deg", by="arm", title="How far the elbow can swivel")
    REC.finding("No collision check. Best of 24 random starts for each arm. OpenArm in another work zone: do not compare its load with the reBot's.")
    V = [tuple(None if np.isnan(v) else v for v in r[:3]) for r in V]
    for n, X in T.items():
        o = {k: dict(p10=float(np.percentile(X[:, i], 10)), p50=float(np.median(X[:, i]))) for i, k in enumerate(("start", "best", "least", "swivel_deg"))}
        o["share_swivel_over_60"] = float(100 * np.mean(X[:, 3] >= 60))
        out[n] = o | dict(tasks=len(X))
        print(n, len(X), "tasks", {k: ({a: round(b, 2) for a, b in v.items()} if isinstance(v, dict) else round(v, 1)) for k, v in o.items()})
    six, sev = (np.array([r[k] is not None for r in V]) for k in (0, 1))
    P = np.array([r for r in V if None not in r])
    B = np.random.default_rng(0).integers(0, len(P), (400, len(P)))
    q = lambda k, pc: dict(kg=float(np.percentile(P[:, k], pc)), pm=float(np.percentile(P[B, k], pc, axis=1).std()))  # noqa: E731
    out["reach"] = dict(tasks=len(V), six_pct=100 * float(six.mean()), seven_pct=100 * float(sev.mean()), only_six=int((six & ~sev).sum()), shared=len(P),
                        load={n: dict(p10=q(k, 10), p50=q(k, 50)) for k, n in enumerate(("6 joints", "7 joints, RS06", "7 joints, RS00"))})
    print("reach", out["reach"])
    (OUT / "seven_joints.json").write_text(json.dumps(out, indent=1), newline="\n")


if __name__ == "__main__":
    from robotnode import actuator_library as lib
    with exprec.run("seven-joints", question="What does a seventh joint give, and what does the elbow's position decide?", inputs=[ROOT / "examples/rebot_b601_rs/model/rebot_b601_rs.urdf", ROOT / "examples/robots/openarm_v2/openarm_v2_left.urdf", lib.FILE],
                    settings=dict(tasks_elbow=dict(seeds=list(range(12)), each=40), zone_m={"OpenArm 2.0": [.25, .5], "reBot": [.3, .65]}, step_rad=.03, reach=dict(seeds=list(range(24)), each=90, starts=24, steps=40), roll_joint=dict(at_m=-.118, limits_rad=2.6, housing_kg=.15), accel=2.0)) as REC_:
        main(REC_)
