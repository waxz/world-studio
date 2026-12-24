"""Side view of the arm at one place with the tool pointing down: the gripper as sold and mounted at 90 degrees. Joint places from the kinematics; checks the turned gripper with a second way (gravity torque as the slope of the weight's energy).
PYTHONPATH=robotnode/src:linkmsg/src python tools/study_sketch.py --job tools/study_job_bench.yaml"""
import numpy as np
import pinocchio as pin
import study_core as sc
import study_dir as sd
import study_reach as sr

import exprec

if __name__ == "__main__":
    with exprec.run("study-sketch", question="Why does a turned gripper reach places with the tool down that the arm as sold does not?", inputs=[sc.do.BASE, sc.JOBFILE], settings=dict(height=.35, place=.45)) as x:
        rows, H = [], .35
        for name, ch in (("as sold, base +0.2 m", dict(base=.2)), ("gripper 90 deg, base +0.3 m", dict(bend=90, base=.3))):
            k = sr.chain(ch)
            grid = np.round(np.arange(.30, .651, .01), 2)
            far = [r for r in grid if not np.isnan(sr.solve(k, *sr.limits(k, ch), np.array([[r, 0, H - ch["base"]]]), np.array([[0, 0, -1.0]]), np.random.default_rng(1), 60, turned="bend" in ch)).any()]
            print(name, "tool exactly down, %.2f m over the table: reached from %.2f to %.2f m" % (H, min(far), max(far)) if far else (name, "nothing reached at this height"))
            for r, h in ((float(max(far)), H), (.45, H)):
                P, A = np.array([[r, 0, h - ch["base"]]]), np.array([[0, 0, -1.0]])
                q = sr.solve(k, *sr.limits(k, ch), P, A, np.random.default_rng(1), 200, turned="bend" in ch)
                if np.isnan(q).any():
                    print(name, "place", r, h, "not reached")
                    rows.append((name, r, h, 0, *([0.0] * 14)))
                    continue
                p, a, _, o = sr.fk(k, q)
                pts = np.concatenate([[[0, 0, 0]], o[0, 1:], p])[:, [0, 2]] + [0, ch["base"]]
                print(name, "place", r, h, "angles", np.degrees(q[0]).round(0).tolist(), "axis", a[0].round(4).tolist())
                rows.append((name, r, h, 1, *pts.ravel()))
        x.table("points", {n: np.array(v) for n, v in zip(["arm", "radius_m", "height_m", "reached"] + [f"{c}{i}" for i in ("base", "j2", "j3", "j4", "j5", "j6", "tool") for c in "xz"], zip(*rows))}, about=dict(arm="the arm", radius_m="distance from the base axis", height_m="height over the table", reached="1: found inside the joint ranges"))
        # second way for the turned gripper: weight torque = slope of the potential energy; place and axis from pinocchio
        arm = sc.Arm(sd.ARMS["as sold | gripper 90 deg, base +0.3"])
        m, g, worst = arm.joint.model, np.random.default_rng(4), 0
        for _ in range(50):
            q = g.uniform(-1.5, 1.5, 6)
            d = m.createData()
            e = np.array([(pin.computePotentialEnergy(m, d, q + s) - pin.computePotentialEnergy(m, d, q - s)) / 2e-5 for s in 1e-5 * np.eye(6)])
            worst = max(worst, np.abs(e - arm.kin.inverse_dynamics(q, sc.Z6, sc.Z6)).max())
        print("turned gripper: weight torque against the slope of the energy, largest difference %.1e N m" % worst)
        S = sc.Arm(sd.ARMS["set A"], sd.posed({}))
        K = S.kin.amp
        print("spring of set A: largest torque %.1f N m; energy between its end positions %.0f J; steel spring at 145 J/kg (600 MPa shear, half used): %.2f kg" % (K, 2 * K, 2 * K / 145))
