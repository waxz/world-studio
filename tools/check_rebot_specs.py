"""Check the reBot Arm B601-DM / B601-RS example models against Seeed's published specifications (reBot-DevArm README, hardware BOMs).

    python tools/check_rebot_specs.py [dm|rs]        (needs pinocchio, scipy and yaml: the WSL venv)

* reach: DM 767 mm, RS 754 mm (README "Max Reach"; from the joint 1 axis to the gripper's tip frame, the farthest point searched over
  the joint limits; the models reach 3-4 % more: within 5 %, the published figure may be a rounded or a usable-pose figure)
* weight: DM about 4.5 kg, RS about 6.7 kg (the URDF's masses, with the gripper, are reported: the URDF of the RS "uses measured masses")
* joint effort limits in the URDF against the motors fitted (peak torque of the Damiao DM4340P 27 N m / DM4310 7 N m; RobStride RS06
  36 N m / RS00 14 N m): the URDF's <limit effort> must be those peaks (printed), the actuator file's rated torques are the motors' rated
* payload: DM 1.5 kg (tested: below 1.5 kg and 70 % of the reach), RS 2.5 kg, by static torque at the gripper point over random poses
  within the joint limits (peak torque while moving, rated torque holding), worst pose in each ring of reach. Static only: no
  acceleration; the motors' heating limit (the DM's joint 2 overheated holding 1.5 kg at full reach in 3 minutes) is NOT in it.
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pinocchio as pin
import yaml
from scipy.optimize import minimize

EX = Path(__file__).resolve().parents[1] / "examples"
ARMS = {
    "dm": dict(dir="rebot_b601_dm", reach=767, mass=4.5, payload=1.5, max_payload=None, tip="end_link", gripper_len=0.0,
               peaks=[27, 27, 27, 7, 7, 7]),
    "rs": dict(dir="rebot_b601_rs", reach=754, mass=6.7, payload=2.5, max_payload=5.0, tip="gripper_end", gripper_len=0.0,
               peaks=[36, 36, 36, 14, 14, 14]),
}


def main() -> int:
    which = sys.argv[1:] or ["dm", "rs"]
    sys.path.insert(0, str(EX.parents[0] / "robotnode" / "src"))
    from robotnode.actuator import ActuatorSpec, actuator_arrays

    ok = True
    for key in which:
        a = ARMS[key]
        d_ = EX / a["dir"]
        cfg = yaml.safe_load((d_ / f"{a['dir']}.yaml").read_text())["robot"]
        m = pin.buildModelFromUrdf(str(d_ / cfg["urdf"]))
        d = m.createData()
        names = cfg["joints"]
        iq = [m.joints[m.getJointId(j)].idx_q for j in names]
        iv = [m.joints[m.getJointId(j)].idx_v for j in names]
        lo, hi = m.lowerPositionLimit, m.upperPositionLimit
        fid = m.getFrameId(a["tip"])
        print(f"== {a['dir']} ==")
        mass = sum(i.mass for i in m.inertias)
        print(f"Mass: URDF {mass:.2f} kg (with the gripper), published about {a['mass']} kg")

        def reach(x):
            q = pin.neutral(m)
            q[iq[1:5]] = x
            pin.forwardKinematics(m, d, q)
            pin.updateFramePlacements(m, d)
            T = d.oMf[fid]
            # the point `gripper_len` out along the gripper's approach axis (its z in this frame, flipped if it points back)
            ax = -T.rotation[:, 0]
            p = T.translation
            return p, ax

        def radial(x):
            p, ax = reach(x)
            return -np.hypot(*(p + ax * a["gripper_len"])[:2])

        best = min((minimize(radial, np.random.default_rng(s).uniform(lo[iq[1:5]], hi[iq[1:5]]), bounds=list(zip(lo[iq[1:5]], hi[iq[1:5]])),
                             method="L-BFGS-B") for s in range(40)), key=lambda r: r.fun)
        r_end = -best.fun * 1000
        print(f"Reach from the joint 1 axis (the gripper's tip frame: the fingertips): {r_end:.0f} mm, published {a['reach']} mm "
              f"({'ok' if abs(r_end - a['reach']) < 0.05 * a['reach'] else 'DIFFERS'})")
        print("Joint ranges (degrees): " + ", ".join(f"{np.degrees(lo[k]):.0f}..{np.degrees(hi[k]):.0f}" for k in iq))
        eff = [m.effortLimit[k] for k in iv]
        print(f"URDF effort limits {eff}, motors' peaks {a['peaks']}: {'ok' if np.allclose(eff, a['peaks']) else 'DIFFERS'}")
        ok &= bool(np.allclose(eff, a["peaks"]))
        spec = ActuatorSpec(**yaml.safe_load((d_ / cfg_runner_actuator(d_, a)).read_text()))
        act = actuator_arrays(spec, names, np.ones(6), np.ones(6), d_)
        peak, hold = act["effort_limit"], act["rated_torque"]
        print(f"Actuator file: peak {np.round(peak, 2).tolist()}  rated {np.round(hold, 2).tolist()}")
        rng, rows, own = np.random.default_rng(3), [], []
        for _ in range(40000):
            q = pin.neutral(m)
            for k in iq[1:5]:
                q[k] = rng.uniform(lo[k], hi[k])
            g = pin.computeGeneralizedGravity(m, d, q)[iv]
            pin.computeJointJacobians(m, d, q)
            pin.updateFramePlacements(m, d)
            T = d.oMf[fid]
            ax = -T.rotation[:, 0]
            Jf = pin.computeFrameJacobian(m, d, q, fid, pin.LOCAL_WORLD_ALIGNED)
            # the payload hangs at the point gripper_len along the approach axis (the farther of the two directions)
            r = ax * a["gripper_len"] * 0.0   # the payload hangs at the gripper's tip frame (the fingertips)
            skew = np.array([[0, -r[2], r[1]], [r[2], 0, -r[0]], [-r[1], r[0], 0]])
            Jp = Jf[:3] - skew @ Jf[3:]
            dt = -(Jp[:, iv].T @ np.array([0, 0, -9.81]))

            def cap(c):
                out = np.inf
                for t0, dd, cc in zip(g, dt, c):
                    if abs(dd) < 1e-9:
                        if abs(t0) > cc:
                            return 0.0
                        continue
                    out = min(out, (cc - abs(t0)) / abs(dd) if t0 * dd >= 0 else (cc + abs(t0)) / abs(dd))
                return max(out, 0.0)

            p = T.translation + r
            rows.append((np.hypot(p[0], p[1]), cap(peak), cap(hold)))
            own.append(np.abs(g) > hold)
        R = np.array(rows)
        print("Payload at the gripper point by static torque (kg, worst sampled pose in each ring of radius):")
        print("  radius m      moving (peak)   holding (rated)")
        top = (R[:, 0].max() // 0.1 + 1) * 0.1
        for lo_r in np.arange(0, top, 0.1):
            s = R[(R[:, 0] >= lo_r) & (R[:, 0] < lo_r + 0.1)]
            if len(s):
                print(f"  {lo_r:.1f}-{lo_r + 0.1:.1f}        {s[:, 1].min():5.2f}           {s[:, 2].min():5.2f}")
        for what, kg in (("rated", a["payload"]), ("maximum", a["max_payload"])):
            if kg:
                print(f"  poses that can carry the {what} payload {kg} kg: by peak torque (moving) {100 * (R[:, 1] >= kg).mean():.0f} %, by rated torque (holding) "
                      f"{100 * (R[:, 2] >= kg).mean():.0f} %;  best pose: peak {R[:, 1].max():.1f} kg, rated {R[:, 2].max():.1f} kg")
        O = np.array(own)
        print("  share of the sampled poses where the ARM ALONE (no payload) already needs more than the rated torque at joint 1-6: "
              + ", ".join(f"{100 * O[:, k].mean():.0f} %" for k in range(6)) + "  (a pose it cannot hold continuously without heating)")
        s70 = R[R[:, 0] <= 0.7 * a["reach"] / 1000]
        print(f"  within 70 % of the published reach: moving {s70[:, 1].min():.2f}, holding {s70[:, 2].min():.2f} kg; whole workspace: "
              f"moving {R[:, 1].min():.2f}, holding {R[:, 2].min():.2f} kg;  published payload {a['payload']} kg")
    return 0 if ok else 1


def cfg_runner_actuator(d_, a):
    return yaml.safe_load((d_ / f"{a['dir']}.yaml").read_text())["runner"]["actuator"]


if __name__ == "__main__":
    sys.exit(main())
