"""Check the example's model against the PAROL6 manual (docs.source-robotics.com/PAROL-docs/1.1/03-technical-data).

    python tools/check_parol6_specs.py            (needs pinocchio and scipy: the WSL venv)

* reach: 408 mm to the flange, 434 mm to the standard pneumatic gripper's TCP, from the axis of joint 1 (the farthest the model reaches
  over the joint limits)
* joint ranges: 194.8, 113.4, 189.1, 229.2, 240.6 degrees (the first five)
* weight 5.5 kg (the URDF's masses add up to more: reported, not forced)
* payload: 1 kg near the base, 0.5 kg over the whole workspace. Static: the payload at the TCP over random poses within the joint
  limits (joint 1 at 0), the most each joint's torque allows (the drives of parol6_actuator.yaml: the peak while moving, the lower holding
  torque while standing), worst pose in each ring of TCP radius. Dynamics (accelerations) are not in it.
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pinocchio as pin
import yaml
from scipy.optimize import minimize

HERE = Path(__file__).resolve().parents[1] / "examples" / "parol6"
ARM = ["base_joint", "shoulder_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]


def load(name):
    m = pin.buildModelFromUrdf(str(HERE / "model" / name))
    return m, m.createData()


def max_reach(m, d, frame):
    fid = m.getFrameId(frame)
    idx = [m.joints[m.getJointId(j)].idx_q for j in ARM[1:5]]
    lo, hi = m.lowerPositionLimit[idx], m.upperPositionLimit[idx]

    def r(x):
        q = pin.neutral(m)
        q[idx] = x
        pin.forwardKinematics(m, d, q)
        pin.updateFramePlacements(m, d)
        p = d.oMf[fid].translation
        return -np.hypot(p[0], p[1])

    return max(-minimize(r, np.random.default_rng(s).uniform(lo, hi), bounds=list(zip(lo, hi)), method="L-BFGS-B").fun for s in range(30))


def main() -> int:
    ok = True
    flange, fd = load("parol6_flange.urdf")
    grip, gd = load("parol6_pneumatic.urdf")
    print("Reach (mm, from the axis of joint 1):")
    for what, m, d, fr, doc in (("to the flange", flange, fd, "flange", 408), ("to the pneumatic gripper's TCP", grip, gd, "tcp", 434)):
        v = max_reach(m, d, fr) * 1000
        print(f"  {what}: model {v:.1f}, manual {doc}  ({'ok' if abs(v - doc) < 3 else 'DIFFERS'})")
        ok &= abs(v - doc) < 3
    print("Joint ranges (degrees):")
    for j, doc in zip(ARM[:5], (194.8, 113.4, 189.1, 229.2, 240.6)):
        k = flange.joints[flange.getJointId(j)].idx_q
        v = np.degrees(flange.upperPositionLimit[k] - flange.lowerPositionLimit[k])
        print(f"  {j}: model {v:.1f}, manual {doc}  ({'ok' if abs(v - doc) < 0.3 else 'DIFFERS'})")
        ok &= abs(v - doc) < 0.3
    print(f"Mass: flange model {sum(i.mass for i in flange.inertias):.2f} kg, with the pneumatic gripper {sum(i.mass for i in grip.inertias):.2f} kg; "
          "manual: 5.5 kg (the model's link masses add up to more)")
    sys.path.insert(0, str(HERE.parents[1] / "robotnode" / "src"))
    from robotnode.actuator import ActuatorSpec, actuator_arrays

    act = actuator_arrays(ActuatorSpec(**yaml.safe_load((HERE / "parol6_actuator.yaml").read_text())), ARM, np.ones(6), np.ones(6), HERE)
    peak, hold = act["effort_limit"], act["rated_torque"]  # worked out from the motors in the file
    m, d = grip, gd
    iq = [m.joints[m.getJointId(j)].idx_q for j in ARM]
    iv = [m.joints[m.getJointId(j)].idx_v for j in ARM]
    fid = m.getFrameId("tcp")
    rng, rows = np.random.default_rng(3), []
    lo, hi = m.lowerPositionLimit, m.upperPositionLimit
    for _ in range(60000):
        q = pin.neutral(m)
        for a in iq[1:]:
            q[a] = rng.uniform(lo[a], hi[a])
        g = pin.computeGeneralizedGravity(m, d, q)[iv]
        pin.computeJointJacobians(m, d, q)
        pin.updateFramePlacements(m, d)
        dt = -(pin.getFrameJacobian(m, d, fid, pin.LOCAL_WORLD_ALIGNED)[:3][:, iv].T @ np.array([0, 0, -9.81]))

        def cap(c):
            out = np.inf
            for t0, dd, cc in zip(g, dt, c):
                if abs(dd) < 1e-9:
                    if abs(t0) > cc:
                        return 0.0
                    continue
                out = min(out, (cc - abs(t0)) / abs(dd) if t0 * dd >= 0 else (cc + abs(t0)) / abs(dd))
            return max(out, 0.0)

        p = d.oMf[fid].translation
        rows.append((np.hypot(p[0], p[1]), cap(peak), cap(hold)))
    R = np.array(rows)
    print("Payload at the TCP by static torque (kg, the worst of the sampled poses in each ring of TCP radius):")
    print("  radius m      moving (peak torque)   standing (holding torque)")
    for a, b in ((0, .1), (.1, .2), (.2, .3), (.3, .4), (.4, .45)):
        s = R[(R[:, 0] >= a) & (R[:, 0] < b)]
        if len(s):
            print(f"  {a:.2f}-{b:.2f}        {s[:, 1].min():5.2f}                  {s[:, 2].min():5.2f}")
    print(f"  whole workspace   {R[:, 1].min():5.2f}                  {R[:, 2].min():5.2f}     manual: 1 kg near the base, 0.5 kg over the whole workspace")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
