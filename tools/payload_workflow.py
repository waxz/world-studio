"""Joint torque and payload workflow, executed step by step (docs/joint-torque-workflow.md).

    python tools/payload_workflow.py                       inputs: examples/parol6/payload_workflow.yaml, the arm from the URDF
    python tools/payload_workflow.py --arm report          the arm torque as the pasted report estimated it (to check its arithmetic)
    python tools/payload_workflow.py --inputs FILE.yaml --urdf FILE.urdf

Steps 1-3: the torque each joint gives (moving and holding); step 4-5: the arm's own weight; 6-7: the payload each joint allows and the
joint that gives out first. Every table says what it is made of; the end lists the inputs still assumed (the result is PROVISIONAL
until they are measured). The URDF part needs pinocchio and scipy (the WSL venv); `--arm report` needs only numpy and yaml.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
EX = ROOT / "examples" / "parol6"


def rotor_torque(j, cfg):
    """Step 1: the torque at the motor shaft, moving and holding: the smaller of the thermal ceiling and what the current gives."""
    kt = j["tau_rated"] / j["i_rated"]  # a stepper's datasheet gives no Kt: its torque follows the current (linear below saturation)
    i_run = j["i_max"] * cfg["run_fraction"]
    i_hold = i_run * j["hold"]
    ceiling = j["tau_rated"] * cfg["k_thermal"]
    run = min(ceiling, kt * i_run * cfg["k_sat"])
    hold = min(ceiling, kt * i_hold * cfg["k_sat"])
    return i_run, i_hold, run, hold


def joint_torque(j, run, hold):
    """Step 2-3: through the reduction, with its friction; capped by the gearing's own limit when it is known."""
    out_run = run * j["ratio"] * j["eta_run"] - j["drag"]
    out_hold = hold * j["ratio"] * j["eta_static"] - j["drag"]
    # the load turning the motor (holding): friction helps, so the torque held is larger: the backdrive efficiency 2 - 1/eta (eta > 0.5)
    eb = 2.0 - 1.0 / j["eta_static"]
    backdrive_hold = hold * j["ratio"] / eb
    lim = j.get("gear_limit")
    if lim:
        out_run, out_hold = min(out_run, lim), min(out_hold, lim)
    return out_run, out_hold, backdrive_hold


def arm_from_urdf(urdf: Path, joints: list[str], frame: str, extra: float):
    """Step 4-5: at the pose of the longest reach of the payload point: the arm's own gravity torque and the torque a kilogram adds."""
    import pinocchio as pin
    from scipy.optimize import minimize

    m = pin.buildModelFromUrdf(str(urdf))
    d = pin.Data(m)
    fid = m.getFrameId(frame)
    idx = [m.joints[m.getJointId(j)].idx_q for j in joints]
    pitch = [idx[k] for k in (1, 2, 4)]  # the pitch joints (shoulder, elbow, wrist 2): the others turn about the arm's own axis

    def point(q):
        pin.forwardKinematics(m, d, q)
        pin.updateFramePlacements(m, d)
        T = d.oMf[fid]
        return T.translation + T.rotation @ np.array([0.0, 0.0, extra])

    def q_of(x):
        q = pin.neutral(m)
        q[pitch] = x
        return q

    lo, hi = m.lowerPositionLimit[pitch], m.upperPositionLimit[pitch]
    best = min((minimize(lambda x: -np.hypot(*point(q_of(x))[:2]), np.random.default_rng(s).uniform(lo, hi), bounds=list(zip(lo, hi)),
                         method="L-BFGS-B") for s in range(30)), key=lambda r: r.fun)
    q = q_of(best.x)
    tau_arm = pin.computeGeneralizedGravity(m, d, q)[[m.joints[m.getJointId(j)].idx_v for j in joints]]
    pin.computeJointJacobians(m, d, q)
    pin.updateFramePlacements(m, d)
    J = pin.computeFrameJacobian(m, d, q, fid, pin.LOCAL_WORLD_ALIGNED)[:3]
    if extra:  # the point sits `extra` along the frame's z: v_point = v_origin + w x r = J_lin - skew(r) J_ang
        r = d.oMf[fid].rotation @ np.array([0.0, 0.0, extra])
        skew = np.array([[0.0, -r[2], r[1]], [r[2], 0.0, -r[0]], [-r[1], r[0], 0.0]])
        J = J - skew @ pin.computeFrameJacobian(m, d, q, fid, pin.LOCAL_WORLD_ALIGNED)[3:]
    vidx = [m.joints[m.getJointId(j)].idx_v for j in joints]
    per_kg = (-J.T @ np.array([0.0, 0.0, -1.0]) * 9.81)[vidx]  # N m a kilogram adds, holding it
    reach = float(np.hypot(*point(q)[:2]))
    return tau_arm, per_kg, reach, np.degrees(q[idx])


def capacity(avail: float, arm: float, per_kg: float) -> float:
    """The most payload m with |arm + m per_kg| <= avail (kg); negative: the arm alone is already over."""
    if abs(per_kg) < 1e-9:
        return float("inf")
    if abs(arm) > avail:
        return (avail - abs(arm)) / abs(per_kg)
    return (avail - abs(arm)) / abs(per_kg) if arm * per_kg >= 0 else (avail + abs(arm)) / abs(per_kg)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--inputs", default=str(EX / "payload_workflow.yaml"))
    ap.add_argument("--urdf", default=str(EX / "model" / "parol6_pneumatic.urdf"))
    ap.add_argument("--arm", choices=("urdf", "report"), default="urdf")
    a = ap.parse_args()
    cfg = yaml.safe_load(Path(a.inputs).read_text())
    J = cfg["joints"]
    names = [j["name"] for j in J]
    n = len(J)
    print("STEP 1-3  joint torque (N m at the joint)")
    print(f"{'joint':15s} {'I_run':>6s} {'I_hold':>6s} {'rotor run':>10s} {'rotor hold':>10s} {'ratio':>7s} {'out run':>8s} {'out hold':>8s} {'hold, backdrive':>16s}")
    out_run, out_hold, out_back = [], [], []
    for j in J:
        ir, ih, rr, rh = rotor_torque(j, cfg)
        o_r, o_h, o_b = joint_torque(j, rr, rh)
        out_run.append(o_r)
        out_hold.append(o_h)
        out_back.append(o_b)
        print(f"{j['name']:15s} {ir:6.3f} {ih:6.3f} {rr:10.3f} {rh:10.3f} {j['ratio']:7.3f} {o_r:8.2f} {o_h:8.2f} {o_b:16.2f}")
        for what, v in (("moving", o_r), ("holding", o_h)):
            if v <= 0:
                print(f"  CHECK FAILED: {j['name']} gives no net torque {what} (drag larger than the reduced torque)")
    print("  (the 'backdrive' column: the torque held when the LOAD turns the motor, friction then helps: the conservative 'out hold' is used)")

    print("\nSTEP 4-5  the arm's own weight")
    if a.arm == "report":
        arm = np.array(cfg["report_estimate"]["arm_torque"], float)
        lever = np.array(cfg["report_estimate"]["payload_lever_m"], float)
        per_kg = lever * cfg["g"]
        src = "the pasted report's estimate (guessed link masses)"
    else:
        arm, per_kg, reach, q = arm_from_urdf(Path(a.urdf), names, cfg["payload_frame"], cfg["payload_extra_m"])
        src = f"the URDF's masses at the longest reach ({reach * 1000:.0f} mm: joints {np.round(q, 1).tolist()} deg)"
    print(f"  from {src}")
    print(f"{'joint':15s} {'arm N m':>8s} {'+1 kg N m':>10s}")
    for k in range(n):
        print(f"{names[k]:15s} {arm[k]:8.2f} {per_kg[k]:10.2f}")

    print(f"\nSTEP 6-7  payload (k_dyn {cfg['k_dyn']})")
    print(f"{'joint':15s} {'avail hold':>10s} {'avail run':>10s} {'payload hold':>13s} {'payload run':>12s} {'hold, friction helps':>21s}")
    worst, best, lo_b = (float("inf"), ""), 0.0, float("inf")
    for k, j in enumerate(J):
        if not j["pitch"] or abs(per_kg[k]) < 1e-9:
            continue
        a_h = out_hold[k]
        a_r = out_run[k] * (1 - cfg["k_dyn"])
        m_h, m_r = capacity(a_h, arm[k], per_kg[k]), capacity(a_r, arm[k], per_kg[k])
        m_b = capacity(out_back[k], arm[k], per_kg[k])
        print(f"{names[k]:15s} {a_h - abs(arm[k]):10.2f} {a_r - abs(arm[k]):10.2f} {m_h:13.2f} {m_r:12.2f} {m_b:21.2f}")
        lo_b = min(lo_b, m_b)
        for m, what in ((m_h, "holding"), (m_r, "moving")):
            if m < worst[0]:
                worst = (m, f"{names[k]}, {what}")
    print(f"\nPAYLOAD LIMIT {worst[0]:.2f} kg: {worst[1]}   (the manual: 0.5 kg over the whole workspace, 1 kg near the base)")
    print(f"  holding with the friction helping (backdrive efficiency, not the break-away one): {lo_b:.2f} kg: the true limit lies between, "
          "and only a bench test of the friction (docs, 'Verify on the bench') says where")

    assumed = [f"{j['name']}: eta {j['eta_run']}/{j['eta_static']}, drag {j['drag']} N m, no gear/belt limit" for j in J]
    print("\nINPUTS STILL ASSUMED (measure them: docs/joint-torque-workflow.md, 'Verify on the bench'): " + "; ".join(assumed[:1]) + " ... (every joint),")
    print("  k_dyn, k_sat, the firmware currents (re-read constants.h, motor_init.cpp), the driver's current convention (RMS or peak), the pose, the tool's CG.")
    print("  => the result is PROVISIONAL.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
