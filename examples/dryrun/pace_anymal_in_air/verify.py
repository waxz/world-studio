"""Check a dry-run of spec.yaml against PACE's own data (the dataset's 1_in_air/anymal/data.npy):

    python verify.py DRYRUN_DIR --official pace.zip        (or the extracted data.npy)  [-o verify.html]

data.npy holds, per tick (6680 at 2.5 ms, the 12 joints in spec.yaml's order):
  real         the robot: des_dof_pos (the targets it was sent), dof_pos, dof_vel, dof_torques
  sim_method   PACE's simulation of it with their fitted actuator (the paper's "Ours (sim)")
  sim_nothing  the same without an actuator model, sim_act_net with an actuator network

It compares the dry-run's command phase (phase 4, sample k = the state before command k, as PACE records).

Checks (pass / fail: what the spec reproduces):
  1. the command: the dry-run's targets against the targets the robot was sent
  2. the start: the angles at t = 0 against the robot's
  3. the actuator model is in effect: the angles far closer to the robot's than PACE's simulation without a model
  4. the torque limit: the hips' peak torque where they meet the motor's torque-speed line, against PACE's
     simulation (the same motor model; the robot's measured torque is another quantity: both simulations are
     12 N m rms from it)
Reported (how good the model is): angles, speeds and torques against the robot and against PACE's simulation, with
PACE's simulation against the robot as the yardstick.

Exit code 0 when every check passes, 1 otherwise. It also writes verify.json and verify.html (per-joint charts).
"""

from __future__ import annotations

import argparse
import io
import json
import sys
import zipfile
from pathlib import Path

import numpy as np

JOINTS = ["LF_HAA", "LF_HFE", "LF_KFE", "RF_HAA", "RF_HFE", "RF_KFE",
          "LH_HAA", "LH_HFE", "LH_KFE", "RH_HAA", "RH_HFE", "RH_KFE"]
MEMBER = "pace_data/1_in_air/anymal/data.npy"
DEG = 180.0 / np.pi

# Pass criteria (degrees unless stated)
TARGET_RMS_MEAN = 0.5       # the closed-form command against the targets sent (the fit: 0.21)
START_MAX = 0.1             # the angles at t = 0
MODEL_EFFECT = 0.25         # the dry-run against the robot: at most this x PACE's no-model simulation against it
PEAK_TORQUE = 0.10          # the hips' peak torque at the limit: within 10 % of PACE's simulation


def load_official(path: Path) -> dict:
    """data.npy from the PACE zip (or the file itself). It is a pickled dict of arrays, read as the dataset's
    readme.py does."""
    if path.suffix == ".zip":
        with zipfile.ZipFile(path) as z:
            raw = z.read(MEMBER)
        data = np.load(io.BytesIO(raw), allow_pickle=True).item()
    else:
        data = np.load(path, allow_pickle=True).item()
    return {k: {kk: np.asarray(vv, float) for kk, vv in v.items()} for k, v in data.items()}


def rms(a, b):
    return np.sqrt(np.mean((np.asarray(a) - np.asarray(b)) ** 2, axis=0))


def limit_windows(clipped: np.ndarray, t: np.ndarray, gap: float = 0.1) -> list[tuple[float, float]]:
    """Intervals where a boolean series is on (joined across gaps shorter than `gap` s)."""
    idx = np.where(clipped)[0]
    if not len(idx):
        return []
    out, s, e = [], idx[0], idx[0]
    for i in idx[1:]:
        if t[i] - t[e] > gap:
            out.append((float(t[s]), float(t[e])))
            s = i
        e = i
    out.append((float(t[s]), float(t[e])))
    return out


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("dryrun", help="the dry-run's folder (studio dryrun spec.yaml -o DIR)")
    p.add_argument("--official", required=True, help="pace.zip, or 1_in_air/anymal/data.npy from it")
    p.add_argument("--command", default="pace_in_air")
    p.add_argument("-o", "--out", help="the chart (default DRYRUN_DIR/verify.html)")
    a = p.parse_args()

    folder = Path(a.dryrun)
    d = np.load(folder / f"{a.command}.npz")
    if list(d["joints"]) != JOINTS:
        print(f"the dry-run's joints are {list(d['joints'])}, not PACE's order", file=sys.stderr)
        return 1
    rec = d["phase"] == 4
    t, target, q, dq, tau = d["time"][rec], d["target"][rec], d["q"][rec], d["dq"][rec], d["tau"][rec]
    clipped = np.abs(d["tau_pd"][rec] - d["tau_clip"][rec]) > 0.5

    off = load_official(Path(a.official).expanduser())
    real, pace, nothing = off["real"], off["sim_method"], off["sim_nothing"]
    n = len(real["des_dof_pos"])
    if len(t) != n:
        print(f"the dry-run recorded {len(t)} command samples, PACE {n}", file=sys.stderr)
        return 1

    res: dict = {"samples": n, "joints": JOINTS, "checks": {}}

    def check(name, value, limit, text, ok=None):
        ok = bool(value <= limit) if ok is None else ok
        res["checks"][name] = {"value": round(float(value), 4), "limit": limit, "pass": ok, "text": text}
        print(f"  {'PASS' if ok else 'FAIL'}  {text}")

    print(f"{folder / (a.command + '.npz')}: {n} command samples, against PACE's 1_in_air/anymal")

    # 1. the command
    tgt = rms(target, real["des_dof_pos"]) * DEG
    tmax = np.max(np.abs(target - real["des_dof_pos"]), axis=0) * DEG
    res["target_rms_deg"] = tgt.round(4).tolist()
    res["target_max_deg"] = tmax.round(4).tolist()
    check("command", tgt.mean(), TARGET_RMS_MEAN,
          f"1. command: the targets within {tgt.mean():.3f} deg rms of those sent to the robot (mean of the joints; "
          f"worst {JOINTS[tgt.argmax()]} {tgt.max():.3f}, largest single error {tmax.max():.2f})")

    # 2. the start
    start = np.abs(q[0] - real["dof_pos"][0]) * DEG
    res["start_deg"] = start.round(4).tolist()
    check("start", start.max(), START_MAX, f"2. start: the angles at t = 0 within {start.max():.3f} deg of the robot's")

    # 3. the motion
    vs_real, vs_pace = rms(q, real["dof_pos"]) * DEG, rms(q, pace["dof_pos"]) * DEG
    pace_vs_real = rms(pace["dof_pos"], real["dof_pos"]) * DEG
    nothing_vs_real = rms(nothing["dof_pos"], real["dof_pos"]) * DEG
    res.update({"angle_vs_real_deg": vs_real.round(4).tolist(), "angle_vs_pace_sim_deg": vs_pace.round(4).tolist(),
                "pace_sim_vs_real_deg": pace_vs_real.round(4).tolist(),
                "pace_no_model_vs_real_deg": nothing_vs_real.round(4).tolist(),
                "speed_vs_real_rad_s": rms(dq, real["dof_vel"]).round(4).tolist(),
                "torque_vs_real_nm": rms(tau, real["dof_torques"]).round(4).tolist(),
                "torque_vs_pace_sim_nm": rms(tau, pace["dof_torques"]).round(4).tolist(),
                "pace_sim_torque_vs_real_nm": rms(pace["dof_torques"], real["dof_torques"]).round(4).tolist()})
    check("model", vs_real.mean(), MODEL_EFFECT * nothing_vs_real.mean(),
          f"3. model: the angles {vs_real.mean():.3f} deg rms from the robot's; PACE's simulation without an "
          f"actuator model: {nothing_vs_real.mean():.2f} (allowed x{MODEL_EFFECT})")
    print(f"        angles: {vs_real.mean():.3f} deg rms from the robot's (worst {JOINTS[vs_real.argmax()]} "
          f"{vs_real.max():.2f}); PACE's simulation: {pace_vs_real.mean():.3f}. From PACE's simulation: "
          f"{vs_pace.mean():.3f} (worst {JOINTS[vs_pace.argmax()]} {vs_pace.max():.2f})")
    print(f"        speeds: {np.mean(res['speed_vs_real_rad_s']):.3f} rad/s rms from the robot's; torques: "
          f"{np.mean(res['torque_vs_real_nm']):.2f} N m rms from the robot's measured ones (PACE's simulation: "
          f"{np.mean(res['pace_sim_torque_vs_real_nm']):.2f}), {np.mean(res['torque_vs_pace_sim_nm']):.2f} from "
          f"PACE's simulated ones")

    # 4. the torque limit: the dry-run's clipped ticks, and the robot's torque near the same ceiling
    lim = {}
    for i, j in enumerate(JOINTS):
        w = limit_windows(clipped[:, i], t)
        if w:
            seg = (t >= w[0][0] - 0.05) & (t <= w[-1][1] + 0.05)
            lim[j] = {"windows": [[round(s, 3), round(e, 3)] for s, e in w], "dryrun_peak_nm": float(np.abs(tau[seg, i]).max()),
                      "real_peak_nm": float(np.abs(real["dof_torques"][seg, i]).max()),
                      "pace_sim_peak_nm": float(np.abs(pace["dof_torques"][seg, i]).max())}
    res["torque_limit"] = lim
    if lim:
        txt = "; ".join(f"{j} from {v['windows'][0][0]:.2f} s: peak {v['dryrun_peak_nm']:.1f} N m (robot "
                        f"{v['real_peak_nm']:.1f}, PACE's simulation {v['pace_sim_peak_nm']:.1f})" for j, v in lim.items())
        same = all(abs(v["dryrun_peak_nm"] - v["pace_sim_peak_nm"]) <= PEAK_TORQUE * v["pace_sim_peak_nm"]
                   for v in lim.values())
        check("torque_limit", 0, 0, f"4. torque limit: {txt}", ok=same)
    else:
        check("torque_limit", 0, 0, "4. torque limit: never reached in the dry-run", ok=True)

    ok = all(c["pass"] for c in res["checks"].values())
    res["pass"] = ok
    (folder / "verify.json").write_text(json.dumps(res, indent=1))
    out = Path(a.out) if a.out else folder / "verify.html"
    _chart(out, t, target, q, tau, real, pace)
    print(f"{'all checks pass' if ok else 'a check failed'}; {folder / 'verify.json'}, {out}")
    return 0 if ok else 1


def _chart(path: Path, t, target, q, tau, real, pace) -> None:
    from plotly.subplots import make_subplots
    import plotly.graph_objects as go

    fig = make_subplots(rows=12, cols=2, shared_xaxes=True, vertical_spacing=0.008, horizontal_spacing=0.06,
                        subplot_titles=[f"{j} {w}" for j in JOINTS for w in ("angle (deg)", "torque (N m)")])
    lines = [("target sent (PACE)", real["des_dof_pos"], None, "#9e9e9e", "dot"),
             ("target (dry-run)", target, None, "#5b5b5b", "solid"),
             ("robot (PACE)", real["dof_pos"], real["dof_torques"], "#2a9d4b", "dash"),
             ("PACE's simulation", pace["dof_pos"], pace["dof_torques"], "#e07b00", "solid"),
             ("dry-run (studio)", q, tau, "#2f6fdf", "solid")]
    for i in range(12):
        for name, ang, tq, color, dash in lines:
            show = i == 0
            fig.add_trace(go.Scattergl(x=t, y=ang[:, i] * DEG, name=name, legendgroup=name, showlegend=show,
                                       line={"color": color, "dash": dash, "width": 1}), row=i + 1, col=1)
            if tq is not None:
                fig.add_trace(go.Scattergl(x=t, y=tq[:, i], name=name, legendgroup=name, showlegend=False,
                                           line={"color": color, "dash": dash, "width": 1}), row=i + 1, col=2)
    fig.update_layout(height=12 * 220, title="PACE ANYmal D in air: the dry-run against PACE's data",
                      legend={"orientation": "h", "y": 1.01}, margin={"l": 50, "r": 20, "t": 80, "b": 30})
    fig.update_xaxes(title_text="time (s)", row=12)
    fig.write_html(path, include_plotlyjs=True)


if __name__ == "__main__":
    sys.exit(main())
