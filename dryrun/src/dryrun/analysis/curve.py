"""`dryrun curve` (and `studio curve`): make and look at joint commands before a run.

    dryrun curve fit FILE --key real_des_dof_pos -o pace_real.yaml --html fit.html
        A recording's targets as one `wave` command (dryrun/src/dryrun/waves.py): per joint centre, amplitude and sign,
        and one shared shape: a ramp to the first crest, a frequency sweep (piecewise linear, fitted to the phase at
        every crest and zero crossing) and a sine where the frequency stays constant. Prints how far the generated
        targets are from the recorded ones.
    dryrun curve preview SPEC [--only NAME] -o preview.html [--export DIR]
        Every command of a dry-run spec as the simulator would get it (the way to the start pose, the hold, the
        command), per joint, with the joint limits and, if the spec has a reference recording, its targets and angles.
        --export writes each command's targets (npz and csv). No simulator needed.

A command whose joints do not share one shape (beyond `tolerance` of their amplitude) is not a wave: replay it.
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from dryrun import waves

ROUND_T, ROUND_F = 4, 5  # decimals of the times (s) and frequencies (Hz) written out


# ---- fit -------------------------------------------------------------------------------------------------------------
def _events(t: np.ndarray, w: np.ndarray, after: float) -> tuple[np.ndarray, np.ndarray]:
    """Times of the zero crossings and crests (both ways) after `after`, in order, and the number of quarter cycles
    each is from the first: the phase there is a multiple of pi/2."""
    k = np.where(t > after)[0]
    ts, kinds = [], []
    for i in k[:-1]:
        if w[i] == 0 or np.sign(w[i]) != np.sign(w[i + 1]):  # zero crossing: linear interpolation
            if w[i + 1] != w[i]:
                ts.append(t[i] - w[i] * (t[i + 1] - t[i]) / (w[i + 1] - w[i]))
                kinds.append(0)
    for i in k[1:-1]:
        if (w[i] - w[i - 1]) * (w[i + 1] - w[i]) < 0 and abs(w[i]) > 0.5:  # a crest: parabola through 3 samples
            den = w[i - 1] - 2 * w[i] + w[i + 1]
            off = 0.5 * (w[i - 1] - w[i + 1]) / den if den else 0.0
            ts.append(t[i] + off * (t[i + 1] - t[i]))
            kinds.append(1)
    order = np.argsort(ts)
    ts, kinds = np.asarray(ts)[order], np.asarray(kinds)[order]
    keep = np.concatenate([[True], np.diff(kinds) != 0])  # crests and crossings alternate; drop repeats (noise)
    return ts[keep], np.arange(int(keep.sum()))


def _ramp_end(t: np.ndarray, w: np.ndarray) -> int | None:
    """Index of the first crest if the curve goes there without oscillating (a ramp), else None."""
    big = np.where(np.abs(w) > 0.95)[0]
    if not len(big):
        return None
    i = int(big[0])
    s = np.sign(w[i])
    while i + 1 < len(w) and s * w[i + 1] >= s * w[i]:
        i += 1
    seg = w[: i + 1]
    d = np.diff(seg) * s
    if np.mean(d < -1e-6) > 0.02:  # it turns back on the way: an oscillation, not a ramp
        return None
    return i


def fit_shape(w: np.ndarray, dt: float, knots_per_cycle: float = 2.0, const_tol: float = 0.01) -> dict:
    """A waves.py shape for the normalized curve w (sampled every dt)."""
    t = np.arange(len(w)) * dt
    segs = []
    i_ramp = _ramp_end(t, w)
    start = float(w[0])
    if i_ramp is not None and i_ramp > 0:
        T, to = float(t[i_ramp]), float(np.sign(w[i_ramp]))
        u = t[: i_ramp + 1] / T
        err = {e: float(np.sqrt(np.mean((start + (to - start) * f - w[: i_ramp + 1]) ** 2)))
               for e, f in (("linear", u), ("cosine", 0.5 - 0.5 * np.cos(np.pi * u)))}
        ease = min(err, key=err.get)
        segs.append({"ramp": round(T, ROUND_T), "to": to, **({"ease": ease} if ease != "linear" else {})})
        t_osc, phase0 = T, (np.pi / 2 if to > 0 else 3 * np.pi / 2)
    else:
        t_osc = 0.0
        phase0 = float(np.arcsin(np.clip(start, -1, 1)))
        if len(w) > 1 and w[1] < w[0]:
            phase0 = np.pi - phase0
    ev_t, quarter = _events(t, w, t_osc + 1e-9)
    total = len(w) * dt
    if len(ev_t) < 3:
        raise ValueError("fewer than 3 crests and zero crossings after the ramp: not an oscillation to fit")
    # phase at the events, from the oscillation's start: the first event is the next multiple of pi/2 after phase0
    first = np.floor(phase0 / (np.pi / 2) + 1e-6) + 1
    target = (first + quarter) * (np.pi / 2) - phase0
    tau = ev_t - t_osc
    # knots: about knots_per_cycle per cycle (every 4 / knots_per_cycle events), the oscillation's start and end
    step = max(1, int(round(4 / knots_per_cycle)))
    # (the last at the last event: nothing after it pins a frequency down; it carries on to the end)
    knots = np.unique(np.concatenate([[0.0], tau[step::step], [tau[-1]]]))
    knots = knots[np.concatenate([[True], np.diff(knots) > 2 * dt])]
    basis = np.stack([waves._profile_phase(knots, np.eye(len(knots))[k], tau) for k in range(len(knots))], 1)
    freqs, *_ = np.linalg.lstsq(basis, target, rcond=None)
    freqs = np.maximum(freqs, 0.0)
    end = total - t_osc
    if end > knots[-1] + dt:  # the last frequency to the end of the curve
        knots, freqs = np.append(knots, end), np.append(freqs, freqs[-1])
        basis = np.column_stack([basis, np.zeros(len(tau))])
    # the tail where the frequency is constant: a sine
    f_end = freqs[-1]
    const = np.abs(freqs - f_end) <= const_tol * max(f_end, 1e-9)
    j = len(freqs) - 1
    while j > 0 and const[j - 1]:
        j -= 1
    if j < len(freqs) - 1:  # fit again with one frequency from knot j on (a sine), so its phase does not drift
        tied = np.column_stack([basis[:, :j], basis[:, j:].sum(1)])
        sol, *_ = np.linalg.lstsq(tied, target, rcond=None)
        freqs = np.concatenate([sol[:j], np.full(len(freqs) - j, sol[j])])
    if j < len(freqs) - 1 and j > 0:
        pts = [[round(float(a), ROUND_T), round(float(f), ROUND_F)] for a, f in zip(knots[: j + 1], freqs[: j + 1])]
        f_sine = round(float(freqs[j]), ROUND_F)
        segs.append({"sweep": pts})
        segs.append({"sine": round(float(total - t_osc - knots[j]), ROUND_T), "frequency": f_sine})
    elif j == 0:
        segs.append({"sine": round(float(total - t_osc), ROUND_T), "frequency": round(float(f_end), ROUND_F)})
    else:
        segs.append({"sweep": [[round(float(a), ROUND_T), round(float(f), ROUND_F)] for a, f in zip(knots, freqs)]})
    if i_ramp is None:
        segs[0]["phase"] = round(phase0, 6)
    return {"start": round(start, 6), "segments": segs}


def fit(x: np.ndarray, dt: float, names: list[str], tolerance: float = 1e-3, knots_per_cycle: float = 2.0) -> dict:
    """x: (steps, joints) targets. A `wave` command: centre, amplitude, sign, shape; and how well it reproduces x."""
    x = np.asarray(x, float)
    hi, lo = x.max(0), x.min(0)
    centre, amplitude = (hi + lo) / 2, (hi - lo) / 2
    moving = amplitude > 1e-9
    if not moving.any():
        raise ValueError("no joint moves")
    s = np.zeros_like(x)
    s[:, moving] = (x[:, moving] - centre[moving]) / amplitude[moving]
    ref = int(np.argmax(moving))
    sign = np.where(moving, np.sign(np.sum(s * s[:, [ref]], 0)), 1.0)
    sign[sign == 0] = 1.0
    shared = s[:, moving] * sign[moving]
    spread = float(np.abs(shared - shared[:, :1]).max())
    if spread > tolerance:
        worst = names[int(np.flatnonzero(moving)[np.argmax(np.abs(shared - shared[:, :1]).max(0))])]
        raise ValueError(f"the joints do not share one shape: {worst} is {spread:.3g} of its amplitude from it "
                         f"(tolerance {tolerance}); replay this recording instead")
    w = shared.mean(1)
    shape = fit_shape(w, dt, knots_per_cycle)
    sh = waves.build(shape, dt)
    n = min(len(sh.w), len(x))
    gen = centre + (sign * amplitude) * sh.w[:n, None]
    err = gen - x[:n]

    def per(v):
        return {nm: round(float(a), 6) + 0.0 for nm, a in zip(names, v)}

    return {"command": {"kind": "wave", "shape": shape, "centre": per(centre), "amplitude": per(amplitude),
                        "sign": per(sign)},
            "spread": spread, "rms": np.sqrt(np.mean(err ** 2, 0)), "max": np.abs(err).max(0),
            "w": w, "generated": gen, "freq": sh.freq, "bounds": sh.bounds}


def _yaml(cmd: dict, name: str, note: str) -> str:
    """The command as a YAML list item for a spec's `commands` (short lists on one line)."""
    import yaml

    class Flow(list):
        pass

    def flow(v):
        if isinstance(v, list):
            return Flow(flow(a) for a in v) if all(not isinstance(a, dict) for a in v) else [flow(a) for a in v]
        if isinstance(v, dict):
            return {k: flow(a) for k, a in v.items()}
        return v

    yaml.SafeDumper.add_representer(Flow, lambda d, v: d.represent_sequence("tag:yaml.org,2002:seq", v,
                                                                              flow_style=True))
    body = flow({"name": name, "note": note, **cmd, "expect": []})
    return yaml.safe_dump([body], sort_keys=False, width=120)


# ---- charts ----------------------------------------------------------------------------------------------------------
def _figure_html(figs: list, title: str, intro: str, cdn: bool) -> str:
    import plotly.io as pio

    parts = []
    for k, (head, fig) in enumerate(figs):
        js = "cdn" if cdn else (k == 0)
        parts.append(f"<h2>{head}</h2>" + pio.to_html(fig, full_html=False, include_plotlyjs=js))
    return (f"<!doctype html><html lang='en'><head><meta charset='utf-8'><title>{title}</title>"
            "<meta name='viewport' content='width=device-width, initial-scale=1'><style>"
            ":root{--bg:#fafaf8;--fg:#1d1d1b;--muted:#5f5e5a}"
            "@media (prefers-color-scheme: dark){:root{--bg:#1d1d1b;--fg:#ecebe6;--muted:#a8a7a0}}"
            "body{background:var(--bg);color:var(--fg);font:15px/1.5 system-ui,sans-serif;margin:0 auto;"
            "max-width:1400px;padding:16px}p{color:var(--muted);max-width:75ch}h2{font-size:17px;margin:24px 0 4px}"
            f"</style></head><body><h1>{title}</h1><p>{intro}</p>{''.join(parts)}</body></html>")


COL = {"target": "#1a7f6e", "ref_target": "#1d1d1b", "ref_q": "#c2410c", "limit": "#9b9a93", "gen": "#2563eb"}


def _grid(names: list[str], cols: int = 3):
    from plotly.subplots import make_subplots

    rows = (len(names) + cols - 1) // cols
    return make_subplots(rows=rows, cols=cols, subplot_titles=names, shared_xaxes=True,
                         vertical_spacing=0.25 / max(rows, 1), horizontal_spacing=0.06), rows, cols


def fit_figures(res: dict, x: np.ndarray, dt: float, names: list[str]) -> list:
    import plotly.graph_objects as go

    t = np.arange(len(x)) * dt
    deg = np.degrees
    fig, rows, cols = _grid(names)
    for i, nm in enumerate(names):
        r, c = i // cols + 1, i % cols + 1
        show = i == 0
        fig.add_trace(go.Scattergl(x=t, y=deg(x[:, i]), name="recorded targets", line={"color": COL["ref_target"]},
                                   legendgroup="r", showlegend=show), r, c)
        n = len(res["generated"])
        fig.add_trace(go.Scattergl(x=t[:n], y=deg(res["generated"][:, i]), name="generated (wave)",
                                   line={"color": COL["gen"], "dash": "dash"}, legendgroup="g", showlegend=show), r, c)
    fig.update_layout(height=260 * rows, margin={"l": 40, "r": 10, "t": 40, "b": 30}, legend={"orientation": "h"})
    fig.update_yaxes(title_text="deg", col=1)
    sh = go.Figure()
    tw = np.arange(len(res["w"])) * dt
    sh.add_trace(go.Scattergl(x=tw, y=res["w"], name="shape from the recording", line={"color": COL["ref_target"]}))
    sh.add_trace(go.Scattergl(x=np.arange(len(res["freq"])) * dt, y=res["freq"], name="frequency, Hz (fitted)",
                              line={"color": COL["gen"]}, yaxis="y2"))
    for kind, a, b in res["bounds"]:
        sh.add_vrect(x0=a, x1=b, fillcolor=COL["limit"], opacity=0.08 if kind in waves.OSC else 0.18, line_width=0,
                     annotation_text=kind, annotation_position="top left")
    sh.update_layout(height=320, margin={"l": 40, "r": 40, "t": 30, "b": 30}, legend={"orientation": "h"},
                     yaxis={"title": "normalized"}, yaxis2={"title": "Hz", "overlaying": "y", "side": "right"})
    return [("The shared shape and its segments", sh), ("Each joint: recorded and generated targets", fig)]


def preview_figures(dr, refs: dict | None) -> list:
    import plotly.graph_objects as go

    names, model = dr.model.names, dr.model
    deg = np.degrees
    out = []
    for c in dr.cmds:
        fig, rows, cols = _grid(names)
        for i, nm in enumerate(names):
            r, cc = i // cols + 1, i % cols + 1
            show = i == 0
            fig.add_trace(go.Scattergl(x=c.t, y=deg(c.targets[:, i]), name="target", line={"color": COL["target"]},
                                       legendgroup="t", showlegend=show), r, cc)
            if c.pose is not None and c.n_pre:
                fig.add_trace(go.Scatter(x=[c.t[0], c.t[c.n_pre - 1]], y=deg([c.start[i], c.pose[i]]), mode="markers",
                                         name="start, pose held", marker={"color": COL["ref_q"], "size": 7},
                                         legendgroup="p", showlegend=show), r, cc)
            if refs and c.name in refs:
                rt, rq = refs[c.name]
                tt = np.arange(len(rq)) * dr.spec.dt
                if rt is not None:
                    fig.add_trace(go.Scattergl(x=tt, y=deg(rt[:, i]), name="reference targets",
                                               line={"color": COL["ref_target"], "dash": "dot"}, legendgroup="rt",
                                               showlegend=show), r, cc)
                fig.add_trace(go.Scattergl(x=tt, y=deg(rq[:, i]), name="reference angles (real)",
                                           line={"color": COL["ref_q"], "width": 1}, legendgroup="rq",
                                           showlegend=show), r, cc)
            j = model.joints[i]
            if not j.placeholder:
                for lim in (model.lower[i], model.upper[i]):
                    if np.isfinite(lim):
                        fig.add_hline(y=deg(lim), line={"color": COL["limit"], "dash": "dash", "width": 1}, row=r, col=cc)
            fig.add_vline(x=0, line={"color": COL["limit"], "width": 1}, row=r, col=cc)
        fig.update_layout(height=240 * rows, margin={"l": 40, "r": 10, "t": 40, "b": 30}, legend={"orientation": "h"})
        fig.update_yaxes(title_text="deg", col=1)
        ini = c.initial
        out.append((f"{c.name}: {c.note or c.spec.get('kind', '')}" + (f" (start: {ini.start}, pose "
                    f"{'first target' if ini.pose == 'first_target' else 'set'}, {ini.hold_target})" if ini else ""),
                    fig))
    return out


# ---- CLI -------------------------------------------------------------------------------------------------------------
def main_fit(args) -> int:
    from dryrun.commands import _load_targets

    path = Path(args.file).expanduser()
    names = None
    if args.joints:
        names = args.joints.split(",")
    else:
        try:
            d = np.load(path, allow_pickle=False) if path.suffix == ".npz" else {}
            names = [str(n) for n in d[args.joints_key]] if args.joints_key in d else None
        except (OSError, ValueError):
            names = None
    if names is None:
        raise SystemExit("give --joints a,b,... (the file has no joint names)")
    _, x = _load_targets(path, args.key, None, names, args.joints_key)
    res = fit(x, args.dt, names, args.tolerance, args.knots_per_cycle)
    deg = np.degrees
    print(f"{path.name} {args.key}: {len(x)} steps of {args.dt * 1e3:g} ms, {len(names)} joints; one shape, the "
          f"joints within {res['spread']:.2g} of their amplitude of it")
    print(f"segments: {', '.join(next(iter(s)) for s in res['command']['shape']['segments'])}")
    print(f"{'joint':10s} {'centre':>9s} {'amplitude':>9s} {'sign':>5s} {'rms':>8s} {'max':>8s}  (deg)")
    cmd = res["command"]
    for i, nm in enumerate(names):
        print(f"{nm:10s} {deg(cmd['centre'][nm]):9.3f} {deg(cmd['amplitude'][nm]):9.3f} {cmd['sign'][nm]:5.0f} "
              f"{deg(res['rms'][i]):8.4f} {deg(res['max'][i]):8.4f}")
    text = _yaml(cmd, args.name, f"fitted to {path.name} {args.key} by dryrun curve fit "
                                 f"(rms {deg(res['rms'].mean()):.3f} deg, max {deg(res['max'].max()):.3f} deg)")
    if args.out:
        Path(args.out).write_text(text)
        print(f"command written to {args.out}")
    else:
        print(text)
    if args.html:
        html = _figure_html(fit_figures(res, x, args.dt, names), f"Curve fit · {path.name}",
                            f"The recorded targets ({args.key}) split into one shared shape and a centre, amplitude "
                            f"and sign per joint, then generated again from the fitted segments. "
                            f"RMS {deg(res['rms'].mean()):.3f}° (mean of the joints), worst "
                            f"{deg(res['max'].max()):.3f}°.", args.cdn)
        Path(args.html).write_text(html)
        print(f"chart: {args.html}")
    return 0


def main_preview(args) -> int:
    from dryrun.commands import _load_targets
    from dryrun.analysis.analyze import Analysis
    from dryrun.spec import load

    spec = load(args.spec)
    dr = Analysis(spec, log=print)
    dr.prepare(args.controls or spec.controls)
    if args.only:
        dr.cmds = [c for c in dr.cmds if c.name in args.only]
    refs = {}
    r = spec.reference
    if r is not None:
        rq = _load_targets(spec.path(r.file), r.key, None, dr.model.names, "joints")[1]
        rt = _load_targets(spec.path(r.file), r.targets_key, None, dr.model.names, "joints")[1] if r.targets_key else None
        refs = {c.name: (rt, rq) for c in dr.cmds}
    if args.export:
        out = Path(args.export)
        out.mkdir(parents=True, exist_ok=True)
        for c in dr.cmds:
            np.savez_compressed(out / f"{c.name}.npz", time=c.t, target=c.targets, start=c.start,
                                joints=np.array(dr.model.names))
            header = "time," + ",".join(dr.model.names)
            np.savetxt(out / f"{c.name}.csv", np.column_stack([c.t, c.targets]), delimiter=",", header=header,
                       comments="", fmt="%.6f")
        print(f"targets of {len(dr.cmds)} commands written to {out}/ (npz and csv)")
    html = _figure_html(preview_figures(dr, refs), f"Commands · {spec.name}",
                        "Every command as the simulator gets it, in degrees: the way to the start pose and the hold "
                        "(negative times), then the command from t = 0. Dots: where the simulation starts and the pose "
                        "held before the command. Dashed grey: joint limits. With a reference recording: its targets "
                        "(dotted) and the real angles.", args.cdn)
    path = Path(args.out or f"curves-{spec.name}.html")
    path.write_text(html)
    print(f"chart: {path}")
    print(json.dumps({c.name: {"steps": len(c.t), "from_s": round(float(c.t[0]), 4), "to_s": round(float(c.t[-1]), 4)}
                      for c in dr.cmds}))
    return 0


def add_parser(sub) -> None:
    """`curve fit` and `curve preview` on an argparse subparsers object (dryrun's and robot_studio's command)."""
    cv = sub.add_parser("curve", help="make and look at joint commands for a dry-run (dryrun/analysis/curve.py)")
    cs = cv.add_subparsers(dest="curve_command", required=True)
    f = cs.add_parser("fit", help="a recording's targets as one wave command: centre, amplitude and sign per joint, "
                                  "one shared shape (ramp, sweep, sine)")
    f.add_argument("file", help="the recording (.npz, .npy, .csv, .json, .pt)")
    f.add_argument("--key", default="des_dof_pos", help="its targets (default des_dof_pos)")
    f.add_argument("--joints-key", default="joints", help="its array of joint names (default joints)")
    f.add_argument("--joints", help="the joint names in the file's column order, comma separated (if it has none)")
    f.add_argument("--dt", type=float, default=0.0025, help="s between samples (default 0.0025)")
    f.add_argument("--name", default="fitted", help="the command's name")
    f.add_argument("--tolerance", type=float, default=1e-3,
                   help="how far a joint may be from the shared shape, as a fraction of its amplitude")
    f.add_argument("--knots-per-cycle", type=float, default=2.0, help="frequency points per cycle of the sweep (2)")
    f.add_argument("-o", "--out", help="write the command (YAML, for a spec's commands) here; default: print it")
    f.add_argument("--html", metavar="FILE", help="chart: recorded vs generated targets, the shape and its frequency")
    f.add_argument("--cdn", action="store_true", help="the chart loads plotly from the web (smaller file)")
    f.set_defaults(func=lambda a: __import__("dryrun.analysis.curve", fromlist=["x"]).main_fit(a))
    v = cs.add_parser("preview", help="chart a dry-run spec's commands as the simulator gets them (no simulator)")
    v.add_argument("spec", help="the dry-run spec (YAML)")
    v.add_argument("--only", action="append", metavar="NAME", help="only this command (repeat)")
    v.add_argument("--controls", action="store_true", help="also the positive controls")
    v.add_argument("-o", "--out", help="the chart (default curves-<name>.html)")
    v.add_argument("--export", metavar="DIR", help="also write each command's targets as npz and csv")
    v.add_argument("--cdn", action="store_true", help="the chart loads plotly from the web (smaller file)")
    v.set_defaults(func=lambda a: __import__("dryrun.analysis.curve", fromlist=["x"]).main_preview(a))
