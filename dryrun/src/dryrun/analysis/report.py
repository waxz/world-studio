"""The report: one HTML page that says whether each command is safe to run on the robot, and why.

  - For the robot: per command, ready / with care / not, from the simulated run (it failed, the safety monitor would
    stop it, a serious finding) and its risks (tracking, drift, what is left at the end, the margins to the torque,
    speed and joint limits, clearance); the positive controls apart.
  - Motion: the robot as it moved, from up to three viewpoints (media/, `media_folder` in render.py), played with
    the charts: the charts' cursor follows the picture, and hovering or clicking a chart moves the picture there.
  - Per command: how the command is made (its kind and settings, the targets' range, speed and acceleration) and a
    checklist of the risks with this command's worst values.
  - Charts per joint: the angle (target, simulated, the real robot where the command replays the reference), the
    tracking error with its slow part (drift), the speed, the torque (what the PD asked, what the motor gave, the
    joint-side torque a sensor would read, what following the target exactly needs by Pinocchio), the Pinocchio -
    simulator residual; per command the closest approach of the robot's own shapes and the self-contact force.
  - The robot: mass, links, joints, collision shapes, the actuator per joint, the start.

Plotly is included in the file so it opens offline (--cdn loads it from the web). The pictures are files next to the
page (media/): keep the folder together. Arrays are stored as int16 with a scale per joint (about 1e-4 of their
range).
"""

from __future__ import annotations

import base64
import html
import json
from pathlib import Path

import numpy as np

from dryrun import sequence
from dryrun.analysis.analyze import describe_start
from dryrun.analysis.checks import SIM_LABEL
from dryrun.session import SERIOUS

MAX_POINTS = 4000

# The risks a command can carry to the robot: (id, title, what it means on the robot, finding and risk kinds).
CHECKS = [
    ("monitor", "Safety monitor", "the run-time monitor (on the robot it damps the joints and ends the run): joint "
     "limits, tracking, speed, torque, target steps", ["trip"]),
    ("limits", "Joint limits", "a target beyond a real stop, a joint at its stop, or close to it: the hardware stop "
     "takes the load", ["command_limit", "joint_limit", "limit_margin"]),
    ("torque", "Torque", "the motor at its limit (the PD asks for more than it gives), or near it: the joint lags, "
     "heats and may not hold", ["torque", "torque_margin"]),
    ("speed", "Speed", "faster than the speed limit, or near it", ["speed", "speed_margin"]),
    ("collision", "Self-collision", "two of the robot's own bodies touch (the simulator's contact force, or the shapes "
     "overlap along the angles), come closer than the collision guard allows (on the robot it stops the run), or "
     "come close", ["contact", "collision", "clearance"]),
    ("tracking", "Tracking", "the angle far from its target during the command: lag, overshoot; the robot does "
     "something else than the command says", ["tracking"]),
    ("drift", "Drift", "a slow offset of the angle from its target (gravity against a low kp, friction): the pose "
     "creeps away, and adds to any calibration error on the robot", ["drift", "settle"]),
    ("range", "Beyond the reference", "outside the angles the real robot already went through (spec reference)",
     ["range"]),
    ("numeric", "Simulation", "the simulation blew up (NaN): the command or the model is broken", ["nan"]),
]


def _guard_margin(dr) -> str:
    g = getattr(dr, "guard", None)
    return "off" if g is None else f"{g.margin * 1e3:g} mm"


def _pack(x: np.ndarray) -> dict:
    """(steps, joints) or (steps,) -> base64 int16 with offset and scale per column; nan as -32768."""
    x = np.asarray(x, float)
    one = x.ndim == 1
    x = x[:, None] if one else x
    lo = np.nanmin(np.where(np.isfinite(x), x, np.nan), 0) if np.isfinite(x).any() else np.zeros(x.shape[1])
    hi = np.nanmax(np.where(np.isfinite(x), x, np.nan), 0) if np.isfinite(x).any() else np.zeros(x.shape[1])
    lo, hi = np.nan_to_num(lo), np.nan_to_num(hi)
    scale = np.where(hi > lo, (hi - lo) / 65000.0, 1.0)
    q = np.round((x - lo) / scale - 32500)
    q = np.where(np.isfinite(x), q, -32768).astype("<i2")
    return {"b": base64.b64encode(q.T.tobytes()).decode(), "lo": lo.tolist(), "s": scale.tolist(), "n": x.shape[0],
            "one": one}


def _table(head: list[str], rows: list[list], cls: str = "") -> str:
    h = "".join(f"<th>{html.escape(str(x))}</th>" for x in head)
    body = "".join("<tr>" + "".join(f"<td>{x}</td>" for x in r) + "</tr>" for r in rows)
    return f'<div class="tw"><table class="{cls}"><thead><tr>{h}</tr></thead><tbody>{body}</tbody></table></div>'


def _f(x, d=3):
    if x is None:
        return "–"
    if isinstance(x, float) and not np.isfinite(x):
        return "∞" if x > 0 else "−∞"
    return f"{x:.{d}f}"


def _chips(kinds, expect=None):
    if kinds is None:
        return "–"
    if not kinds:
        return '<span class="muted">nothing</span>'
    out = []
    for k in kinds:
        cls = "chip" + ("" if expect is None else (" hit" if k in expect else " extra")) + (" serious" if k in SERIOUS else "")
        out.append(f'<span class="{cls}">{html.escape(k)}</span>')
    return " ".join(out)


def _verdict(o) -> str:
    if o.error:
        return '<span class="bad">✖ error</span>'
    v = o.checks["verdict"] if o.checks else None
    if v is None:
        return '<span class="muted">none given</span>'
    if v["pass"]:
        return '<span class="good">✔ as expected</span>'
    what = f"missed {', '.join(v['missed'])}" if v["missed"] else f"found {', '.join(v['extra'])}"
    return f'<span class="bad">✖ {html.escape(what)}</span>'


STATUS = {"yes": ("good", "✔ ready"), "care": ("warn", "▲ with care"), "no": ("bad", "✖ not for the robot")}


def _status(r: dict) -> str:
    cls, text = STATUS[r["status"]]
    return f'<span class="st {cls}">{text}</span>' + (' <span class="chip">control</span>' if r["control"] else "")


# ---- per command -----------------------------------------------------------------------------------------------------
def _value(v) -> str:
    if isinstance(v, float):
        return f"{v:g}"
    if isinstance(v, (list, tuple)):
        if len(v) > 8 and all(isinstance(x, (int, float)) for x in v):
            return "[" + ", ".join(f"{x:g}" for x in v[:8]) + f", … {len(v)} values]"
        return "[" + ", ".join(_value(x) for x in v) + "]"
    if isinstance(v, dict):
        return "{" + ", ".join(f"{k}: {_value(x)}" for k, x in v.items()) + "}"
    return str(v)


def _finish_text(fin) -> str:
    if fin.pose == "none":
        return "none: the run ends where the stop leaves the joints"
    if fin.pose == "initial":
        return f"back to the pose held before the command in {fin.time:g} s, held {fin.hold:g} s"
    return f"to {_value(fin.pose if isinstance(fin.pose, (str, dict)) else fin.pose.model_dump())} in {fin.time:g} s"


def _generator(dr, o) -> str:
    """How the command is made: its settings, and what its targets ask of the joints (on the model, step 3)."""
    c, names = o.cmd, dr.model.names
    spec = {k: v for k, v in (c.spec or {}).items() if v not in (None, [], {}) and k not in ("name", "note", "expect")}
    rows = "".join(f"<div class='k'>{html.escape(k)}</div><div class='mono'>{html.escape(_value(v))}</div>"
                   for k, v in spec.items())
    rec = c.t >= 0
    tg = (c.targets - dr.enc_offset)[rec] if rec.any() else c.targets - dr.enc_offset
    pre = o.pre
    fr = c.freq[np.isfinite(c.freq)] if c.freq is not None else np.zeros(0)
    window = (o.sim["phase"] == 4).sum() * dr.spec.dt if o.sim is not None and "phase" in o.sim else c.t[-1] + dr.spec.dt
    facts = [("command", f"{window:.2f} s from t = 0, {c.mode} mode" + (f"; {fr.min():.2f} to {fr.max():.2f} Hz" if len(fr) else "")),
             ("start", describe_start(c.initial or dr.spec.initial)),
             ("stop", f"brought to rest, then held {dr.spec.stop.hold:g} s" if dr.spec.stop.enabled else "none"),
             ("finish", _finish_text(dr.spec.finish))]
    jr = []
    for i, n in enumerate(names):
        jr.append([f"<b>{n}</b>", f"{np.nanmin(tg[:, i]):+.3f} … {np.nanmax(tg[:, i]):+.3f}",
                   _f(float(np.nanmax(tg[:, i]) - np.nanmin(tg[:, i])) / 2, 3),
                   _f(float(pre["max_speed"][i]), 2), _f(float(np.nanmax(np.abs(pre["ddq"][:, i]))), 1),
                   _f(float(pre["max_need"][i]), 1)])
    return ("<div class='facts'>" + "".join(f"<div class='k'>{k}</div><div>{html.escape(v)}</div>" for k, v in facts)
            + rows + "</div>"
            + _table(["joint", "targets, rad", "half range", "peak speed, rad/s", "peak accel., rad/s²",
                      "torque to follow, N m"], jr, "num"))



def _pair_name(model, clear: dict, k: int) -> str:
    if k < 0:
        return f"none within {clear['within'] * 1e3:g} mm"
    a, b = clear["pairs"][k]
    return f"{model.body_of(a)} / {model.body_of(b)}"


def _closest(clear: dict) -> str:
    d, w = float(np.min(clear["min"])), clear.get("within")
    return f"over {w * 1e3:g} mm apart" if w is not None and d >= w else f"{d * 1e3:.1f} mm closest"

def _checklist(dr, o, r) -> str:
    """Each risk with this command's worst value and its state: what to check before the robot."""
    c = o.checks
    if c is None:
        return f"<p class='bad'>{html.escape(o.error or 'not run')}</p>"
    names = dr.model.names
    m = c["risks"]
    kinds = {}
    for f in c["findings"]:
        kinds.setdefault(f["kind"], []).append(f)
    for f in m["items"]:
        kinds.setdefault(f["kind"], []).append(f)
    for w in c["warnings"]:
        kinds.setdefault("clearance", []).append({"kind": "clearance", "text": w})
    trips = o.sim.get("trips") or []
    if trips:
        kinds["trip"] = [{"kind": "trip", "text": f"{t['phase']}: {t['text']}"} for t in trips]
    ck = dr.spec.checks

    def worst(arr, unit, fmt="{:.3f}"):
        a = np.asarray(arr, float)
        if not np.isfinite(a).any():
            return "–"
        i = int(np.nanargmax(np.where(np.isfinite(a), a, -np.inf)))
        return f"{fmt.format(a[i])} {unit} ({names[i]})"

    to_stop = np.asarray(m["to_stop"], float)
    clear = c["clearance"]["min"]
    value = {
        "monitor": f"{len(trips)} trips" if trips else "no trip",
        "limits": (f"{np.nanmin(to_stop) * 1e3:.0f} mrad from a stop ({names[int(np.nanargmin(to_stop))]})"
                   if np.isfinite(to_stop).any() else "no real stops"),
        "torque": worst(m["torque_frac"] * 100, "% of the effort", "{:.0f}"),
        "speed": worst(m["speed_frac"] * 100, "% of the limit", "{:.0f}"),
        "collision": (_closest(c["clearance"]) if len(clear) else "no pairs")
                     + (f"; {len(o.sim.get('contacts') or [])} contacts" if o.sim.get("contacts") else ""),
        "tracking": worst(m["tracking_max"], "rad max"),
        "drift": worst(m["drift"], "rad slow") + "; at the end " + worst(m["final_error"], "rad"),
        "range": "checked" if "lo" in (dr.env or {}) else "no reference",
        "numeric": "blew up" if o.sim.get("blew_up") is not None else "finite",
    }
    limit = {"monitor": "spec safety", "limits": f"real stops; care within {ck.limit_margin:g} rad",
             "torque": f"effort limit; care above {ck.margin * 100:.0f} %", "speed": f"care above {ck.margin * 100:.0f} %",
             "collision": f"contact {ck.contact_force:g} N; guard {_guard_margin(dr)}; care under "
                          f"{ck.clearance_warn * 1e3:g} mm",
             "tracking": f"{ck.tracking_error:g} rad", "drift": f"{ck.drift:g} rad over {ck.drift_window:g} s; end {ck.settle_error:g} rad",
             "range": "the reference ± its margin", "numeric": "–"}
    rows = []
    for cid, title, what, ks in CHECKS:
        hit = [f for k in ks for f in kinds.get(k, [])]
        bad = (cid == "monitor" and bool(hit)) or any(f.get("kind") in SERIOUS for f in hit)
        state = ("bad", "✖") if bad else (("warn", "▲") if hit else ("good", "✔"))
        detail = "; ".join(html.escape(f["text"]) for f in hit[:3]) + (f"; {len(hit) - 3} more" if len(hit) > 3 else "")
        rows.append([f"<span class='{state[0]}'>{state[1]}</span> <b>{title}</b>", f"<span class='small'>{what}</span>",
                     html.escape(limit[cid]), html.escape(value[cid]), detail or "<span class='muted'>–</span>"])
    return (f"<p>{_status(r)} " + html.escape("; ".join(r["reasons"][:6])) + "</p>"
            + _table(["check", "what it means on the robot", "limit", "this command", "found"], rows, "check")
            + _contacts(dr, o))


def _contacts(dr, o) -> str:
    """The simulator's self-contacts against the URDF's shapes (checks.contact_pairs), per pair of links."""
    pairs = (o.checks or {}).get("contact_pairs") or []
    if not pairs:
        return ""
    sim = SIM_LABEL.get((o.sim.get("info") or {}).get("simulator", "mujoco"), "the simulator")
    t = o.cmd.t
    what = {"both": ("bad", "both: a contact"), "simulator": ("warn", f"only {sim}: its shapes differ"),
            "urdf": ("bad", f"only the URDF's shapes: {sim} did not collide them")}
    rows = []
    for p in pairs:
        cls, txt = what[p["verdict"]]
        simcol = (f"{p['force']:.0f} N, from t = {t[min(p['first'], len(t) - 1)]:.2f} s for {p['steps'] * dr.spec.dt:.3f} s"
                  if p["steps"] else "–")
        coal = ("not checked" if p["coal"] is None else f"over {p['within'] * 1e3:g} mm" if p.get("within") is not None
                and p["coal"] >= p["within"] else f"{p['coal'] * 1e3:+.1f} mm")
        rows.append([html.escape(" / ".join(p["bodies"])), simcol, coal, f"<span class='{cls}'>{html.escape(txt)}</span>"])
    return ("<h4>Self-contacts: the simulator against the URDF's shapes</h4>"
            + _table(["links", sim, "URDF shapes (Coal), closest", "verdict"], rows))


def _payload(dr, media: dict | None) -> dict:
    model, act = dr.model, dr.act
    ref = dr.reference
    cmds = []
    for o in dr.outcomes:
        c = o.cmd
        n = len(c.t)
        stride = int(np.ceil(n / MAX_POINTS))
        sl = slice(None, None, stride)
        r = dr.readiness(o)
        item = {"name": c.name, "note": c.note, "expect": c.expect, "stride": stride, "dt": dr.spec.dt,
                "t": _pack(c.t[sl]), "target": _pack((c.targets - dr.enc_offset)[sl]),
                "need": _pack(o.pre["need"][sl]), "pre_clear": None, "sim": None, "findings": o.pre["findings"],
                "error": o.error, "readiness": r, "generator": _generator(dr, o), "checklist": _checklist(dr, o, r)}
        pc = o.pre["clearance"]
        if len(pc["min"]):
            item["pre_clear"] = {"t": c.t[pc["index"]].round(4).tolist(), "d": (pc["min"] * 1e3).round(2).tolist(),
                                 "pair": [_pair_name(model, pc, k)
                                          for k in pc["pair"]]}
        if o.sim is not None:
            sim, chk = o.sim, o.checks
            from dryrun.analysis.checks import joint_side

            rk = chk["risks"]
            item["sim"] = {"q": _pack(sim["q_sim"][sl]), "dq": _pack(sim["dq"][sl]), "tau_pd": _pack(sim["tau_pd"][sl]),
                           "tau": _pack(sim["tau"][sl]), "tau_joint": _pack(joint_side(sim, act)[sl]),
                           "residual": _pack(chk["cross"]["residual"][sl]), "contact": _pack(sim["contact"][sl]),
                           "error": _pack(rk["error"][sl]), "slow": _pack(rk["slow"][sl]),
                           "speed_limit": np.asarray(chk["speed_limit"]).tolist()}
            if "phase" in sim:
                ph = np.asarray(sim["phase"], int)
                rec = np.where(ph == 4)[0]
                item["window"] = [float(c.t[rec[0]]), float(c.t[rec[-1]])] if len(rec) else None
                item["phases"] = [[sequence.PHASES[p], float(c.t[k])] for k, p in enumerate(ph)
                                  if k == 0 or p != ph[k - 1]]
            sc = chk["clearance"]
            if len(sc["min"]):
                item["sim"]["clear"] = {"t": c.t[sc["index"]].round(4).tolist(), "d": (sc["min"] * 1e3).round(2).tolist(),
                                        "pair": [_pair_name(model, sc, k)
                                                 for k in sc["pair"]]}
            item["sim_findings"] = chk["findings"] + rk["items"]
            item["warnings"] = chk["warnings"]
            item["verdict"] = chk["verdict"]
            item["found"] = chk["found"]
            item["contacts"] = (sim.get("contacts") or [])[:20]
            item["sim_info"] = {k: v for k, v in (sim.get("info") or {}).items() if k not in ("body_names", "range")}
            # the real robot's angles where the command replays the reference's targets, or says it reproduces them
            # (compare_reference: true), when it is as long as the recording
            replays = c.spec.get("kind") == "replay" and dr.spec.reference is not None and \
                Path(dr.spec.path(c.spec.get("file", ""))) == dr.spec.path(dr.spec.reference.file)
            if ref and ref.get("q") is not None and (replays or c.spec.get("compare_reference")) and \
                    len(ref["q"]) == (int(np.sum(o.sim["phase"] == 4)) if o.sim and "phase" in o.sim else n - c.n_pre):
                real = np.full((n, len(model.names)), np.nan)
                k0 = int(np.argmax(o.sim["phase"] == 4)) if "phase" in o.sim else c.n_pre
                real[k0:k0 + len(ref["q"])] = ref["q"]
                item["real"] = _pack((real + dr.shift)[sl])
        cmds.append(item)
    env = {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in (getattr(dr, "env", {}) or {}).items()}
    if "lo" in env:  # in the simulated angle's frame, like every angle on the charts
        env["lo"] = (np.asarray(env["lo"]) + dr.shift).tolist()
        env["hi"] = (np.asarray(env["hi"]) + dr.shift).tolist()
    ck = dr.spec.checks
    sim_name = "the robot" if dr.on == "hardware" else {"mujoco": "MuJoCo", "isaac": "Isaac Sim"}[dr.spec.simulator]
    return {"simulator": sim_name, "joints": model.names, "lower": model.lower.tolist(), "upper": model.upper.tolist(),
            "placeholder": [j.placeholder for j in model.joints], "effort": act["effort_limit"].tolist(),
            "stop_margin": ck.stop_margin, "clearance_warn": ck.clearance_warn * 1e3,
            "contact_force": ck.contact_force, "tracking_error": ck.tracking_error, "drift": ck.drift,
            "env": env, "commands": cmds, "media": media}


def _run_table(dr) -> str:
    """The run loop per command: time in each phase, what happened, the safety monitor, the timing on the robot."""
    rows = []
    hardware = dr.on == "hardware"
    for o in dr.outcomes:
        if not o.sim or "phase" not in o.sim:
            continue
        ph = o.sim["phase"]
        spent = ", ".join(f"{n} {np.sum(ph == i) * dr.spec.dt:.2f} s" for i, n in enumerate(sequence.PHASES)
                          if np.any(ph == i))
        ev = "; ".join(html.escape(e["text"]) for e in o.sim.get("events") or [] if e.get("text")) or "–"
        trips = o.sim.get("trips") or []
        tr = "<br>".join(html.escape(f"{t['phase']} step {t['step']}: {t['text']}") for t in trips[:6]) or "none"
        if trips and len(trips) > 6:
            tr += f"<br>… {len(trips) - 6} more"
        tm = o.sim.get("timing") or {}
        timing = (f"period {tm['period_mean_ms']:.2f} ms (p99 {tm['period_p99_ms']:.2f}, max {tm['period_max_ms']:.2f}); "
                  f"{tm['late_ticks']} late ticks" if "period_mean_ms" in tm else "–")
        rows.append([f"<b>{html.escape(o.cmd.name)}</b>", html.escape(o.cmd.mode), spent, ev,
                     ("<b>stopped</b>: " if o.sim.get("abort") else ("" if hardware else "would stop: ") if trips else "") + tr,
                     timing])
    if not rows:
        return ""
    return "<h3>The run loop</h3>" + _table(["command", "mode", "phases", "events", "safety monitor", "loop timing"],
                                            rows, "sum")


def write(dr, path: Path, cdn: bool = False, media: dict | None = None) -> Path:
    """report.html. media: media/index.json's content (default: read from the folder when it is there)."""
    path = Path(path)
    if media is None and (path.parent / "media" / "index.json").exists():
        media = json.loads((path.parent / "media" / "index.json").read_text())
    s, m, a, summ = dr.spec, dr.model, dr.act, dr.summary
    info = next((o.sim["info"] for o in dr.outcomes if o.sim), {}) or {}
    hardware = dr.on == "hardware"
    simname = "the robot" if hardware else {"mujoco": "MuJoCo", "isaac": "Isaac Sim"}[s.simulator]
    if hardware:
        hw = s.hardware
        engine = (f"the real robot, driver {hw.driver}" + (f" {hw.host}:{hw.port}" if hw.driver != "python" else f" {hw.module}:{hw.cls}")
                  + f"; measured torque {'yes' if info.get('measured_torque') else 'no (the PD torque from the commands instead)'}")
        coll = ""
    elif s.simulator == "isaac":
        engine = (f"Isaac Sim {info.get('isaacsim', '')}, PhysX TGS, articulation solver iterations "
                  f"{info.get('solver_iterations')}, self-collisions {'on' if info.get('self_collisions') else 'off'}")
        coll = (f"; PhysX: {info.get('filtered_pairs', 0)} link pairs filtered"
                + (f"; links without &lt;inertial&gt; given 1 g: {', '.join(info.get('massless_links', []))}"
                   if info.get("massless_links") else "")
                + (f"; joints from a shapeless link moved onto its body: {', '.join(info.get('rejoined_joints', []))}"
                   if info.get("rejoined_joints") else "")) if info else ""
    else:
        engine = f"MuJoCo {info.get('mujoco', '')}, integrator {info.get('integrator', '–')}"
        coll = (f"; MuJoCo: {info.get('collision_geoms')} geoms, parent-child pairs filtered, "
                f"{len(info.get('start_pairs', []))} pairs touching at the start excluded") if info else ""
    ov = dr.overall()
    verdicts = [o for o in dr.outcomes if o.checks and o.checks["verdict"] is not None]
    passed = sum(1 for o in verdicts if o.checks["verdict"]["pass"])
    # ---- the banner
    n = ov["counts"]
    cls, _ = STATUS[ov["status"]]
    word = {"yes": "Ready for the robot", "care": "Can run on the robot, with care", "no": "Not ready for the robot"}[ov["status"]]
    banner = (f"<div class='banner {cls}'><b>{word}</b> · {n['yes']} ready, {n['care']} with care, {n['no']} not, of "
              f"{ov['commands']} commands" + (f" · {ov['controls']} positive controls apart (made to fail: they show "
                                               f"the checks work)" if ov["controls"] else "")
              + "<div class='small'>A command is not for the robot when it failed, the safety monitor would stop it, or "
                f"a serious finding ({', '.join(sorted(SERIOUS))}): the gate before a robot run (dryrun run --on "
                "hardware) refuses it. With care: something else was found, or a risk shows (tracking, drift, margins, "
                "clearance); look at its checklist below.</div></div>")
    # ---- per command
    rows = []
    for o in dr.outcomes:
        c, r = o.cmd, dr.readiness(o)
        mg = o.checks["risks"] if o.checks else None
        res = o.checks["cross"] if o.checks else None
        kind = (c.spec or {}).get("kind", "")
        rows.append([f"<a href='#motion' data-cmd='{html.escape(c.name)}' class='pick'><b>{html.escape(c.name)}</b></a>"
                     f"<div class='muted small'>{html.escape(kind)} · {html.escape(c.note)}</div>",
                     f"{(c.t[-1] + s.dt):.2f} s", _status(r),
                     "<span class='small'>" + html.escape("; ".join(r["reasons"][:3]))
                     + (f" … {len(r['reasons']) - 3} more" if len(r["reasons"]) > 3 else "") + "</span>",
                     _chips(sorted({f['kind'] for f in o.pre['findings']})),
                     _chips(o.checks["found"] if o.checks else None, c.expect),
                     (_f(float(np.max(mg["torque_frac"])) * 100, 0) + " %") if mg else "–",
                     (_f(float(np.max(mg["speed_frac"])) * 100, 0) + " %") if mg else "–",
                     _f(float(np.max(mg["tracking_max"])), 3) if mg else "–",
                     _f(float(np.max(mg["drift"])), 3) if mg else "–",
                     _verdict(o), _f(float(np.nanmax(res["rms"])), 4) if res else "–"])
    summary = _table(["command", "run", "for the robot", "why", "on the model", f"in {simname}",
                      "torque peak", "speed peak", "tracking, rad", "drift, rad", "expectation",
                      f"Pinocchio − {simname}, N m rms"], rows, "sum")
    # ---- the robot
    jr = []
    for i, j in enumerate(summ["joints"]):
        lim = (f"{_f(j['lower'])} … {_f(j['upper'])}" + (' <span class="chip extra">placeholder</span>' if j["placeholder"] else ""))
        jr.append([f"<b>{j['name']}</b>", j["kind"], lim, _f(j["effort"], 0), _f(j["velocity"], 1),
                   _f(float(a["effort_limit"][i]), 0), _f(float(a["saturation"][i]), 0), _f(float(a["velocity_limit"][i]), 1),
                   _f(float(a["kp"][i]), 1), _f(float(a["kd"][i]), 2), _f(float(a["armature"][i]), 4),
                   _f(float(a["damping"][i]), 3), _f(float(a["friction"][i]), 4), _f(float(a["encoder_bias"][i]), 4),
                   _f(float(dr.q0[i]), 3), _f(j["gravity_at_start"], 2), _f(j["inertia_at_start"], 3)])
    joints = _table(["joint", "kind", "URDF limits, rad", "URDF effort", "URDF speed", "effort limit", "stall torque",
                     "no-load speed", "kp", "kd", "armature", "damping", "friction", "encoder bias", "start, rad",
                     "gravity torque at start", "inertia at start, kg m²"], jr, "num")
    mass_sim = info.get("mass")
    dof = summ.get("dof") or {}
    kinds = ", ".join(f"{v} {k}" for k, v in (dof.get("kinds") or {}).items())
    card = [
        ("Robot", f"{html.escape(Path(summ['source']).name)} <span class='muted small'>{html.escape(summ['source'])}</span>"),
        ("Mass", f"{summ['mass']:.3f} kg (Pinocchio, every link)" + (f", {mass_sim:.3f} kg in {simname}" if mass_sim else "")),
        ("Links, joints", f"{summ['links']} links from the root {html.escape(summ['root'])}; {dof.get('joints', len(m.names))} "
                          f"moving joints ({kinds})" + (f", mimic: {', '.join(dof['mimic'])}" if dof.get("mimic") else "")
                          + f"; {len(m.names)} driven here"),
        ("Collision", f"{summ['collision_shapes']} shapes, {summ['collision_pairs']} pairs checked by Pinocchio + Coal "
                      f"({len(summ['pairs_skipped'])} skipped: same body or joined by a joint"
                      + (f", {len(dr.start_overlaps)} overlap in the start pose" if dr.start_overlaps else "") + ")" + coll),
        ("Base", f"fixed {s.robot.base_height:g} m above {'the ground' if s.robot.ground else 'nothing (no ground)'}"),
        ("Actuator", f"{html.escape(a['name'])}: " + (
            "PD on the encoder angle with the DC motor's torque-speed line (Isaac Lab's DCMotor, PACE's PaceDCMotor), "
            f"torque delay {a['delay_steps']} steps ({a['delay_steps'] * s.dt * 1e3:g} ms)" if a["kind"] == "pd_dc_motor" else
            "implicit PD in the solver (Isaac Lab's ImplicitActuator), max force the effort limit")
            + f"; kp {a['kp'].min():g}…{a['kp'].max():g}, kd {a['kd'].min():g}…{a['kd'].max():g}; bias convention {a['bias_convention']}"),
        ("Simulation", f"{engine}, dt {s.dt * 1e3:g} ms, gravity {s.gravity}"),
        ("Start", describe_start(s.initial) + ("; some commands set their own" if any(c.initial for c in s.commands) else "")),
        ("Stop", f"brought to rest, held {s.stop.hold:g} s" if s.stop.enabled else "none"),
        ("Finish", _finish_text(s.finish)),
    ]
    if s.reference is not None:
        env = dr.env
        card.append(("Reference", f"{html.escape(str(s.reference.file))}: recorded range ±{s.reference.angle_margin} rad; "
                                  f"speed limit {s.reference.speed_factor}× the replay's peak; torque-limit time in "
                                  f"{s.reference.torque_window:g} s windows up to the replay's"
                                  + (f" (max {np.max(env['sat']):.3f} s)" if "sat" in env else "")))
    for w in summ["warnings"]:
        card.append(("Warning", html.escape(w)))
    card_html = "".join(f"<div class='k'>{k}</div><div>{v}</div>" for k, v in card)
    checks_static = _table(["check", "what it means on the robot", "finding (serious in red) or risk"],
                           [[f"<b>{t}</b>", w, " ".join(f"<span class='chip{' serious' if k in SERIOUS else ''}'>{k}</span>"
                                                       for k in ks)] for _, t, w, ks in CHECKS], "check")
    plotly = ('<script src="https://cdn.plot.ly/plotly-2.35.2.min.js"></script>' if cdn else
              f"<script>{_plotly_js()}</script>")
    data = json.dumps(_payload(dr, media), separators=(",", ":"), default=float).replace("<", "\\u003c")
    title = html.escape(f"{s.name} · {simname}")
    headline = ((f"{passed} of {len(verdicts)} commands as expected · " if verdicts else "")
                + f"{len(dr.outcomes)} commands · {summ['mass']:.2f} kg · {len(m.names)} joints · {simname}")
    page = TEMPLATE
    for k, v in {"title": title, "plotly": plotly, "summary": summary, "joints": joints, "card": card_html,
                 "banner": banner, "checks": checks_static, "run": _run_table(dr), "headline": html.escape(headline)}.items():
        page = page.replace("{{" + k + "}}", v)
    page = page.replace("{{data}}", data)  # last: the data holds user text
    path.write_text(page)
    return path


def _plotly_js() -> str:
    from plotly.offline import get_plotlyjs

    return get_plotlyjs()


TEMPLATE = r"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>{{title}}</title>
<style>
:root{color-scheme:light;--bg:#fff;--fg:#191919;--muted:#666;--line:#e3e3e3;--panel:#f7f7f7;
 --s1:#257de0;--s2:#f47230;--s3:#00b894;--s4:#6a4ce2;--neutral:#8a8a8a;--good:#008a17;--bad:#d03b3b;--warn:#b77900}
@media (prefers-color-scheme:dark){:root:not([data-theme="light"]){color-scheme:dark;--bg:#191919;--fg:#efefef;--muted:#9c9c9c;
 --line:#333;--panel:#222;--s1:#338ced;--s2:#e76624;--s3:#00a888;--s4:#9887ef;--neutral:#8a8a8a;--good:#0aac23;--bad:#eb6263;--warn:#d28e05}}
:root[data-theme="dark"]{color-scheme:dark;--bg:#191919;--fg:#efefef;--muted:#9c9c9c;--line:#333;--panel:#222;
 --s1:#338ced;--s2:#e76624;--s3:#00a888;--s4:#9887ef;--neutral:#8a8a8a;--good:#0aac23;--bad:#eb6263;--warn:#d28e05}
body{background:var(--bg);color:var(--fg);font:14px/1.45 system-ui,-apple-system,Segoe UI,sans-serif;margin:0}
main{max-width:1400px;margin:0 auto;padding:16px}
h1{font-size:22px;margin:4px 0} h2{font-size:17px;margin:28px 0 8px;border-bottom:1px solid var(--line);padding-bottom:4px}
h3{font-size:14px;margin:18px 0 6px}
.muted{color:var(--muted)} .small{font-size:12px} .mono{font-family:ui-monospace,Menlo,monospace;font-size:12px;overflow-wrap:anywhere}
.good{color:var(--good);font-weight:600} .bad{color:var(--bad);font-weight:600} .warn{color:var(--warn);font-weight:600}
.banner{border:1px solid var(--line);border-left:6px solid var(--neutral);border-radius:6px;padding:10px 14px;margin:12px 0;background:var(--panel)}
.banner.good{border-left-color:var(--good)} .banner.warn{border-left-color:var(--warn)} .banner.bad{border-left-color:var(--bad)}
.banner b{font-size:16px}
.facts{display:grid;grid-template-columns:max-content minmax(0,1fr);gap:4px 14px;background:var(--panel);padding:10px 12px;border-radius:6px}
.facts .k{color:var(--muted)}
.tw{overflow-x:auto} table{border-collapse:collapse;width:100%;font-size:13px} th,td{border-bottom:1px solid var(--line);padding:5px 8px;text-align:left;vertical-align:top}
th{font-weight:600;color:var(--muted);white-space:nowrap} table.sum td:nth-child(2),table.sum td:nth-child(3){white-space:nowrap}
table.num td:not(:first-child){text-align:right;font-variant-numeric:tabular-nums;white-space:nowrap}
table.check td:first-child{white-space:nowrap}
.chip{display:inline-block;border:1px solid var(--line);border-radius:10px;padding:0 7px;font-size:12px;margin:1px 0}
.chip.hit{border-color:var(--good)} .chip.extra{border-style:dashed} .chip.serious{color:var(--bad)}
.st{white-space:nowrap}
.bar{display:flex;flex-wrap:wrap;gap:8px;align-items:center;margin:8px 0}
select,button{font:inherit;background:var(--panel);color:var(--fg);border:1px solid var(--line);border-radius:5px;padding:4px 8px}
button.on{border-color:var(--s1);color:var(--s1)} a.pick{color:inherit}
.two{display:grid;grid-template-columns:minmax(0,1fr) minmax(0,1fr);gap:16px} @media (max-width:900px){.two{grid-template-columns:minmax(0,1fr)}}
.card{border:1px solid var(--line);border-radius:8px;padding:12px;background:var(--bg)}
#views{display:flex;flex-wrap:wrap;gap:8px} .view{position:relative;border-radius:6px;overflow:hidden;background:#f6f6f4;max-width:100%}
.view .frame{background-repeat:no-repeat} .view span{position:absolute;left:6px;top:4px;font-size:11px;color:#555}
#readout{font-variant-numeric:tabular-nums;min-width:150px} #scrub{flex:1;min-width:160px}
.plotwrap{position:relative} .small{overflow-wrap:anywhere} .cursor{position:absolute;width:0;border-left:1.5px solid var(--fg);opacity:.55;pointer-events:none;display:none}
ul.f{margin:6px 0;padding-left:18px} ul.f li{margin:2px 0}
.step{font-size:12px;color:var(--muted);font-weight:400}
</style>{{plotly}}</head>
<body><main>
<h1>{{title}}</h1><div class="muted">{{headline}}</div>
{{banner}}
<h2>Commands, for the robot</h2>
{{summary}}
<p class="small muted">"for the robot" is the readiness above and "why" its reasons. "on the model": Pinocchio on the
targets alone, as if the joints followed them; "in": what the run found (a solid chip was expected, a dashed one is
extra; red ones are serious). Peaks are of the whole run against the limits; tracking is the largest distance of the
angle from its target during the command, drift its slow part. Click a command to see it below.</p>

<h2 id="motion">One command <span class="step">the picture and the charts move together</span></h2>
<div class="bar"><label>command <select id="cmd"></select></label> <span id="state"></span></div>
<div id="motionbox" class="card">
 <div id="views"></div>
 <div class="bar"><button id="play">▶ play</button>
  <select id="speed" aria-label="playback speed"><option value="0.25">¼×</option><option value="0.5">½×</option><option value="1" selected>1×</option><option value="2">2×</option></select>
  <input id="scrub" type="range" min="0" max="1000" value="0" aria-label="time"><span id="readout"></span></div>
 <div class="small muted">Hover or click a chart to move the picture to that time; play to run the charts' cursor with it.</div>
</div>
<div class="bar"><span id="qbtn"></span><span id="tbtn"></span></div>
<div id="info" class="small"></div>
<div class="plotwrap"><div id="grid"></div></div>
<div class="plotwrap"><div id="extra"></div></div>
<div class="two">
 <div><h3>Risks of this command</h3><div id="checklist"></div></div>
 <div><h3>How the command is made</h3><div id="generator"></div></div>
</div>

<h2>The robot</h2>
<div class="facts">{{card}}</div>
<h3>Joints and actuator</h3>
{{joints}}
{{run}}
<h2>What is checked</h2>
{{checks}}
<p class="small muted">Findings come from the checks on the run (and on the targets alone, before it); a serious one keeps
the command off the robot. Risks are what to watch: they do not fail a command, but each is a way the robot can end up
somewhere else than the command says. Their limits are the spec's <code>checks</code>; the safety monitor's are its
<code>safety</code>.</p>
</main>
<script>
const D = {{data}};
const css = n => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
function unpack(p){ if(!p) return null; const raw=atob(p.b), n=p.n, cols=p.lo.length;
  const bytes=new Uint8Array(raw.length); for(let i=0;i<raw.length;i++) bytes[i]=raw.charCodeAt(i);
  const buf=new Int16Array(bytes.buffer);
  const out=[]; for(let j=0;j<cols;j++){ const a=new Array(n); for(let k=0;k<n;k++){ const v=buf[j*n+k];
    a[k]= v===-32768? null : p.lo[j]+(v+32500)*p.s[j]; } out.push(a);} return p.one? out[0] : out; }
const Q = {angle:"angle (rad)", error:"target − angle (rad)", speed:"speed (rad/s)", torque:"torque (N m)", residual:"Pinocchio − "+D.simulator+" (N m)"};
let cur = {cmd:0, q:"angle", range:null, time:0, playing:false};
const sel = document.getElementById("cmd");
D.commands.forEach((c,i)=>{ const o=document.createElement("option"); o.value=i; o.textContent=c.name; sel.appendChild(o); });
function pick(i){ stop(); cur.cmd=i; sel.value=i; draw(); setTime(get(i).t[0]); }
sel.onchange = ()=>pick(+sel.value);
document.querySelectorAll("a.pick").forEach(a=>a.addEventListener("click",()=>{ const i=D.commands.findIndex(c=>c.name===a.dataset.cmd); if(i>=0) pick(i); }));
const qb=document.getElementById("qbtn");
Object.keys(Q).forEach(k=>{ const b=document.createElement("button"); b.textContent=k; b.dataset.k=k; b.onclick=()=>{cur.q=k; draw();}; qb.appendChild(b); });
const tb=document.getElementById("tbtn");
[["all",null],["command",[0,null]],["first 2 s",[0,2]],["last 2 s",[-2,0]]].forEach(([lab,r])=>{ const b=document.createElement("button");
  b.textContent=lab; b.onclick=()=>{cur.range=r; draw();}; tb.appendChild(b); });
const cache = {};
function get(i){ if(cache[i]) return cache[i]; const c=D.commands[i];
  const g={t:unpack(c.t), target:unpack(c.target), need:unpack(c.need)};
  if(c.sim){ for(const k of ["q","dq","tau_pd","tau","tau_joint","residual","contact","error","slow"]) g[k]=unpack(c.sim[k]); }
  if(c.real) g.real=unpack(c.real);
  return cache[i]=g; }
function esc(s){ return String(s).replace(/[&<>]/g, ch=>({"&":"&amp;","<":"&lt;",">":"&gt;"}[ch])); }
const STATUS={yes:["good","✔ ready for the robot"],care:["warn","▲ can run, with care"],no:["bad","✖ not for the robot"]};

// ---- the picture: frames of media/NAME_VIEW.jpg, chosen by time ----------------------------------------------------
const M = D.media, views=document.getElementById("views");
function entry(){ return M && M.commands[D.commands[cur.cmd].name]; }
function buildViews(){ views.innerHTML=""; const e=entry();
  document.getElementById("motionbox").style.display = M ? "" : "none";
  if(!e){ if(M) views.innerHTML="<span class='muted'>no pictures of this command</span>"; return; }
  for(const v of M.views){ if(!e.sheets[v]) continue; const d=document.createElement("div"); d.className="view";
    const f=document.createElement("div"); f.className="frame"; f.style.width=M.width+"px"; f.style.height=M.height+"px";
    f.style.backgroundImage="url('"+e.sheets[v]+"')"; f.style.backgroundSize=(e.cols*M.width)+"px "+(e.rows*M.height)+"px";
    const l=document.createElement("span"); l.textContent=v.replace("_"," ");
    d.append(f,l); views.appendChild(d); } }
function frameAt(e,t){ let lo=0, hi=e.t.length-1; while(lo<hi){ const m=(lo+hi+1)>>1; if(e.t[m]<=t) lo=m; else hi=m-1; } return lo; }
function phaseAt(t){ const ps=D.commands[cur.cmd].phases||[]; let p=""; for(const [n,t0] of ps){ if(t0<=t+1e-9) p=n; else break; } return p; }
function setTime(t){ const g=get(cur.cmd); const t0=g.t[0], t1=g.t[g.t.length-1]; t=Math.min(Math.max(t,t0),t1); cur.time=t;
  const e=entry();
  if(e){ const k=frameAt(e,t); const x=-(k%e.cols)*M.width, y=-Math.floor(k/e.cols)*M.height;
    views.querySelectorAll(".frame").forEach(f=>f.style.backgroundPosition=x+"px "+y+"px"); }
  document.getElementById("readout").textContent="t = "+t.toFixed(2)+" s · "+phaseAt(t);
  document.getElementById("scrub").value=Math.round(1000*(t-t0)/Math.max(t1-t0,1e-9));
  cursors(); }
document.getElementById("scrub").oninput=ev=>{ const g=get(cur.cmd), t0=g.t[0], t1=g.t[g.t.length-1]; stop(); setTime(t0+(t1-t0)*ev.target.value/1000); };
let last=null;
function frame(now){ if(!cur.playing) return; const g=get(cur.cmd), t1=g.t[g.t.length-1];
  if(last!==null) setTime(cur.time+(now-last)/1000*+document.getElementById("speed").value); last=now;
  if(cur.time>=t1){ stop(); return; } requestAnimationFrame(frame); }
function stop(){ cur.playing=false; last=null; document.getElementById("play").textContent="▶ play"; }
document.getElementById("play").onclick=()=>{ if(cur.playing){ stop(); return; } const g=get(cur.cmd);
  if(cur.time>=g.t[g.t.length-1]-1e-6) cur.time=g.t[0]; cur.playing=true; document.getElementById("play").textContent="⏸ pause"; requestAnimationFrame(frame); };
// the charts' cursor: one line per subplot, placed with plotly's own axes
function cursors(){ for(const id of ["grid","extra"]){ const gd=document.getElementById(id), fl=gd._fullLayout; if(!fl) continue;
  const wrap=gd.parentNode; const lines=wrap._lines||(wrap._lines={});
  for(const key of Object.keys(fl)){ if(!/^xaxis\d*$/.test(key)) continue; const ax=fl[key], ya=fl["yaxis"+key.slice(5)]; if(!ax||!ya||!ax.l2p) continue;
    let d=lines[key]; if(!d){ d=document.createElement("div"); d.className="cursor"; wrap.appendChild(d); lines[key]=d; }
    const px=ax.l2p(cur.time), vis=isFinite(px)&&px>=0&&px<=ax._length;  // fullLayout's range can be stale after autorange
    d.style.display=vis?"block":"none"; d.style.left=(ax._offset+px)+"px"; d.style.top=ya._offset+"px"; d.style.height=ya._length+"px"; } } }
function hook(id){ const gd=document.getElementById(id); if(gd._hooked) return; gd._hooked=true;
  gd.on("plotly_hover",ev=>{ if(!cur.playing&&ev.points&&ev.points.length) setTime(ev.points[0].x); });
  gd.on("plotly_click",ev=>{ if(ev.points&&ev.points.length){ stop(); setTime(ev.points[0].x); } });
  gd.on("plotly_relayout",()=>cursors()); gd.on("plotly_afterplot",()=>cursors()); }

function draw(){
  const c=D.commands[cur.cmd], g=get(cur.cmd), J=D.joints, n=J.length, cols=n>6?3:2, rows=Math.ceil(n/cols);
  [...qb.children].forEach(b=>b.classList.toggle("on", b.dataset.k===cur.q));
  const fg=css("--fg"), muted=css("--muted"), line=css("--line"), bg=css("--bg");
  const C={sim:css("--s1"), target:css("--s2"), real:css("--s3"), joint:css("--s3"), need:css("--s4"), lim:css("--neutral"), bad:css("--bad"), warn:css("--warn")};
  const tr=[], shapes=[], ann=[];
  const t=g.t, T=t[t.length-1];
  let xr=null; if(cur.range){ const [a,b]=cur.range; xr = a<0? [T+a, T] : [a, b===null? (c.window? c.window[1] : T) : b]; }
  const first=new Set();
  const add=(j,y,name,color,dash,width)=>{ if(!y) return; tr.push({x:t,y:y,type:"scattergl",mode:"lines",name:name,legendgroup:name,
      showlegend:!first.has(name), line:{color:color,dash:dash||"solid",width:width||1.5}, xaxis:"x"+(j?j+1:""), yaxis:"y"+(j?j+1:""),
      hovertemplate:name+" %{y:.3f}<extra>"+J[j]+"</extra>"}); first.add(name); };
  const hline=(j,y,color,dash)=>{ if(y===null||!isFinite(y)) return; shapes.push({type:"line",xref:"x"+(j?j+1:"")+" domain",x0:0,x1:1,yref:"y"+(j?j+1:""),y0:y,y1:y,line:{color:color,width:1,dash:dash||"dot"}}); };
  for(let j=0;j<n;j++){
    const xa="x"+(j?j+1:""), ya="y"+(j?j+1:"");
    if(c.window) shapes.push({type:"rect",xref:xa,x0:c.window[0],x1:c.window[1],yref:ya+" domain",y0:0,y1:1,fillcolor:C.sim,opacity:0.05,line:{width:0},layer:"below"});
    if(cur.q==="angle"){
      add(j,g.target[j],"target",C.target,"dash",1.2); if(g.q) add(j,g.q[j],"simulated",C.sim); if(g.real) add(j,g.real[j],"real robot",C.real);
      if(!D.placeholder[j]){ hline(j,D.lower[j],C.lim); hline(j,D.upper[j],C.lim); }
      if(D.env.lo) shapes.push({type:"rect",xref:xa+" domain",x0:0,x1:1,yref:ya,y0:D.env.lo[j],y1:D.env.hi[j],fillcolor:muted,opacity:0.08,line:{width:0}});
    } else if(cur.q==="error"){
      if(g.error) add(j,g.error[j],"target − angle",C.sim,"solid",1.2);
      if(g.slow) add(j,g.slow[j],"its slow part (drift)",C.bad,"solid",1.8);
      if(g.real) add(j,g.target[j].map((v,k)=>g.real[j][k]===null?null:v-g.real[j][k]),"target − real",C.real);
      hline(j,D.tracking_error,C.lim,"dot"); hline(j,-D.tracking_error,C.lim,"dot");
      hline(j,D.drift,C.warn,"dash"); hline(j,-D.drift,C.warn,"dash");
    } else if(cur.q==="speed"){
      if(g.dq) add(j,g.dq[j],"simulated",C.sim);
      if(c.sim){ hline(j,c.sim.speed_limit[j],C.lim); hline(j,-c.sim.speed_limit[j],C.lim); }
    } else if(cur.q==="torque"){
      add(j,g.need[j],"needed to follow (Pinocchio)",C.need,"dot",1.2);
      if(g.tau_pd){ add(j,g.tau_pd[j],"PD asked",C.target,"solid",1.2); add(j,g.tau[j],"motor gave",C.sim); add(j,g.tau_joint[j],"joint side",C.joint,"solid",1); }
      hline(j,D.effort[j],C.lim); hline(j,-D.effort[j],C.lim);
    } else if(cur.q==="residual"){
      if(g.residual) add(j,g.residual[j],"residual",C.sim);
    }
  }
  const fs=(c.sim_findings||[]); fs.forEach(f=>{ if(f.t===null||f.t===undefined) return; const j=J.indexOf(f.joint); const ax=j<0?0:j;
    const col=f.level==="caution"?C.warn:C.bad;
    shapes.push({type:"line",xref:"x"+(ax?ax+1:""),x0:f.t,x1:f.t,yref:"y"+(ax?ax+1:"")+" domain",y0:0,y1:1,line:{color:col,width:1}});
    ann.push({xref:"x"+(ax?ax+1:""),yref:"y"+(ax?ax+1:"")+" domain",x:f.t,y:1,text:f.kind,showarrow:false,font:{size:10,color:col},xanchor:"left",yanchor:"top"}); });
  for(let j=0;j<n;j++) ann.push({xref:"x"+(j?j+1:"")+" domain",yref:"y"+(j?j+1:"")+" domain",x:0,y:1.0,text:"<b>"+J[j]+"</b>",showarrow:false,xanchor:"left",yanchor:"bottom",font:{size:11,color:fg}});
  const lay={grid:{rows:rows,columns:cols,pattern:"independent",ygap:0.32,xgap:0.06},height:Math.max(420,rows*200+90),margin:{l:50,r:10,t:60,b:30},
    paper_bgcolor:bg,plot_bgcolor:bg,font:{color:fg,size:11},legend:{orientation:"h",y:1,yanchor:"top",yref:"container",x:0},shapes:shapes,annotations:ann,hovermode:"x unified"};
  for(let j=0;j<n;j++){ const s=j?j+1:""; lay["xaxis"+s]={gridcolor:line,zerolinecolor:line,matches:j?"x":undefined,range:xr||undefined,showticklabels:j>=n-cols};
    lay["yaxis"+s]={gridcolor:line,zerolinecolor:line,title:{text:j%cols===0?Q[cur.q]:"",font:{size:10}}};
    if(cur.q==="torque"){ let m=D.effort[j]; if(g.tau_pd) for(const v of g.tau_pd[j]) if(v!==null&&Math.abs(v)>m) m=Math.abs(v);
      lay["yaxis"+s].range=[-1.15*m,1.15*m]; } }
  Plotly.react("grid",tr,lay,{responsive:true,displaylogo:false}).then(()=>{ hook("grid"); cursors(); });
  const t2=[]; const l2={grid:{rows:1,columns:2,pattern:"independent",xgap:0.08},height:320,margin:{l:55,r:10,t:70,b:40},paper_bgcolor:bg,plot_bgcolor:bg,
    font:{color:fg,size:11},legend:{orientation:"h",y:1,yanchor:"top",yref:"container",x:0},shapes:[],annotations:[
     {xref:"x domain",yref:"y domain",x:0,y:1.02,yanchor:"bottom",text:"<b>closest approach of the robot's own shapes (mm), Pinocchio + Coal</b>",showarrow:false,xanchor:"left"},
     {xref:"x2 domain",yref:"y2 domain",x:0,y:1.02,yanchor:"bottom",text:"<b>largest self-contact force (N), "+D.simulator+"</b>",showarrow:false,xanchor:"left"}],
    xaxis:{gridcolor:line,zerolinecolor:line,range:xr||undefined,title:{text:"time (s)"}},yaxis:{gridcolor:line,zerolinecolor:line},
    xaxis2:{gridcolor:line,zerolinecolor:line,matches:"x",title:{text:"time (s)"}},yaxis2:{gridcolor:line,zerolinecolor:line},hovermode:"x unified"};
  if(c.pre_clear) t2.push({x:c.pre_clear.t,y:c.pre_clear.d,text:c.pre_clear.pair,type:"scattergl",mode:"lines",name:"along the targets",line:{color:C.target,dash:"dash",width:1.2},hovertemplate:"%{y:.1f} mm %{text}<extra></extra>"});
  if(c.sim&&c.sim.clear) t2.push({x:c.sim.clear.t,y:c.sim.clear.d,text:c.sim.clear.pair,type:"scattergl",mode:"lines",name:"along the simulated angles",line:{color:C.sim,width:1.5},hovertemplate:"%{y:.1f} mm %{text}<extra></extra>"});
  l2.shapes.push({type:"line",xref:"x domain",x0:0,x1:1,yref:"y",y0:D.clearance_warn,y1:D.clearance_warn,line:{color:C.lim,dash:"dot",width:1}});
  l2.shapes.push({type:"line",xref:"x domain",x0:0,x1:1,yref:"y",y0:0,y1:0,line:{color:C.bad,width:1}});
  if(g.contact) t2.push({x:t,y:g.contact,type:"scattergl",mode:"lines",name:"contact force",xaxis:"x2",yaxis:"y2",line:{color:C.sim,width:1.5},hovertemplate:"%{y:.1f} N<extra></extra>"});
  l2.shapes.push({type:"line",xref:"x2 domain",x0:0,x1:1,yref:"y2",y0:D.contact_force,y1:D.contact_force,line:{color:C.lim,dash:"dot",width:1}});
  Plotly.react("extra",t2,l2,{responsive:true,displaylogo:false}).then(()=>{ hook("extra"); cursors(); });
  const li=(arr)=>arr.map(f=>{ const has=f.t!==null&&f.t!==undefined;
    return "<li><b>"+esc(f.kind)+"</b>"+(has?" at <a href='#motion' class='at' data-t='"+f.t+"'>"+f.t.toFixed(3)+" s</a>":"")+": "+esc(f.text)+"</li>"; }).join("");
  // a long list is folded, so the picture and the charts stay near each other
  const list=(arr)=>{ if(!arr.length) return "<span class='muted'>nothing</span>"; const kinds={}; for(const f of arr) kinds[f.kind]=(kinds[f.kind]||0)+1;
    const sum=arr.length+" ("+Object.entries(kinds).map(([k,n])=>n+" "+k).join(", ")+")";
    return arr.length<=3 ? "<ul class='f'>"+li(arr)+"</ul>" : "<details><summary>"+esc(sum)+"</summary><ul class='f'>"+li(arr)+"</ul></details>"; };
  let h="<b>"+esc(c.name)+"</b> "+esc(c.note||"")+(c.error?" <span class='bad'>"+esc(c.error)+"</span>":"");
  h+="<div>On the model (Pinocchio on the targets): "+list(c.findings)+"</div>";
  if(c.sim) h+="<div>In the run: "+list(fs)+
     ((c.warnings||[]).length?"<div class='muted'>"+c.warnings.map(esc).join("; ")+"</div>":"")+"</div>";
  if(c.contacts&&c.contacts.length) h+="<div class='muted'>"+D.simulator+" contacts: "+c.contacts.map(x=>esc(x.bodies.join(" / "))+" "+x.force.toFixed(0)+" N").join("; ")+"</div>";
  h+="<div class='muted'>Grey dotted: limits (real joint stops, effort, speed, the tracking limit); orange dashed: the drift limit; the shaded band in the angles: the reference's recorded range; the tinted span: the command itself (before it the way from the start pose and the hold, after it the stop and the finish).</div>";
  const info=document.getElementById("info"); info.innerHTML=h;
  info.querySelectorAll("a.at").forEach(a=>a.onclick=()=>{ stop(); setTime(+a.dataset.t); });
  const [cls,txt]=STATUS[c.readiness.status]; document.getElementById("state").innerHTML="<span class='"+cls+"'>"+txt+"</span>"+(c.readiness.control?" <span class='chip'>positive control</span>":"");
  document.getElementById("checklist").innerHTML=c.checklist; document.getElementById("generator").innerHTML=c.generator;
  buildViews(); setTime(cur.time);
}
window.addEventListener("resize",()=>setTimeout(cursors,200));
draw(); setTime(get(0).t[0]);
</script></body></html>
"""
