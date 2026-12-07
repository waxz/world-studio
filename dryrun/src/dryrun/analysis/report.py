"""Step 7, the report: one HTML file with the model, the actuator, every command's checks and charts (plotly,
included in the file so it opens offline; --cdn loads it from the web instead).

Charts: per joint, the angle (target, simulated, the real robot where the command replays the reference), the speed,
the torque (what the PD asked, what the motor gave, the joint-side torque a sensor would read, what following the
target exactly needs by Pinocchio), the Pinocchio - simulator residual; and per command the closest approach of the
robot's own shapes (Pinocchio + Coal) and the largest self-contact force (the simulator). Each finding is marked at its time.
Arrays are stored as int16 with a scale per joint (about 1e-4 of their range).
"""

from __future__ import annotations

import base64
import html
import json
from pathlib import Path

import numpy as np

from dryrun.analysis.analyze import describe_start

MAX_POINTS = 4000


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


def _payload(dr) -> dict:
    model, act = dr.model, dr.act
    ref = dr.reference
    cmds = []
    for o in dr.outcomes:
        c = o.cmd
        n = len(c.t)
        stride = int(np.ceil(n / MAX_POINTS))
        sl = slice(None, None, stride)
        item = {"name": c.name, "note": c.note, "expect": c.expect, "stride": stride, "dt": dr.spec.dt,
                "t": _pack(c.t[sl]), "target": _pack((c.targets - dr.enc_offset)[sl]),
                "need": _pack(o.pre["need"][sl]), "pre_clear": None, "sim": None, "findings": o.pre["findings"],
                "error": o.error}
        pc = o.pre["clearance"]
        if len(pc["min"]):
            item["pre_clear"] = {"t": c.t[pc["index"]].round(4).tolist(), "d": (pc["min"] * 1e3).round(2).tolist(),
                                 "pair": [f"{model.body_of(pc['pairs'][k][0])} / {model.body_of(pc['pairs'][k][1])}"
                                          for k in pc["pair"]]}
        if o.sim is not None:
            sim, chk = o.sim, o.checks
            from dryrun.analysis.checks import joint_side

            item["sim"] = {"q": _pack(sim["q_sim"][sl]), "dq": _pack(sim["dq"][sl]), "tau_pd": _pack(sim["tau_pd"][sl]),
                           "tau": _pack(sim["tau"][sl]), "tau_joint": _pack(joint_side(sim, act)[sl]),
                           "residual": _pack(chk["cross"]["residual"][sl]), "contact": _pack(sim["contact"][sl]),
                           "speed_limit": np.asarray(chk["speed_limit"]).tolist()}
            sc = chk["clearance"]
            if len(sc["min"]):
                item["sim"]["clear"] = {"t": c.t[sc["index"]].round(4).tolist(), "d": (sc["min"] * 1e3).round(2).tolist(),
                                        "pair": [f"{model.body_of(sc['pairs'][k][0])} / {model.body_of(sc['pairs'][k][1])}"
                                                 for k in sc["pair"]]}
            item["sim_findings"] = chk["findings"]
            item["warnings"] = chk["warnings"]
            item["verdict"] = chk["verdict"]
            item["found"] = chk["found"]
            item["contacts"] = sim["contacts"][:20]
            item["residual_rms"] = chk["cross"]["rms"].tolist()
            item["torque_rms"] = chk["cross"]["rms_torque"].tolist()
            item["sim_info"] = {k: v for k, v in sim["info"].items() if k not in ("body_names", "range")}
            # the real robot's angles where the command replays the reference's targets, or says it reproduces them
            # (compare_reference: true), when it is as long as the recording
            replays = c.spec.get("kind") == "replay" and dr.spec.reference is not None and \
                Path(dr.spec.path(c.spec.get("file", ""))) == dr.spec.path(dr.spec.reference.file)
            if ref and ref.get("q") is not None and (replays or c.spec.get("compare_reference")) and \
                    len(ref["q"]) == (int(np.sum(o.sim["phase"] == 4)) if o.sim and "phase" in o.sim else n - c.n_pre):
                real = np.full((n, len(model.names)), np.nan)
                real[c.n_pre:c.n_pre + len(ref["q"])] = ref["q"]
                item["real"] = _pack((real + dr.shift)[sl])
        cmds.append(item)
    env = {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in (getattr(dr, "env", {}) or {}).items()}
    if "lo" in env:  # in the simulated angle's frame, like every angle on the charts
        env["lo"] = (np.asarray(env["lo"]) + dr.shift).tolist()
        env["hi"] = (np.asarray(env["hi"]) + dr.shift).tolist()
    return {"simulator": {"mujoco": "MuJoCo", "isaac": "Isaac Sim"}[dr.spec.simulator], "joints": model.names, "lower": model.lower.tolist(), "upper": model.upper.tolist(),
            "placeholder": [j.placeholder for j in model.joints], "effort": act["effort_limit"].tolist(),
            "stop_margin": dr.spec.checks.stop_margin, "clearance_warn": dr.spec.checks.clearance_warn * 1e3,
            "contact_force": dr.spec.checks.contact_force, "env": env, "commands": cmds}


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
        cls = "chip" + ("" if expect is None else (" hit" if k in expect else " extra"))
        out.append(f'<span class="{cls}">{html.escape(k)}</span>')
    return " ".join(out)


def _verdict(o) -> str:
    if o.error:
        return '<span class="bad">✖ error</span>'
    v = o.checks["verdict"] if o.checks else None
    if v is None:
        return '<span class="muted">no expectation</span>'
    if v["pass"]:
        return '<span class="good">✔ as expected</span>'
    what = f"missed {', '.join(v['missed'])}" if v["missed"] else f"found {', '.join(v['extra'])}"
    return f'<span class="bad">✖ {html.escape(what)}</span>'


def _run_table(dr) -> str:
    """The run loop per command: time in each phase, what happened, the safety monitor, the timing on the robot."""
    rows = []
    hardware = getattr(dr, "on", "simulator") == "hardware"
    for o in dr.outcomes:
        if not o.sim or "phase" not in o.sim:
            continue
        ph = o.sim["phase"]
        names = o.sim.get("phases") or ["approach", "hold", "settle", "ready", "record", "finish", "aborted"]
        spent = ", ".join(f"{n} {np.sum(ph == i) * dr.spec.dt:.2f} s" for i, n in enumerate(names) if np.any(ph == i))
        ev = "; ".join(html.escape(e["text"]) for e in o.sim.get("events", []) if e.get("text")) or "–"
        trips = o.sim.get("trips") or []
        tr = "<br>".join(html.escape(f"{t['phase']} step {t['step']}: {t['text']}") for t in trips[:6]) or "none"
        if trips and len(trips) > 6:
            tr += f"<br>… {len(trips) - 6} more"
        tm = o.sim.get("timing") or {}
        timing = (f"period {tm['period_mean_ms']:.2f} ms (p99 {tm['period_p99_ms']:.2f}, max {tm['period_max_ms']:.2f}); "
                  f"{tm['late_ticks']} late ticks" if "period_mean_ms" in tm else "–")
        track = f"{np.max(tm['tracking_max']):.3f} rad max, {np.max(tm['tracking_rms']):.3f} rms" if "tracking_max" in tm else "–"
        rows.append([f"<b>{html.escape(o.cmd.name)}</b>", html.escape(o.cmd.mode), spent, ev,
                     ("<b>stopped</b>: " if o.sim.get("abort") else ("" if hardware else "would stop: ") if trips else "") + tr,
                     timing, track])
    if not rows:
        return ""
    return "<h3>Run</h3>" + _table(["command", "mode", "phases", "events", "safety monitor", "loop timing",
                                    "tracking error (record)"], rows, "sum")


def write(dr, path: Path, cdn: bool = False) -> Path:
    s, m, a, summ = dr.spec, dr.model, dr.act, dr.summary
    info = next((o.sim["info"] for o in dr.outcomes if o.sim), {})
    on = getattr(dr, "on", "simulator")
    simname = "the robot" if on == "hardware" else {"mujoco": "MuJoCo", "isaac": "Isaac Sim"}[s.simulator]
    if on == "hardware":
        hw = s.hardware
        engine = (f"the real robot, driver {hw.driver}" + (f" {hw.host}:{hw.port}" if hw.driver != "python" else f" {hw.module}:{hw.cls}")
                  + f"; measured torque {'yes' if info.get('measured_torque') else 'no (the PD torque from the commands instead)'}")
        coll = ""
    elif s.simulator == "isaac":
        engine = (f"Isaac Sim {info.get('isaacsim', '')}, PhysX TGS, articulation solver iterations "
                  f"{info.get('solver_iterations')}, self-collisions {'on' if info.get('self_collisions') else 'off'}")
        coll = (f"; PhysX: {info.get('filtered_pairs', 0)} link pairs filtered (the pairs skipped above)"
                + (f"; links without &lt;inertial&gt; given 1 g: {', '.join(info.get('massless_links', []))}"
                   if info.get("massless_links") else "")
                + (f"; joints from a shapeless link moved onto its body: {', '.join(info.get('rejoined_joints', []))}"
                   if info.get("rejoined_joints") else "")) if info else ""
    else:
        engine = f"MuJoCo {info.get('mujoco', '')}, integrator {info.get('integrator', '–')}"
        coll = (f"; MuJoCo: {info.get('collision_geoms')} geoms, parent-child pairs filtered, "
                f"{len(info.get('start_pairs', []))} pairs touching at the start excluded") if info else ""
    verdicts = [o for o in dr.outcomes if o.checks and o.checks["verdict"] is not None]
    passed = sum(1 for o in verdicts if o.checks["verdict"]["pass"])
    # ---- summary
    rows = []
    for o in dr.outcomes:
        c = o.cmd
        res = o.checks["cross"] if o.checks else None
        rows.append([f"<b>{html.escape(c.name)}</b><div class='muted small'>{html.escape(c.note)}</div>",
                     f"{(c.t[-1] + s.dt):.2f} s",
                     _chips(c.expect), _chips(sorted({f['kind'] for f in o.pre['findings']})),
                     _chips(o.checks["found"] if o.checks else None, c.expect),
                     _verdict(o),
                     _f(float(np.nanmax(res["rms"])), 4) if res else "–"])
    summary = _table(["command", "length", "must find", "step 3: Pinocchio on the targets", "step 6: simulation",
                      "verdict", f"Pinocchio − {simname}, N m rms (worst joint)"], rows, "sum")
    summary += _run_table(dr)
    # ---- joints: model + actuator + start
    jr = []
    for i, j in enumerate(summ["joints"]):
        lim = (f"{_f(j['lower'])} … {_f(j['upper'])}" + (' <span class="chip extra">placeholder</span>' if j["placeholder"] else ""))
        jr.append([f"<b>{j['name']}</b>", lim, _f(j["effort"], 0), _f(j["velocity"], 1), _f(float(a["effort_limit"][i]), 0),
                   _f(float(a["saturation"][i]), 0), _f(float(a["velocity_limit"][i]), 1), _f(float(a["kp"][i]), 1),
                   _f(float(a["kd"][i]), 2), _f(float(a["armature"][i]), 4), _f(float(a["damping"][i]), 3),
                   _f(float(a["friction"][i]), 4), _f(float(a["encoder_bias"][i]), 4), _f(float(dr.q0[i]), 3),
                   _f(j["gravity_at_start"], 2), _f(j["inertia_at_start"], 3)])
    joints = _table(["joint", "URDF limits, rad", "URDF effort", "URDF speed", "effort limit", "stall torque",
                     "no-load speed", "kp", "kd", "armature", "damping", "friction", "encoder bias", "start, rad",
                     "gravity torque at start", "inertia at start, kg m²"], jr, "num")
    mass_mj = info.get("mass")
    facts = [
        ("Robot", f"{html.escape(Path(summ['source']).name)} <span class='muted small'>{html.escape(summ['source'])}</span>"),
        ("Mass", f"{summ['mass']:.3f} kg (Pinocchio)" + (f", {mass_mj:.3f} kg in {simname}" if mass_mj else "")),
        ("Base", f"fixed {s.robot.base_height:g} m above {'the ground' if s.robot.ground else 'nothing (no ground)'}; root link {html.escape(summ['root'])}"),
        ("Simulation", f"{engine}, dt {s.dt * 1e3:g} ms, gravity {s.gravity}"),
        ("Actuator", f"{html.escape(a['name'])}: " + (
            f"explicit (Isaac Lab's DCMotor / PACE's PaceDCMotor): PD on the encoder angle, DC-motor torque-speed line, "
            f"torque delay {a['delay_steps']} steps ({a['delay_steps'] * s.dt * 1e3:g} ms)" if a["kind"] == "pd_dc_motor" else
            "implicit (Isaac Lab's ImplicitActuator): the simulator's joint drive, kp and kd, max force the effort limit")
            + f", bias convention {a['bias_convention']}"),
        ("Start", describe_start(s.initial) + ("; some commands set their own" if any(c.initial for c in s.commands) else "")),
        ("Collision", f"{summ['collision_shapes']} shapes, {summ['collision_pairs']} pairs checked by Pinocchio + Coal "
                      f"({len(summ['pairs_skipped'])} skipped: same body or joined by a joint"
                      + (f", {len(dr.start_overlaps)} overlap in the start pose" if dr.start_overlaps else "") + ")"
                      + coll),
    ]
    if s.reference is not None:
        env = dr.env
        facts.append(("Reference", f"{html.escape(str(s.reference.file))}: recorded range ±{s.reference.angle_margin} rad; "
                                   f"speed limit {s.reference.speed_factor}× the replay's peak; torque-limit time in "
                                   f"{s.reference.torque_window:g} s windows up to the replay's"
                                   + (f" (max {np.max(env['sat']):.3f} s)" if "sat" in env else "")))
    for w in summ["warnings"]:
        facts.append(("Warning", html.escape(w)))
    facts_html = "".join(f"<div class='k'>{k}</div><div>{v}</div>" for k, v in facts)

    plotly = ('<script src="https://cdn.plot.ly/plotly-2.35.2.min.js"></script>' if cdn else
              f"<script>{_plotly_js()}</script>")
    data = json.dumps(_payload(dr), separators=(",", ":"), default=float)
    title = html.escape(f"Dry-run {s.name} · {simname}")
    page = TEMPLATE.replace("{{title}}", title).replace("{{plotly}}", plotly).replace("{{data}}", data) \
        .replace("{{summary}}", summary).replace("{{joints}}", joints).replace("{{facts}}", facts_html) \
        .replace("{{headline}}", (f"{passed} of {len(verdicts)} commands as expected" if verdicts else "no expectations given")
                 + f" · {len(dr.outcomes)} commands · {summ['mass']:.2f} kg · {len(m.names)} joints")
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
.muted{color:var(--muted)} .small{font-size:12px} .good{color:var(--good);font-weight:600} .bad{color:var(--bad);font-weight:600}
.facts{display:grid;grid-template-columns:max-content 1fr;gap:4px 14px;background:var(--panel);padding:10px 12px;border-radius:6px}
.facts .k{color:var(--muted)}
.tw{overflow-x:auto} table{border-collapse:collapse;width:100%;font-size:13px} th,td{border-bottom:1px solid var(--line);padding:5px 8px;text-align:left;vertical-align:top}
th{font-weight:600;color:var(--muted);white-space:nowrap} table.sum td:nth-child(2),table.sum td:nth-child(6){white-space:nowrap} table.num td:not(:first-child){text-align:right;font-variant-numeric:tabular-nums;white-space:nowrap}
.chip{display:inline-block;border:1px solid var(--line);border-radius:10px;padding:0 7px;font-size:12px;margin:1px 0}
.chip.hit{border-color:var(--good)} .chip.extra{border-style:dashed}
.bar{display:flex;flex-wrap:wrap;gap:8px;align-items:center;margin:8px 0}
select,button{font:inherit;background:var(--panel);color:var(--fg);border:1px solid var(--line);border-radius:5px;padding:4px 8px}
button.on{border-color:var(--s1);color:var(--s1)}
#grid{height:820px} #extra{height:300px}
ul.f{margin:6px 0;padding-left:18px} ul.f li{margin:2px 0}
.step{font-size:12px;color:var(--muted);font-weight:400}
</style>{{plotly}}</head>
<body><main>
<h1>{{title}}</h1><div class="muted">{{headline}}</div>
<h2>Commands <span class="step">steps 2, 3 and 6</span></h2>
{{summary}}
<p class="small muted">"must find": the problems a command was made to cause (a positive control) or nothing (it must pass); a
solid chip was expected, a dashed one is an extra finding. Step 3 checks the targets on the model alone (as if the joints
followed them exactly); step 6 is what happened in the simulation. The last column is the cross-check of the simulator
against Pinocchio's inverse dynamics on the simulated motion: 0 when both read the same masses and axes, in MuJoCo with
the explicit actuator. PhysX does not report the torques of joint friction and of the stops, so in Isaac Sim they stay in
it (about the friction, and the whole stop torque where a joint is held at its stop); an implicit drive's torque is
an estimate (Isaac Lab's), so its residual is larger too.</p>
<h2>Robot, actuator, start <span class="step">steps 1, 4 and 5</span></h2>
<div class="facts">{{facts}}</div>
{{joints}}
<h2>Charts <span class="step">step 7</span></h2>
<div class="bar"><label>command <select id="cmd"></select></label>
<span id="qbtn"></span>
<span id="tbtn"></span></div>
<div id="info" class="small"></div>
<div id="grid"></div>
<div id="extra"></div>
</main>
<script>
const D = {{data}};
const css = n => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
function unpack(p){ if(!p) return null; const raw=atob(p.b), n=p.n, cols=p.lo.length;
  const buf=new Int16Array(new Uint8Array([...raw].map(c=>c.charCodeAt(0))).buffer);
  const out=[]; for(let j=0;j<cols;j++){ const a=new Array(n); for(let k=0;k<n;k++){ const v=buf[j*n+k];
    a[k]= v===-32768? null : p.lo[j]+(v+32500)*p.s[j]; } out.push(a);} return p.one? out[0] : out; }
const Q = {angle:"angle (rad)", error:"target − angle (rad)", speed:"speed (rad/s)", torque:"torque (N m)", residual:"Pinocchio − "+D.simulator+" (N m)"};
let cur = {cmd:0, q:"angle", range:null};
const sel = document.getElementById("cmd");
D.commands.forEach((c,i)=>{ const o=document.createElement("option"); o.value=i; o.textContent=c.name; sel.appendChild(o); });
sel.onchange = ()=>{ cur.cmd=+sel.value; draw(); };
const qb=document.getElementById("qbtn");
Object.keys(Q).forEach(k=>{ const b=document.createElement("button"); b.textContent=k; b.dataset.k=k; b.onclick=()=>{cur.q=k; draw();}; qb.appendChild(b); });
const tb=document.getElementById("tbtn");
[["all",null],["command",[0,null]],["first 2 s",[0,2]],["last 2 s",[-2,0]]].forEach(([lab,r])=>{ const b=document.createElement("button");
  b.textContent=lab; b.onclick=()=>{cur.range=r; draw();}; tb.appendChild(b); });
const cache = {};
function get(i){ if(cache[i]) return cache[i]; const c=D.commands[i];
  const g={t:unpack(c.t), target:unpack(c.target), need:unpack(c.need)};
  if(c.sim){ for(const k of ["q","dq","tau_pd","tau","tau_joint","residual","contact"]) g[k]=unpack(c.sim[k]); }
  if(c.real) g.real=unpack(c.real);
  return cache[i]=g; }
function esc(s){ return String(s).replace(/[&<>]/g, ch=>({"&":"&amp;","<":"&lt;",">":"&gt;"}[ch])); }
function draw(){
  const c=D.commands[cur.cmd], g=get(cur.cmd), J=D.joints, n=J.length, cols=n>6?3:2, rows=Math.ceil(n/cols);
  [...qb.children].forEach(b=>b.classList.toggle("on", b.dataset.k===cur.q));
  const fg=css("--fg"), muted=css("--muted"), line=css("--line"), bg=css("--bg");
  const C={sim:css("--s1"), target:css("--s2"), real:css("--s3"), joint:css("--s3"), need:css("--s4"), lim:css("--neutral"), bad:css("--bad")};
  const tr=[], shapes=[], ann=[];
  const t=g.t, T=t[t.length-1];
  let xr=null; if(cur.range){ const [a,b]=cur.range; xr = a<0? [T+a, T] : [a, b===null? T : b]; }
  const first=new Set();
  const add=(j,y,name,color,dash,width,legend)=>{ if(!y) return; tr.push({x:t,y:y,type:"scattergl",mode:"lines",name:name,legendgroup:name,
      showlegend:!first.has(name), line:{color:color,dash:dash||"solid",width:width||1.5}, xaxis:"x"+(j?j+1:""), yaxis:"y"+(j?j+1:""),
      hovertemplate:name+" %{y:.3f}<extra>"+J[j]+"</extra>"}); first.add(name); };
  const hline=(j,y,color,dash)=>{ if(y===null||!isFinite(y)) return; shapes.push({type:"line",xref:"x"+(j?j+1:"")+" domain",x0:0,x1:1,yref:"y"+(j?j+1:""),y0:y,y1:y,line:{color:color,width:1,dash:dash||"dot"}}); };
  for(let j=0;j<n;j++){
    if(cur.q==="angle"){
      add(j,g.target[j],"target",C.target,"dash",1.2); if(g.q) add(j,g.q[j],"simulated",C.sim); if(g.real) add(j,g.real[j],"real robot",C.real);
      if(!D.placeholder[j]){ hline(j,D.lower[j],C.lim); hline(j,D.upper[j],C.lim); }
      if(D.env.lo){ shapes.push({type:"rect",xref:"x"+(j?j+1:"")+" domain",x0:0,x1:1,yref:"y"+(j?j+1:""),y0:D.env.lo[j],y1:D.env.hi[j],fillcolor:muted,opacity:0.08,line:{width:0}}); }
    } else if(cur.q==="error"){
      if(g.q) add(j,g.target[j].map((v,k)=>g.q[j][k]===null?null:v-g.q[j][k]),"target − simulated",C.sim);
      if(g.real) add(j,g.target[j].map((v,k)=>g.real[j][k]===null?null:v-g.real[j][k]),"target − real",C.real);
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
  // findings: a marker on the joint's chart at the time
  const fs=(c.sim_findings||[]); fs.forEach(f=>{ if(f.t===null) return; const j=J.indexOf(f.joint); const ax=j<0?0:j;
    shapes.push({type:"line",xref:"x"+(ax?ax+1:""),x0:f.t,x1:f.t,yref:"y"+(ax?ax+1:"")+" domain",y0:0,y1:1,line:{color:C.bad,width:1}});
    ann.push({xref:"x"+(ax?ax+1:""),yref:"y"+(ax?ax+1:"")+" domain",x:f.t,y:1,text:f.kind,showarrow:false,font:{size:10,color:C.bad},xanchor:"left",yanchor:"top"}); });
  for(let j=0;j<n;j++) ann.push({xref:"x"+(j?j+1:"")+" domain",yref:"y"+(j?j+1:"")+" domain",x:0,y:1.0,text:"<b>"+J[j]+"</b>",showarrow:false,xanchor:"left",yanchor:"bottom",font:{size:11,color:fg}});
  const lay={grid:{rows:rows,columns:cols,pattern:"independent",ygap:0.32,xgap:0.06},height:Math.max(420,rows*200+90),margin:{l:50,r:10,t:60,b:30},
    paper_bgcolor:bg,plot_bgcolor:bg,font:{color:fg,size:11},legend:{orientation:"h",y:1,yanchor:"top",yref:"container",x:0},shapes:shapes,annotations:ann,hovermode:"x unified"};
  for(let j=0;j<n;j++){ const s=j?j+1:""; lay["xaxis"+s]={gridcolor:line,zerolinecolor:line,matches:j?"x":undefined,range:xr||undefined,showticklabels:j>=n-cols};
    lay["yaxis"+s]={gridcolor:line,zerolinecolor:line,title:{text:j%cols===0?Q[cur.q]:"",font:{size:10}}};
    // torque: the scale of what the motor can give; what following the target exactly would need may go off it
    if(cur.q==="torque"){ let m=D.effort[j]; if(g.tau_pd) for(const v of g.tau_pd[j]) if(v!==null&&Math.abs(v)>m) m=Math.abs(v);
      lay["yaxis"+s].range=[-1.15*m,1.15*m]; } }
  document.getElementById("grid").style.height=lay.height+"px";
  Plotly.react("grid",tr,lay,{responsive:true,displaylogo:false});
  // clearance and contact force
  const t2=[]; const l2={grid:{rows:1,columns:2,pattern:"independent",xgap:0.08},height:320,margin:{l:55,r:10,t:70,b:40},paper_bgcolor:bg,plot_bgcolor:bg,
    font:{color:fg,size:11},legend:{orientation:"h",y:1,yanchor:"top",yref:"container",x:0},shapes:[],annotations:[
     {xref:"x domain",yref:"y domain",x:0,y:1.02,yanchor:"bottom",text:"<b>closest approach of the robot's own shapes (mm), Pinocchio + Coal</b>",showarrow:false,xanchor:"left"},
     {xref:"x2 domain",yref:"y2 domain",x:0,y:1.02,yanchor:"bottom",text:"<b>largest self-contact force (N), "+D.simulator+"</b>",showarrow:false,xanchor:"left"}],
    xaxis:{gridcolor:line,zerolinecolor:line,range:xr||undefined,title:{text:"time (s)"}},yaxis:{gridcolor:line,zerolinecolor:line},
    xaxis2:{gridcolor:line,zerolinecolor:line,matches:"x",title:{text:"time (s)"}},yaxis2:{gridcolor:line,zerolinecolor:line}};
  if(c.pre_clear) t2.push({x:c.pre_clear.t,y:c.pre_clear.d,text:c.pre_clear.pair,type:"scattergl",mode:"lines",name:"along the targets",line:{color:C.target,dash:"dash",width:1.2},hovertemplate:"%{y:.1f} mm %{text}<extra></extra>"});
  if(c.sim&&c.sim.clear) t2.push({x:c.sim.clear.t,y:c.sim.clear.d,text:c.sim.clear.pair,type:"scattergl",mode:"lines",name:"along the simulated angles",line:{color:C.sim,width:1.5},hovertemplate:"%{y:.1f} mm %{text}<extra></extra>"});
  l2.shapes.push({type:"line",xref:"x domain",x0:0,x1:1,yref:"y",y0:D.clearance_warn,y1:D.clearance_warn,line:{color:C.lim,dash:"dot",width:1}});
  l2.shapes.push({type:"line",xref:"x domain",x0:0,x1:1,yref:"y",y0:0,y1:0,line:{color:C.bad,width:1}});
  if(g.contact) t2.push({x:t,y:g.contact,type:"scattergl",mode:"lines",name:"contact force",xaxis:"x2",yaxis:"y2",line:{color:C.sim,width:1.5},hovertemplate:"%{y:.1f} N<extra></extra>"});
  l2.shapes.push({type:"line",xref:"x2 domain",x0:0,x1:1,yref:"y2",y0:D.contact_force,y1:D.contact_force,line:{color:C.lim,dash:"dot",width:1}});
  Plotly.react("extra",t2,l2,{responsive:true,displaylogo:false});
  // findings list
  const li=(arr)=>arr.map(f=>"<li><b>"+esc(f.kind)+"</b>"+(f.t!==null&&f.t!==undefined?" at "+f.t.toFixed(3)+" s":"")+": "+esc(f.text)+"</li>").join("");
  let h="<b>"+esc(c.name)+"</b> "+esc(c.note||"")+(c.error?" <span class='bad'>"+esc(c.error)+"</span>":"");
  h+="<div>Step 3 (Pinocchio on the targets): "+(c.findings.length?"<ul class='f'>"+li(c.findings)+"</ul>":"<span class='muted'>nothing</span>")+"</div>";
  if(c.sim) h+="<div>Step 6 (simulation): "+(fs.length?"<ul class='f'>"+li(fs)+"</ul>":"<span class='muted'>nothing</span>")+
     ((c.warnings||[]).length?"<div class='muted'>"+c.warnings.map(esc).join("; ")+"</div>":"")+"</div>";
  if(c.contacts&&c.contacts.length) h+="<div class='muted'>"+D.simulator+" contacts: "+c.contacts.map(x=>esc(x.bodies.join(" / "))+" "+x.force.toFixed(0)+" N").join("; ")+"</div>";
  h+="<div class='muted'>The grey dotted lines are the limits (joint stops that are real, effort, speed); the shaded band is the reference's recorded range. Time 0 is the start of the command; before it, the way from the start pose.</div>";
  document.getElementById("info").innerHTML=h;
}
draw();
</script></body></html>
"""
