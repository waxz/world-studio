// World Studio: the Control tab (a robot's tasks) and the Tasks tab's table. A robot's nodes take task requests (robotnode/tasks.py): control tasks, one at a time
// (hold, home, teleop, replay: a new one stops the one running) and tasks alongside (disturb on the runner, record on
// the controller); their tables say how each goes. Uses app.js's helpers; the teleop controls (app.js) and the replay
// editor (replay.js) live in the Control tab.
"use strict";

const TK = { kind: "hold", side: "disturb", home: {}, filter: "active", cleared: {} };
const tkState = () => st() && st().tasks;
const tkRobot = () => tkState() && tkState().robots[tkState().selected];
const edState = () => st() && st().replay && st().replay[tkState().selected];
const STATE_PILL = { pending: "mid", running: "mid", done: "good", stopped: "neutral", error: "bad" };
const KIND_VERB = { hold: "Hold", home: "Go home", teleop: "Start teleop", replay: "Start replay" };
const KIND_SAYS = {
  hold: "brings the arm to rest as quickly as its limits allow and holds it",
  home: "moves the joints to the home pose below, then ends",
  teleop: "the end-effector follows the targets below; a command (send, drag, jog) starts one by itself when the arm holds",
  replay: "goes to the initial state, waits until steady, replays the trajectory below; every step is recorded (Monitor)",
};

function renderTasks() {
  const T = tkState();
  if (!T) return;
  for (const b of $$("#tk-kind button")) b.classList.toggle("active", b.dataset.kind === TK.kind);
  for (const k of ["hold", "home", "teleop", "replay"]) $(`#tk-ed-${k}`).classList.toggle("hidden", k !== TK.kind);
  const ed = edState();
  if (ed) {
    if ($("#hm-joints").dataset.robot !== T.selected) buildHome();
    const links = $("#ds-link");
    if (links.dataset.robot !== T.selected) {
      links.replaceChildren(...ed.links.map((l) => h("option", { value: l, selected: l === ed.tip ? true : null }, l + (l === ed.tip ? " (tip)" : ""))));
      links.dataset.robot = T.selected;
      if (typeof dsQuick === "function") dsQuick();
    }
  }
  renderTasksLive();
  renderModel();
}

// the Model card: what the chosen robot is made of (its URDF) and how its joints are driven (the runner's actuator)
function renderModel() {
  const R = st() && st().robot, box = $("#ctl-model");
  if (!R || !box) return;
  const A = R.actuator || {};
  const sig = JSON.stringify([R.name, R.urdf, R.mass, R.joints.map((j) => [j.name, j.lower, j.upper, j.effort, j.velocity]), A, R.config.runner, R.base_pos, R.tip]);
  if (box.dataset.sig === sig) return;
  box.dataset.sig = sig;
  $("#ctl-model-who").textContent = R.name;
  const num = (x, d = 4) => (x === null || x === undefined ? "–" : String(Number(Number(x).toPrecision(d))));
  const table = (head, rows) => h("div", { class: "tscroll" }, h("table", { class: "t" },
    h("tr", {}, ...head.map((x) => h("th", {}, x))), ...rows.map((r) => h("tr", {}, ...r.map((x, i) => h("td", { class: i ? "mono" : "" }, x))))));
  const run = R.config.runner, file = String(R.urdf).split(/[\\/]/).pop();
  const kids = [
    h("div", { class: "section-title" }, "URDF"),
    kv(["file", h("span", { title: R.urdf }, file)], ["root link", R.root], ["links / joints", `${R.links.length} / ${R.urdf_joints.length} (${R.joints.length} driven)`],
      ["mass", `${fmt(R.mass, 3)} kg`], ["collision shapes", R.collision_shapes], ["tool frame", R.tip || "–"], ["base position", vec(R.base_pos, 3)]),
    table(["joint", "type", "range", "URDF effort", "drive limit", "velocity"], R.joints.map((j, i) => {
      const a = ((A && A.joints) || []).find((x) => x.name === j.name) || {}, dl = Number.isFinite(a.effort_limit) && a.effort_limit > 0 ? a.effort_limit : null;
      return [j.name, j.kind, `${jfmt(j, j.lower)} … ${jfmt(j, j.upper)}${j.placeholder ? " ⚠" : ""}`,
        j.effort === null ? "–" : `${num(j.effort)} N m`, dl === null ? "–" : `${num(dl)} N m${j.effort !== null && dl < j.effort ? " ◀" : ""}`, j.velocity === null ? "–" : `${num(j.velocity)} rad/s`];
    })),
    h("div", { class: "hint" }, "URDF effort: what the model file says (often a placeholder). Drive limit: what the actuator model lets the joint push (the motor's torque times its gearing); the lower of the two is what the safety check and the plots use (◀ where the drive limit is the lower)."),
    h("div", { class: "section-title" }, "Actuator", h("span", { class: "hint" }, " the runner's drive model: "
      + (A.kind === "mit" ? "an MIT-mode drive: the command's range and bits, a bus latency, the drive's loop, a current loop, then the DC motor's line" : A.kind === "pd_dc_motor" ? "explicit PD, a DC motor's torque-speed line, a torque delay" : A.kind === "implicit" ? "the simulator's joint drive (PD inside its solver)" : ""))),
  ];
  if (A.error) kids.push(h("div", { class: "hint err" }, `not resolved: ${A.error}`));
  else {
    kids.push(kv(["model", A.name || "–"], ["kind", A.kind], ["torque delay", `${A.delay_steps} step${A.delay_steps === 1 ? "" : "s"}`],
      ["encoder bias", `${A.bias_convention}`], ["from file", A.from_file || "–"],
      ["runner", `${run.kind} · dt ${num(run.dt)} s · speed ${num(run.speed)}`],
      ["gains from", A.gains_from_runner.length ? `runner: ${A.gains_from_runner.join(", ")} (over the model's)` : "the model"]));
    const labels = { position: "Position", joint: "Joint MIT", cartesian_impedance: "Impedance", force: "Force" };
    kids.push(h("div", { class: "section-title" }, "Command and control modes", h("span", { class: "hint" }, A.command === "mit"
      ? " this drive takes q*, dq*, kp, kd and a feed-forward torque every cycle: torque, impedance and force control work"
      : " this drive takes a position setpoint and holds it with its own PD gains: position control only (set command: mit in the actuator file if the real drive takes gains and torque each cycle)")));
    kids.push(h("div", { class: "drv-modes" }, ...Object.entries(A.modes || {}).map(([k, m]) => h("span", { class: "drv-mode" + (m.ok ? "" : " no"), title: m.ok ? `${labels[k] || k}: supported` : m.why }, (m.ok ? "✓ " : "✕ ") + (labels[k] || k)))));
    kids.push(h("div", { class: "hint" }, "The drive's gains, armature, torque limits and stability check, per joint, are in the Drives card (below the Load check): edit them there."));
    for (const n of A.notes) kids.push(h("div", { class: "hint warn" }, n));
  }
  box.replaceChildren(...kids);
}

function renderRunning() {  // the Control card's title: what drives the arm now
  const c = tkRobot() && tkRobot().control, el = $("#tk-running");
  const sig = c ? [c.id, c.state, c.phase, Math.round((c.progress || 0) * 20)].join("|") : "none";
  if (el.dataset.sig === sig) return;
  el.dataset.sig = sig;
  el.replaceChildren(c ? h("span", { class: "run-on", title: c.message || "" }, h("i"), `${c.kind} ${c.state}` + (c.phase ? ` · ${c.phase}` : "")
    + (c.progress !== null && c.progress !== undefined ? ` · ${Math.round(c.progress * 100)}%` : ""))
    : h("span", { class: "run-off" }, "holding"));
  $("#tk-q-stop").disabled = !c;
}

function renderSideRunning() {  // the Alongside card's title: the tasks running beside the control task
  const r = tkRobot(), el = $("#tk-side-running");
  const live = r ? r.tasks.filter((x) => !x.exclusive && ["pending", "running"].includes(x.state)) : [];
  const sig = live.map((x) => [x.id, x.kind, x.state, x.phase, Math.round((x.progress || 0) * 20)].join("|")).join(",") || "none";
  if (el.dataset.sig === sig) return;
  el.dataset.sig = sig;
  el.replaceChildren(...(live.length ? live.map((x) => h("span", { class: "run-on", title: x.message || "" }, h("i"),
    `${x.kind} ${x.state}` + (x.progress !== null && x.progress !== undefined ? ` · ${Math.round(x.progress * 100)}%` : "")))
    : [h("span", { class: "run-off" }, "nothing alongside")]));
  $("#tk-side-stop").disabled = !live.length;
}

function renderStartNote() {
  renderSideRunning();
  renderRunning();
  const c = tkRobot() && tkRobot().control;
  $("#tk-start").textContent = KIND_VERB[TK.kind];
  $("#tk-start").classList.toggle("hidden", TK.kind === "teleop");  // teleop starts and stops in its own panel (compliance.js)
  $("#tk-start-note").classList.toggle("hidden", TK.kind === "teleop" ? !c || c.kind === "teleop" : !!c && c.kind === TK.kind);   // (the running task says it itself)
  $("#tk-start-note").textContent = KIND_SAYS[TK.kind] + (c && c.kind !== TK.kind ? `. Starting it stops the ${c.kind} task (${c.id}).`
    : c && c.kind === TK.kind ? `. A ${c.kind} task runs (${c.id}): a new one replaces it.` : ".");
}

// what a push does to the arm: each joint where the push began (the see-through copy in the 3D view), now and the change.
// Shown while the push lasts and 3 s after
const DS_PRED = { key: null, res: null, busy: false };
function dsPredict(q0, params, lp) {    // the model's balance for this push (push_predict), once per push: about the drives' target when known
  const key = JSON.stringify([q0.map((x) => +x.toFixed(5)), params.link, params.force, params.torque, params.point, params.frame, lp && lp.q_cmd]);
  if (typeof noStudy === "function" && noStudy(tkState() && tkState().selected)) return null;
  if (DS_PRED.key === key || DS_PRED.busy) return DS_PRED.key === key ? DS_PRED.res : null;
  DS_PRED.busy = true;
  act("push_predict", { q: q0, q_ref: lp && lp.q_cmd, ff: lp && lp.ff, link: params.link, force: params.force, torque: params.torque, point: params.point, frame: params.frame || "world" })
    .then((res) => { DS_PRED.key = key; DS_PRED.res = res && res.change ? res : null; })
    .finally(() => { DS_PRED.busy = false; const r = tkRobot(); if (r) dsEffect(r); });
  return null;
}

function dsEffect(r) {
  const host = $("#ds-effect"), T = st() && st().teleop, q0 = r && r.push_q0;
  if (!host) return;
  if (!q0 || !T || !T.joints) { host.replaceChildren(h("div", { class: "hint" }, "Start a push: the 3D view then keeps a see-through copy of the arm where it stood, and this table shows how far each joint gave.")); return; }
  const rr = typeof tpRobot === "function" ? tpRobot() : null, names = rr ? rr.joints : q0.map((_, i) => `joint${i + 1}`);
  const unit = (i) => (rr && rr.prismatic[i] ? { k: 1000, u: "mm" } : { k: DEG, u: "°" });
  const live = (r.tasks || []).some((x) => x.kind === "disturb" && x.state === "running");
  const lp = r.last_push, held0 = !live && lp && lp.q1 && lp.q0 && lp.q0.every((a, i) => Math.abs(a - q0[i]) < 1e-9) ? lp.q1 : T.joints;   // ended: the pose the push held it in
  const held = held0, d = q0.map((a, i) => (held[i] - a) * unit(i).k), big = Math.max(...d.map(Math.abs));
  const ctlMode = lp && lp.control && ["cartesian_impedance", "force"].includes(lp.control.mode) ? lp.control.mode : null;   // a compliance mode held the tool
  const P = !ctlMode && lp && lp.params && lp.params.force ? dsPredict(q0, lp.params, lp) : null;
  const model = P ? P.change.map((x, i) => x * unit(i).k) : null, dd = model ? model.map((m, i) => d[i] - m) : null;
  const worst = dd ? Math.max(...dd.map(Math.abs)) : null, tol = (i) => 0.1 + (P && P.band ? P.band[i] * unit(i).k : 0);   // 0.1° plus friction / kp
  const agree = dd ? dd.every((v, i) => Math.abs(v) <= tol(i)) : false;
  const say = ctlMode ? h("div", { class: "hint" }, `${ctlMode === "force" ? "Force control" : "Impedance"} held the tool, not the drives' springs, so the joint-spring model does not apply here. `,
      ctlMode === "force" ? "Force control: on its force axes the tool keeps moving unless the push balances the asked force (Balance with a push, on the force card); then the force it commands is the push's, opposite. "
        : "Impedance: the tool gives way by the push over the stiffness (8 N on 300 N/m: 27 mm). ", "The Agreement card checks the push against the mode's own law.")
    : !model ? null : h("div", { class: "hint" + (agree ? "" : live || !lp.settled ? "" : " warn") },
    agree ? `The simulator and the model agree: within ${worst.toFixed(2)}° on every joint. ` : live && !lp.settled ? "The arm is still settling: the measured change nears the model's as it stills. "
      : `The simulator and the model differ by up to ${worst.toFixed(2)}°${lp.settled ? "" : " (the push ended before the arm settled: a longer push settles)"}. `,
    "The model: the drives held like springs (kp) about their target, with gravity and the push, solved as it is (Tip feel's Under-the-push tile solves the same); dry friction may stop a joint up to friction / kp short.");
  host.replaceChildren(h("div", { class: "tt-title" }, `What the push does ${live ? "(now)" : "(ended: back to its pose?)"}`, " ", h("span", { class: "hint" }, "the grey copy in the 3D view is where the arm stood when it began")),
    h("div", { class: "tscroll" }, h("table", { class: "t compact tp-pose" },
      h("tr", {}, h("th", {}, ""), ...names.map((j) => h("th", { title: j }, j.replace(/_joint$/, "")))),
      h("tr", {}, h("td", {}, "before"), ...q0.map((a, i) => h("td", { class: "mono" }, (a * unit(i).k).toFixed(2)))),
      h("tr", {}, h("td", { title: live ? "the arm now, the push on it" : "where the push held the arm, at its end" }, live ? "now" : "pushed"), ...held.map((a, i) => h("td", { class: "mono" }, (a * unit(i).k).toFixed(2)))),
      live ? null : h("tr", {}, h("td", { title: "the arm now, the push over" }, "now"), ...T.joints.map((a, i) => h("td", { class: "mono" }, (a * unit(i).k).toFixed(2)))),
      h("tr", { class: "tp-err" }, h("td", { title: "pushed less before: what the push did" }, "change"), ...d.map((v, i) => h("td", { class: "mono" + (Math.abs(v) >= big - 1e-9 && big > 0.05 ? " mid" : "") }, `${v >= 0 ? "+" : ""}${v.toFixed(2)}${unit(i).u}`))),
      model ? h("tr", {}, h("td", { title: "the change the model's balance predicts for this push" }, "model"), ...model.map((v, i) => h("td", { class: "mono" }, `${v >= 0 ? "+" : ""}${v.toFixed(2)}${unit(i).u}`))) : null,
      dd ? h("tr", {}, h("td", { title: "the simulator's change less the model's: within 0.1° plus the joint's friction / kp (dry friction stops a joint that much short) it agrees" }, "difference"), ...dd.map((v, i) => h("td", { class: "mono " + (Math.abs(v) <= tol(i) ? "ok" : "mid") }, v.toFixed(2)))) : null)), say);
}

function renderTasksLive() {
  const T = tkState(), r = tkRobot();
  if (!r) return;
  dsEffect(r);
  renderStartNote();
  const node = (n, label, kind) => h("span", { class: "pill " + (r.nodes[n].up ? "good" : "neutral"), title: r.nodes[n].up ? `its task table came` : "no task table: is it running?" },
    `${label} ${r.nodes[n].up ? "up" : "down"} · ${kind}`);
  const up = r.nodes.controller.up && r.nodes.runner.up;   // both up: nothing to say (what they are, in the title's tooltip)
  $("#tk-nodes").classList.toggle("hidden", up);
  $("#tk-running").title = `controller ${r.controller}, runner ${r.runner}`;
  $("#tk-nodes").replaceChildren(node("controller", "controller", r.controller), node("runner", "runner", r.runner));
  const c = r.control;
  const pct = (x) => (x.progress !== null && x.progress !== undefined ? Math.round(x.progress * 100) : null);
  // rebuilt only when what it says changes (a button does not move under the pointer); the progress in place
  const csig = c ? [c.id, c.state, c.phase, c.message].join("|") : "none";
  const bar = document.querySelector("#tk-control .bar > i");
  if ($("#tk-control").dataset.sig === csig && (!c || pct(c) === null || bar)) {
    if (bar && c) bar.style.width = `${pct(c)}%`;
  } else {
  $("#tk-control").dataset.sig = csig;
  $("#tk-control").replaceChildren(...(c ? [
    h("span", { class: "big" }, `${c.kind} · task ${c.id}`),
    h("span", { class: "pill " + STATE_PILL[c.state] }, c.state + (c.phase ? ` · ${c.phase}` : "")),
    c.progress !== null && c.progress !== undefined ? h("span", { class: "bar", title: `${Math.round(c.progress * 100)} %` }, h("i", { style: `width:${Math.round(c.progress * 100)}%` })) : null,
    c.message ? ctlMessage(c.message) : null,
  ] : [h("span", { class: "hint" }, "no control task: the controller holds the arm")]));
  }
  const live = (x) => ["pending", "running"].includes(x.state);
  const cleared = TK.cleared[T.selected] || new Set();
  const rows = r.tasks.filter((x) => (TK.filter === "active" ? live(x) : !cleared.has(x.id) || live(x)));
  const n = { active: r.tasks.filter(live).length, all: r.tasks.length };
  $("#tk-counts").textContent = `${n.active} active · ${n.all} in all` + (cleared.size ? ` · ${cleared.size} hidden` : "");
  const took = (x) => (x.started === null || x.started === undefined ? "" : x.ended !== null && x.ended !== undefined ? `${(x.ended - x.started).toFixed(1)} s` : "…");
  const tsig = TK.filter + rows.map((x) => [x.id, x.state, x.phase, x.message, x.result && x.result.samples, took(x) === "…"].join("|")).join(",");
  if ($("#tk-table").dataset.sig === tsig) {
    for (const x of rows) { const el = document.querySelector(`#tk-table [data-prog="${x.id}"]`); if (el) el.textContent = pct(x) === null ? "" : `${pct(x)} %`; }
  } else {
  $("#tk-table").dataset.sig = tsig;
  $("#tk-table").replaceChildren(rows.length ? h("table", { class: "t" },
    h("tr", {}, ...["id", "kind", "node", "state", "phase", "progress", "took", "message", ""].map((x) => h("th", {}, x))),
    ...rows.map((x) => h("tr", {},
      h("td", { class: "mono" }, x.id), h("td", {}, x.kind + (x.exclusive ? "" : " ·")), h("td", {}, x.node),
      h("td", {}, h("span", { class: "pill " + (STATE_PILL[x.state] || "neutral") }, x.state)), h("td", {}, x.phase || ""),
      h("td", { "data-prog": x.id }, pct(x) === null ? "" : `${pct(x)} %`),
      h("td", { class: "mono" }, took(x)),
      h("td", { style: "white-space:normal; max-width:260px" }, x.message || "" , x.result && x.result.samples ? ` (${x.result.samples} samples)` : ""),
      h("td", {}, ["pending", "running"].includes(x.state) ? h("button", { class: "btn small", onclick: () => act("tasks_stop", { robot: T.selected, id: x.id }) }, "Stop")
        : (["record", "replay"].includes(x.kind) && x.result && x.result.samples ? h("button", { class: "btn small ghost", onclick: () => openRecording(T.selected, String(x.id)) }, "Monitor") : null))))) :
    h("div", { class: "empty" }, TK.filter === "active" ? "Nothing running: the controller holds the arm." : "No tasks yet."));
  }
  if (typeof renderRobotbar === "function") renderRobotbar();  // the chips say each robot's control task
  if (typeof renderQuickRec === "function") renderQuickRec();
  if (typeof renderCtlRecord === "function") renderCtlRecord();
  const tc = $("#tab-tk");
  tc.textContent = c ? "●" : ""; tc.className = "count" + (c ? " warn" : "");
}

function buildHome() {
  const T = tkState(), ed = edState();
  if (!TK.home[T.selected]) TK.home[T.selected] = [...ed.home];
  const q = TK.home[T.selected];
  $("#hm-joints").dataset.robot = T.selected;
  $("#hm-joints").replaceChildren(...ed.joints.map((j, i) => h("label", { title: j }, h("span", {}, j),
    h("input", { class: "num tiny", type: "number", step: "1", value: (q[i] * (ed.prismatic[i] ? 1000 : DEG)).toFixed(2),
      onchange: (ev) => { q[i] = +ev.target.value / (ed.prismatic[i] ? 1000 : DEG); } }), ed.prismatic[i] ? "mm" : "°")));
}

async function startControl() {
  const T = tkState();
  let body = { robot: T.selected, kind: TK.kind, params: {} };
  if (TK.kind === "home") body.params = { q: TK.home[T.selected] };
  if (TK.kind === "replay") body = { robot: T.selected, kind: "replay", design: designJSON(), name: $("#rp-name").value.trim() || null };
  if (TK.kind === "teleop") body.params = { frame: $("#tp-frame").value };
  const res = await act("tasks_start", body);
  if (res.ok) toast("info", `task ${res.id}: ${TK.kind}` + (res.count ? ` (${res.count} waypoints)` : ""));
}

// the Disturb card's push as the runner gets it (N, N m, base frame; the point in m, the link's frame): Tip feel and the Agreement card use the same
function dsParams() {
  const v = (id) => +(($(id) || {}).value) || 0;
  return { link: ($("#ds-link") || {}).value || "", force: ["x", "y", "z"].map((a) => v(`#ds-f${a}`)), torque: ["x", "y", "z"].map((a) => v(`#ds-t${a}`)),
    point: ["x", "y", "z"].map((a) => v(`#ds-p${a}`) / 1000), frame: ($("#ds-frame") || {}).value || "world",
    profile: ($("#ds-profile") || {}).value || "step", freq: v("#ds-freq") || 1 };
}

// the disturb's force over time (robotnode/runner/base.py disturb_gain: the same)
function dsGain(profile, e, dur, ramp, freq) {
  const r = Math.max(ramp || 0, 0), left = dur ? dur - e : Infinity, ss = (x) => x * x * (3 - 2 * x);
  const s = r <= 0 ? 1 : Math.max(0, Math.min(e / r, 1, left / r));
  if (profile === "smooth") return ss(s);
  if (profile === "sine") return ss(s) * Math.sin(2 * Math.PI * freq * e);
  if (profile === "sine_pos") { const off = r <= 0 ? 1 : Math.max(0, Math.min(1, left / r)); return left > 0 ? 0.5 * (1 - Math.cos(2 * Math.PI * freq * e)) * ss(off) : 0; }
  return s;
}
function dsProfileDraw() {   // a small picture of the force's share over the duration
  const host = $("#ds-prof-plot"); if (!host) return;
  const p = ($("#ds-profile") || {}).value || "step", f = +($("#ds-freq") || {}).value || 1;
  $("#ds-freq-box").classList.toggle("hidden", !p.startsWith("sine"));
  const dur = +($("#ds-dur") || {}).value || 0, ramp = +($("#ds-ramp") || {}).value || 0, T = dur > 0 ? dur : Math.max(2, 4 / f);
  const W = 150, H = 34, ns = "http://www.w3.org/2000/svg", mk = (t, a) => { const e = document.createElementNS(ns, t); for (const k in a) e.setAttribute(k, a[k]); return e; };
  const lo = p === "sine" ? -1 : 0, Y = (v) => 3 + (1 - (v - lo) / (1 - lo)) * (H - 6);
  let d = ""; for (let i = 0; i <= 200; i++) { const e = (i / 200) * T; d += `${i ? "L" : "M"}${(2 + (i / 200) * (W - 4)).toFixed(1)},${Y(dsGain(p, e, dur > 0 ? dur : null, ramp, f)).toFixed(1)}`; }
  const svg = mk("svg", { width: W, height: H, viewBox: `0 0 ${W} ${H}` });
  svg.append(mk("line", { x1: 2, x2: W - 2, y1: Y(0), y2: Y(0), stroke: "currentColor", opacity: ".25" }), mk("path", { d, fill: "none", stroke: "#dc2626", "stroke-width": 1.5 }));
  host.replaceChildren(svg, h("span", { class: "hint" }, dur > 0 ? ` ${dur} s` : " (until stopped)"));
}
document.addEventListener("DOMContentLoaded", () => {
  for (const id of ["#ds-profile", "#ds-freq", "#ds-dur", "#ds-ramp"]) { const e = $(id); if (e) e.addEventListener("input", () => { dsProfileDraw(); if (typeof dsQuick === "function") dsQuick(); }); }
  dsProfileDraw();
});

async function startSide() {
  const T = tkState();
  const num = (id) => (($(id).value || "").trim() === "" ? null : +$(id).value);
  const params = { ...dsParams(), duration: num("#ds-dur"), ramp: num("#ds-ramp") || 0 };
  const res = await act("tasks_start", { robot: T.selected, kind: "disturb", params });
  if (res.ok) toast("info", `task ${res.id}: disturb`);
}

function tasksLive(T) {
  if (!T || !st()) return;
  st().tasks = T;
  if (S.tab === "tasks" || S.tab === "control") { renderTasksLive(); if (S.tab === "control" && TK.kind === "teleop") { renderTeleopNow(st().teleop); if (typeof renderCompliance === "function") renderCompliance(); } }
  else if (typeof renderRobotbar === "function") renderRobotbar();
}

function wireTasks() {
  $$("#tk-filter button").forEach((b) => b.addEventListener("click", () => {
    TK.filter = b.dataset.f;
    $$("#tk-filter button").forEach((x) => x.classList.toggle("active", x === b));
    renderTasksLive();
  }));
  $("#tk-clear").addEventListener("click", () => {
    const r = tkRobot();
    if (!r) return;
    const set = TK.cleared[tkState().selected] = TK.cleared[tkState().selected] || new Set();
    for (const x of r.tasks) if (!["pending", "running"].includes(x.state)) set.add(x.id);
    renderTasksLive();
  });
  $$("#tk-kind button").forEach((b) => b.addEventListener("click", () => { TK.kind = b.dataset.kind; renderTasks(); if (TK.kind === "teleop") { renderTeleop(); if (typeof renderCompliance === "function") renderCompliance(); } if (TK.kind === "replay") drawPreview(); }));
  $("#tk-start").addEventListener("click", startControl);
  $("#tk-q-hold").addEventListener("click", () => act("tasks_start", { robot: tkState().selected, kind: "hold", params: {} }));
  $("#tk-q-home").addEventListener("click", () => act("tasks_start", { robot: tkState().selected, kind: "home", params: {} }));
  $("#tk-q-stop").addEventListener("click", () => { const c = tkRobot() && tkRobot().control; if (c) act("tasks_stop", { robot: tkState().selected, id: c.id }); });
  $("#tk-side-start").addEventListener("click", startSide);
  $("#tk-side-stop").addEventListener("click", () => {
    const r = tkRobot();
    const live = (r ? r.tasks : []).filter((x) => !x.exclusive && x.kind !== "collision" && ["pending", "running"].includes(x.state));
    Promise.all(live.map((x) => act("tasks_stop", { robot: tkState().selected, id: x.id }))).then((rs) => {
      const bad = rs.filter((x) => !x || !x.ok);
      toast(bad.length ? "error" : "info", bad.length ? `${bad.length} of ${live.length} could not be stopped: ${(bad[0] && bad[0].error) || "no answer"}` : `${live.length} task(s) stopped`);
    });
  });
  $("#hm-robot").addEventListener("click", () => { const ed = edState(); if (!ed.q) return toast("error", "no state from the robot"); TK.home[tkState().selected] = [...ed.q]; buildHome(); });
  $("#hm-config").addEventListener("click", () => { TK.home[tkState().selected] = [...edState().home]; buildHome(); });
  $("#hm-show").addEventListener("click", () => act("replay_ghost", { robot: tkState().selected, q: TK.home[tkState().selected] }));
}

wireTasks();
if (st()) renderTasks();

// ---- the actuator's gains, armature and delay, edited here and written to the actuator file (what an explicit PD can bear: docs/explicit-pd-stability.md) ----
const ACT = { draft: {} };
const actRedraw = () => { const b = $("#ctl-model"); if (b) b.dataset.sig = ""; renderModel(); if (typeof driveActuator === "function") driveActuator(true); };
const actNum = (x, d = 4) => (x === null || x === undefined ? "–" : String(Number(Number(x).toPrecision(d))));
// the preset bar of the Drives card, and a preset per joint (a hybrid arm drives each joint with its own motor): a motor of the actuator library
// (robotnode/actuator_library.yaml: real datasheet numbers, and the user's own) loaded into joints as what-ifs (kp, kd, armature, damping, friction into
// the gains table; torque limits into the table above it): change them, then Save
const ACTLIB = { lib: null, motor: "", gearbox: "", ratio: "", joint: "all", mass: {}, note: null, per: {}, wait: false };
async function actLoadLib() { if (!ACTLIB.lib) { const r = await act("actuator_library"); if (r && r.motors) ACTLIB.lib = r; } return ACTLIB.lib; }

// load motor `motor` (a stepper: with `gearbox` or `ratio`) into the joints `idx`; the Drives card's drafts take it
async function actApply(A, robot, d, idx, motor, gearbox, ratio, redraw) {
  const r = await act("actuator_preset", { motor, gearbox: gearbox || undefined, ratio: Number(ratio) || undefined });
  if (!r || r.ok === false) return null;
  const o = (DRV.over[robot] = DRV.over[robot] || {});
  for (const i of idx) {
    for (const k of ["kp", "kd", "armature", "damping", "friction"]) (d[k] = d[k] || {})[i] = r[k];
    o[i] = { ...(o[i] || {}), motor_peak: r.motor_peak, motor_rated: r.motor_rated, current: r.current, ratio: r.ratio, efficiency: r.efficiency };
    (ACTLIB.mass[robot] = ACTLIB.mass[robot] || {})[i] = r.mass;
    if (r.mass !== null && r.mass !== undefined) (d.drive_mass = d.drive_mass || {})[i] = r.mass;
    (ACTLIB.per[robot] = ACTLIB.per[robot] || {})[i] = { motor, gearbox: gearbox || "", ratio: ratio || "", rotor: r.rotor_inertia, n: r.ratio };
  }
  localStorage.setItem("ws.drive", JSON.stringify(DRV.over));
  ACTLIB.note = { r, n: idx.length };
  if (typeof driveFill === "function") driveFill(robot);
  if (typeof drawPlots === "function") drawPlots(true);
  redraw();
  if (typeof daRun === "function") daRun(true);
  return r;
}

function actPresetBar(A, robot, d, redraw) {
  const host = h("div", { class: "row-actions act-preset" });
  const draw = () => {
    const L = ACTLIB.lib;
    if (!L) { host.replaceChildren(h("span", { class: "hint" }, "loading the actuator library…")); return; }
    const m = L.motors.find((x) => x.id === ACTLIB.motor), stepper = !!m;   // any motor takes a gearbox (a stepper is a motor with a high reduction)
    const sel = (opts, val, on, title) => h("select", { class: "text", style: "max-width:15em", title, onchange: (ev) => on(ev.target.value) }, ...opts.map(([v, t]) => h("option", { value: v, ...(v === val ? { selected: "" } : {}) }, t)));
    const group = (kind) => L.motors.filter((x) => kind === "all" || x.kind === kind).map((x) => [x.id, `${x.name} · ${x.ratio && x.ratio !== 1 ? x.ratio + ":1 · " : ""}${x.peak_torque || x.rated_torque || "?"} N m`]);
    host.replaceChildren(
      h("span", { class: "hint" }, "preset for"),
      sel([["all", "all joints"], ...A.joints.map((j, i) => [String(i), j.name.replace(/_joint$/, "")])], ACTLIB.joint, (v) => { ACTLIB.joint = v; }, "the joints that take the preset; each joint can also take its own in the table below"),
      sel([["", "choose a motor…"], ...group("all")], ACTLIB.motor, (v) => { ACTLIB.motor = v; draw(); }, "a motor or QDD actuator with its datasheet numbers: it fills armature, friction, damping, gains and the torque limits"),
      stepper ? sel([["", "no extra gearbox"], ...L.gearboxes.map((g) => [g.id, g.name])], ACTLIB.gearbox, (v) => { ACTLIB.gearbox = v; draw(); }, "a gearbox behind the motor: its reduction multiplies the motor's own") : null,
      m ? h("input", { class: "num tiny", type: "number", min: "0", step: "any", placeholder: "ratio", value: ACTLIB.ratio, title: "a reduction of your own (blank: the actuator's, or the gearbox's)", onchange: (ev) => { ACTLIB.ratio = ev.target.value; } }) : null,
      h("button", { class: "btn small", disabled: !m, title: "load the preset into the chosen joints as changes (marked): edit them, then Save", onclick: async () => {
        const idx = ACTLIB.joint === "all" ? A.joints.map((_, i) => i) : [Number(ACTLIB.joint)];
        const r = await actApply(A, robot, d, idx, ACTLIB.motor, ACTLIB.gearbox, ACTLIB.ratio, redraw);
        if (r) toast("info", `${r.name} loaded into ${idx.length} joint${idx.length > 1 ? "s" : ""}: review, then Save`);
      } }, "Load preset"),
      h("button", { class: "btn small ghost", disabled: !m, title: "say that the URDF was drawn with this motor on the chosen joints (its mass is in the links already): the model then gets only the difference to the drive mass", onclick: async () => {
        const idx = ACTLIB.joint === "all" ? A.joints.map((_, i) => i) : [Number(ACTLIB.joint)];
        const r = await act("actuator_preset", { motor: ACTLIB.motor, gearbox: ACTLIB.gearbox || undefined, ratio: Number(ACTLIB.ratio) || undefined });
        if (r && r.mass !== null && r.mass !== undefined) { for (const i of idx) (d.urdf_drive_mass = d.urdf_drive_mass || {})[i] = r.mass; redraw(); if (typeof daRun === "function") daRun(true); toast("info", `the URDF has ${r.name} (${r.mass} kg) on ${idx.length} joint${idx.length > 1 ? "s" : ""}`); }
        else toast("warn", "this motor has no mass in the library"); } }, "URDF has this"),
      (() => {
        const mm = ACTLIB.mass[robot], tot = mm ? Object.values(mm).reduce((a, b) => a + (b || 0), 0) : 0;
        return tot ? h("span", { class: "hint", title: "the motors' mass of the joints loaded from the library (a gearbox is not added)" }, `drive mass ${tot.toFixed(2)} kg`) : null;
      })());
    const n = ACTLIB.note;
    if (n) host.append(h("div", { class: "hint", style: "flex-basis:100%" },
      `${n.r.name}: peak ${n.r.peak_torque} N m, rated ${n.r.rated_torque} N m at the joint, ratio ${n.r.ratio}, armature ${n.r.armature} kg m², mass ${n.r.mass === null || n.r.mass === undefined ? "?" : n.r.mass} kg · `,
      n.r.estimated.length ? h("span", { class: "warn", title: "no datasheet gives these: a rule of robotnode/actuator_library.py, or a stand-in the entry names" }, `estimated: ${n.r.estimated.join(", ")} · `) : null,
      n.r.confidence !== "datasheet" ? h("span", { class: "warn" }, `${n.r.confidence} figures · `) : null,
      h("a", { href: (n.r.source.match(/https?:\/\/\S+/) || [""])[0], target: "_blank", rel: "noopener" }, "source")));
  };
  draw();
  actLoadLib().then(draw);
  return host;
}

// the select of one joint's row: its own motor (and ratio), loaded into that joint alone
function actJointPreset(A, robot, d, i, redraw) {
  const L = ACTLIB.lib, cur = ((ACTLIB.per[robot] || {})[i]) || { motor: "", ratio: "" };
  if (!L) { if (!ACTLIB.wait) { ACTLIB.wait = true; actLoadLib().then(() => { ACTLIB.wait = false; redraw(); }); } return h("span", { class: "hint" }, "…"); }
  const sel = h("select", { class: "text", style: "max-width:11em", title: "this joint's own motor: it fills this row's armature, friction, damping and gains and its torque limits (a hybrid arm drives each joint with its own)",
    onchange: async (ev) => { const v = ev.target.value; if (v) await actApply(A, robot, d, [i], v, cur.gearbox || "", cur.ratio || "", redraw); } },
    h("option", { value: "" }, cur.motor ? "" : "–"),
    ...L.motors.map((m) => h("option", { value: m.id, ...(m.id === cur.motor ? { selected: "" } : {}) }, m.name)));
  if (cur.motor) sel.title += `: ${(L.motors.find((m) => m.id === cur.motor) || {}).name || cur.motor}`;
  const ratio = h("input", { class: "num tiny cell", type: "number", min: "0", step: "any", placeholder: "ratio", style: "width:3.6em", title: "a reduction of your own for this joint (blank: the motor's; a stepper: its gearbox)", value: cur.ratio || "",
    onchange: async (ev) => { (ACTLIB.per[robot] = ACTLIB.per[robot] || {})[i] = { ...cur, ratio: ev.target.value }; if (cur.motor) await actApply(A, robot, d, [i], cur.motor, cur.gearbox || "", ev.target.value, redraw); } });
  return h("span", { class: "act-jp" }, sel, " ", ratio);
}

function actuatorTable(A, robot, edit = false) {   // edit: the Drives card (Control tab); the Model card shows it read-only
  const d = (ACT.draft[robot] = ACT.draft[robot] || {}), editable = !!A.file && edit, n = A.joints.length;
  const MASS = (k) => k === "drive_mass" || k === "urdf_drive_mass";   // per joint in the state's own lists, not in a joint's row
  const val = (k, i, j) => (d[k] && d[k][i] !== undefined ? d[k][i] : MASS(k) ? (A[k] ? A[k][i] : null) : j[k]);
  const cur = (k) => A.joints.map((j, i) => Number(val(k, i, j)));
  const ratioOf = (i) => { const j = A.joints[i], J = (j.j_link || 0) + cur("armature")[i]; return J > 0 ? cur("kd")[i] * A.dt / J : null; };
  const ratios = [], paint = (i) => {
    const r = ratioOf(i), el = ratios[i];
    el.textContent = r === null ? "–" : r.toFixed(2);
    el.className = "mono" + (!A.explicit || r === null ? "" : r > A.limit * 1.5 ? " sf-bad" : r > A.limit * 1.05 ? " sf-warn" : " sf-ok");
    el.title = A.explicit ? `kd dt / (link inertia ${A.joints[i].j_link === null ? "?" : A.joints[i].j_link} + armature): stable below about ${A.limit}` : "an implicit drive: the solver does the PD, no limit";
  };
  const inp = (k, i, j) => !editable ? h("span", { class: "mono" }, val(k, i, j) === null ? "–" : actNum(val(k, i, j))) : h("input", { type: "number", step: "any", min: "0", value: val(k, i, j) === null || val(k, i, j) === "" ? "" : String(+Number(val(k, i, j)).toPrecision(4)), placeholder: MASS(k) ? "none" : k === "friction_static" ? "same" : "", ...(MASS(k) ? { title: k === "drive_mass" ? "the drive's mass, kg. Blank (none): the actuator file names no drive mass, so the model keeps the URDF's link masses as they are" : "the mass of the drive the URDF was drawn with, kg (already inside its link masses). Blank: not said; with both columns filled the model swaps the one for the other" } : {}),
    class: "num tiny cell" + (d[k] && d[k][i] !== undefined ? " changed" : ""),
    onchange: (ev) => { (d[k] = d[k] || {})[i] = k === "friction_static" && ev.target.value === "" ? "" : Number(ev.target.value); ev.target.classList.add("changed"); paint(i); if (typeof daRun === "function") daRun(true); } });
  const rows = A.joints.map((j, i) => {
    ratios[i] = h("td", { class: "mono" });
    return h("tr", {}, h("td", { title: j.name }, j.name.replace(/_joint$/, "")), ...(editable ? [h("td", {}, actJointPreset(A, robot, d, i, actRedraw))] : []), h("td", {}, inp("kp", i, j)), h("td", {}, inp("kd", i, j)), h("td", {}, inp("armature", i, j)), h("td", {}, inp("damping", i, j)), h("td", {}, inp("friction", i, j)), h("td", {}, inp("friction_static", i, j)), h("td", {}, inp("drive_mass", i, j)), h("td", {}, inp("urdf_drive_mass", i, j)),
      h("td", { class: "mono", title: "the links' own inertia at the pose where the joint is lightest" }, j.j_link === null || j.j_link === undefined ? "–" : String(+Number(j.j_link).toPrecision(3))), ratios[i]);
  });
  const t = h("table", { class: "t compact" },
    h("tr", {}, ...[["joint", ""], ...(editable ? [["preset", "this joint's own motor from the actuator library (and a ratio of your own)"]] : []), ["kp", "position gain, N m/rad"], ["kd", "velocity (damping) gain, N m s/rad"], ["armature", "the motor's rotor inertia at the joint, kg m²"], ["damping", "viscous damping at the joint, N m s/rad (the simulator applies it)"], ["friction", "dynamic dry friction at the joint, N m: what drags on it while it turns (the simulator applies it)"], ["static", "static dry friction at the joint, N m: the torque that first turns it from rest, at least the dynamic one. Blank: the same as the dynamic one. The smallest push the arm feels follows from it"], ["drive kg", "the mass of this joint's drive (kg): on its parent link in the model, with the next column"], ["URDF kg", "the mass of the drive the URDF was drawn with: the model gets the difference, so the old motor is not counted twice"],
      ["J link", "the links' own inertia at the pose where the joint is lightest, kg m²"],
      ["kd·dt / J", `kd dt / (link inertia + armature): an explicit PD shakes above about ${A.limit}. Green: stable; amber: marginal; red: it will shake`]].map(([x, tip]) => h("th", { title: tip }, x))),
    ...rows);
  rows.forEach((_, i) => paint(i));
  const post = async (name, body) => { const r = await act(name, body); return r && r.ok !== false ? r : null; };
  const masses = () => {   // both lists or neither: a drive mass without the URDF's own is not a change of the model
    const g = (k) => A.joints.map((j, i) => val(k, i, j)), a = g("drive_mass"), b = g("urdf_drive_mass"), ok = (x) => x.every((v) => v !== null && v !== "" && Number.isFinite(Number(v)));
    return ok(a) && ok(b) ? { drive_mass: a.map(Number), urdf_drive_mass: b.map(Number) } : {};
  };
  const stick = () => { const v = A.joints.map((j, i) => val("friction_static", i, j)), f = cur("friction"); return v.some((x) => x !== null && x !== "") ? { friction_static: v.map((x, i) => (x === null || x === "" ? Number(f[i]) : Number(x))) } : {}; };
  const body = () => ({ kp: cur("kp"), kd: cur("kd"), armature: cur("armature"), damping: cur("damping"), friction: cur("friction"), ...stick(), ...masses(), delay_steps: delayIn ? Number(delayIn.value) : undefined });
  const delayIn = editable && A.explicit ? h("input", { class: "num tiny", type: "number", min: "0", step: "1", value: String(A.delay_steps), style: "width:3.5em" }) : null;
  const runners = () => ((S.live && S.live.nodes && S.live.nodes.nodes) || []).filter((x) => x.name.startsWith("runner") && x.name.endsWith(" " + robot)).map((x) => x.name);
  const bar = editable ? h("div", { class: "row-actions" },
    ...(delayIn ? [h("span", { class: "hint" }, "torque delay (steps)"), delayIn] : []),
    h("button", { class: "btn small", title: "lower kd to what the inertia bears (kd dt / J at the target) and kp to match: from the links' inertia and the armature as set here",
      onclick: async () => { const r = await post("actuator_suggest", { ...body(), delay_steps: delayIn ? Number(delayIn.value) : A.delay_steps });
        if (r) { d.kp = {}; d.kd = {}; r.kp.forEach((x, i) => { d.kp[i] = x; d.kd[i] = r.kd[i]; }); actRedraw(); toast("info", "gains from the inertia: review, then Save"); } } }, "Suggest from inertia"),
    h("button", { class: "btn small primary", title: "write kp, kd, armature and the delay into the actuator file; the runner reads it when it starts",
      onclick: async () => { const r = await post("actuator_save", body()); if (r) { ACT.draft[robot] = {}; toast("ok", `saved to ${r.saved.split(/[\\/]/).pop()}: ${r.model ? "the studio's model has the drives' mass now; " : ""}restart the runner to use it`); } } }, "Save"),
    h("button", { class: "btn small", title: "Save, then restart this robot's runner node",
      onclick: async () => { const r = await post("actuator_save", body()); if (!r) return; ACT.draft[robot] = {};
        const names = runners(); if (names.length) await act("nodes_restart", { names }); else toast("info", "saved; no runner node of this robot is running here"); } }, "Save and restart runner"),
    h("button", { class: "btn small ghost", onclick: () => { ACT.draft[robot] = {}; actRedraw(); } }, "Revert"),
    h("span", { class: "hint" }, `file: ${A.file.split(/[\\/]/).pop()}`)) : h("div", { class: "hint" }, edit ? "this actuator is written in the robot's config, not a file of its own: edit it in the Config tab" : "edit these in the Drives card below the Load check (Control tab)");
  const noMass = A.joints.every((j, i) => { const v = val("drive_mass", i, j); return v === null || v === ""; });
  const massNote = noMass ? h("div", { class: "hint" }, h("b", {}, "drive kg and URDF kg are blank"), ": the actuator file says nothing about the drives' mass, so the model uses the URDF's link masses as drawn. ",
    "To try a lighter or heavier drive, fill both (Load preset fills drive kg; URDF has this fills URDF kg with the motor the URDF was drawn with): the model then adds the difference at the joint.") : null;
  const out = [editable ? actPresetBar(A, robot, d, actRedraw) : null, t, massNote, bar].filter(Boolean);
  if (A.controller_gains) out.push(h("div", { class: "hint warn" }, "the controller sends its own kp, kd with each command (controller.kp, kd in the config): they override the gains above. Take them out of the config."));
  return out;
}

// (the Control tab's jump bar: guide.js, with every other tab's)


// a pad to drag the disturbance with: the arrow's tip is the force in the plane shown (the third component stays as typed); the fields, and the Drive architecture, follow
const PAD = { plane: localStorage.getItem("ws.pad.plane") || "xz", max: +(localStorage.getItem("ws.pad.max") || 50), drag: false };
function padDraw() {
  const host = $("#ds-pad"); if (!host) return;
  const [a, b] = PAD.plane.split(""), val = (c) => Number(($("#ds-f" + c) || {}).value) || 0;
  const W = 240, H = 170, cx = W / 2, cy = H / 2, R = 72, ns = "http://www.w3.org/2000/svg";
  const mk = (tag, at, text) => { const e = document.createElementNS(ns, tag); for (const k in at) e.setAttribute(k, at[k]); if (text) e.textContent = text; return e; };
  // horizontal: a, vertical: b (up is positive, except the plane xy: y up on the page)
  const px = cx + val(a) / PAD.max * R, py = cy - val(b) / PAD.max * R;
  const svg = mk("svg", { viewBox: `0 0 ${W} ${H}`, width: "240", style: "touch-action:none;cursor:crosshair;display:block" });
  svg.append(mk("circle", { cx, cy, r: R, fill: "none", stroke: "currentColor", opacity: ".2" }), mk("circle", { cx, cy, r: R / 2, fill: "none", stroke: "currentColor", opacity: ".12" }),
    mk("line", { x1: cx - R, x2: cx + R, y1: cy, y2: cy, stroke: "currentColor", opacity: ".2" }), mk("line", { x1: cx, x2: cx, y1: cy - R, y2: cy + R, stroke: "currentColor", opacity: ".2" }),
    mk("text", { x: cx + R + 4, y: cy + 3, "font-size": 10, fill: "currentColor" }, a), mk("text", { x: cx - 3, y: cy - R - 3, "font-size": 10, fill: "currentColor" }, b),
    mk("line", { x1: cx, y1: cy, x2: px, y2: py, stroke: "#dc2626", "stroke-width": 2.5 }), mk("circle", { cx: px, cy: py, r: 7, fill: "#dc2626", stroke: "#fff", "stroke-width": 2, style: "cursor:grab" }));
  const set = (ev) => {
    const r = svg.getBoundingClientRect(), k = W / r.width, x = (ev.clientX - r.left) * k, y = (ev.clientY - r.top) * k;
    let u = (x - cx) / R * PAD.max, v = -(y - cy) / R * PAD.max;
    const m = Math.hypot(u, v); if (m > PAD.max) { u *= PAD.max / m; v *= PAD.max / m; }
    $("#ds-f" + a).value = String(Math.round(u * 10) / 10); $("#ds-f" + b).value = String(Math.round(v * 10) / 10);
    padDraw(); dsQuick();
    if (typeof daRun === "function") daRun(true);
  };
  svg.addEventListener("pointerdown", (ev) => { PAD.drag = true; svg.setPointerCapture(ev.pointerId); set(ev); });
  svg.addEventListener("pointermove", (ev) => { if (PAD.drag) set(ev); });
  svg.addEventListener("pointerup", () => { PAD.drag = false; });
  const plane = h("span", { class: "seg small" }, ...["xz", "xy", "yz"].map((p) => h("button", { class: PAD.plane === p ? "active" : "", title: p === "xz" ? "the side view: x across, z up" : p === "xy" ? "from above: x across, y up" : "the front: y across, z up", onclick: () => { PAD.plane = p; localStorage.setItem("ws.pad.plane", p); padDraw(); } }, p)));
  const mx = h("input", { class: "num tiny", type: "number", min: "1", step: "any", value: String(PAD.max), title: "the force at the circle's edge, N", onchange: (ev) => { PAD.max = Math.max(1, Number(ev.target.value) || 50); localStorage.setItem("ws.pad.max", PAD.max); padDraw(); } });
  host.replaceChildren(h("div", { class: "hint" }, "drag the red dot to set the force · plane ", plane, " · edge ", mx, " N · ", `|F| ${Math.hypot(val("x"), val("y"), val("z")).toFixed(1)} N`), svg);
}
// the push in words and in two clicks: a direction, then how hard (the x y z fields below are the same numbers, for any other direction)
const DS_DIRS = [["↓ down", [0, 0, -1], "like a weight on the tool"], ["↑ up", [0, 0, 1], "lifting the tool"], ["→ +x", [1, 0, 0], "along the world x axis"], ["← −x", [-1, 0, 0], ""], ["+y", [0, 1, 0], ""], ["−y", [0, -1, 0], ""]];
function dsVec(p) { return ["x", "y", "z"].map((c) => Number(($(`#ds-${p}${c}`) || {}).value) || 0); }
function dsWords(f, t) {   // the force and torque in words
  const m = Math.hypot(...f), mt = Math.hypot(...t), out = [];
  if (m > 1e-9) { const d = DS_DIRS.find(([, u]) => u.every((x, i) => Math.abs(x - f[i] / m) < 1e-6));
    const hz = Math.hypot(f[0], f[1]), el = Math.atan2(f[2], hz) * 180 / Math.PI;
    out.push(`a ${m.toFixed(1)} N push ${d ? d[0].replace(/^\S+\s/, "") : el > 5 ? `${el.toFixed(0)}° up from level` : el < -5 ? `${(-el).toFixed(0)}° down from level` : "level"}`); }
  if (mt > 1e-9) { const ax = ["x", "y", "z"][t.map(Math.abs).indexOf(Math.max(...t.map(Math.abs)))]; out.push(`a ${mt.toFixed(1)} N·m twist${t.filter((x) => Math.abs(x) > 1e-9).length === 1 ? ` about ${t[["x", "y", "z"].indexOf(ax)] > 0 ? "+" : "−"}${ax}` : ""}`); }
  return out.length ? out.join(" and ") : "nothing: set a force or a torque";
}
const DS_MARK = { sig: "" };
function dsQuick() {
  // a row each for the force and the torque: a direction (buttons) and a size (one field); the x y z fields under it are the
  // same vector, for any other direction. One sentence under the card says the whole push in words
  const f = dsVec("f"), t = dsVec("t"), dur = Number(($("#ds-dur") || {}).value) || 0, link = ($("#ds-link") || {}).value || "the link";
  const row = (host, p, dirs, unit, dflt, step, after) => {
    if (!host) return;
    const v = dsVec(p), m = Math.hypot(...v), u = m > 1e-9 ? v.map((x) => x / m) : null;
    const set = (dir, mag) => { ["x", "y", "z"].forEach((c, i) => { $(`#ds-${p}${c}`).value = String(Math.round(dir[i] * mag * 100) / 100); }); dsQuick(); after(); };
    const size = h("input", { type: "number", class: "num tiny", min: "0", step, value: String(+m.toFixed(2)), title: `how hard, ${unit}: the direction kept`,
      onchange: (ev) => set(u || dirs[0][1], Math.max(0, +ev.target.value || 0)) });
    host.replaceChildren(h("div", { class: "row-actions" },
      h("span", { class: "seg small" }, ...dirs.map(([lab, d, tip]) => h("button", { class: u && d.every((x, i) => Math.abs(x - u[i]) < 1e-6) ? "active" : "", title: tip || lab, onclick: () => set(d, m > 1e-9 ? m : dflt) }, lab)),
        h("button", { class: u ? "" : "active", title: "none: zero", onclick: () => set([0, 0, 1], 0) }, "off")),
      size, h("span", { class: "hint" }, unit)));
  };
  const forceChanged = () => { padDraw(); if (typeof daRun === "function") daRun(true); };
  row($("#ds-quick"), "f", DS_DIRS, "N", 20, "1", forceChanged);
  row($("#ds-tquick"), "t", [["⟲ z", [0, 0, 1], "about +z: counter-clockwise seen from above"], ["⟳ z", [0, 0, -1], "about −z: clockwise seen from above"], ["+x", [1, 0, 0], "about +x (right hand)"],
    ["−x", [-1, 0, 0], "about −x"], ["+y", [0, 1, 0], "about +y (right hand)"], ["−y", [0, -1, 0], "about −y"]], "N·m", 2, "0.1", () => {});
  const P = dsVec("p"), at = Math.hypot(...P) > 1e-9 ? ` at [${P.join(", ")}] mm from its origin` : " at its origin";
  // the point of action in the 3D view: a red dot (and a line from the link's origin), sent when the link or the offset changes
  const T = tkState(), sig = T && T.selected && $("#ds-link") && $("#ds-link").value ? `${T.selected}|${$("#ds-link").value}|${P.join(",")}` : "";
  if (sig && DS_MARK.sig !== sig) { DS_MARK.sig = sig; act("tasks_point", { robot: T.selected, link: $("#ds-link").value, point: P.map((v) => v / 1000) }); }
  const say = $("#ds-say");
  const prof = ($("#ds-profile") || {}).value || "step", hz = +($("#ds-freq") || {}).value || 1;
  const shape = prof === "smooth" ? ", eased in and out (S-curve)" : prof === "sine" ? `, swinging +/− at ${hz} Hz` : prof === "sine_pos" ? `, pulsing 0 to full at ${hz} Hz` : "";
  if (say) say.replaceChildren(`${dsWords(f, t)} on ${link}${at}, ${dur > 0 ? `for ${dur} s` : "until stopped"}${shape}.`, h("span", { class: "hint" }, " For scale: 10 N is about a 1 kg weight; 1 N·m is 10 N on a 10 cm lever."));
}
document.addEventListener("DOMContentLoaded", () => {
  dsQuick();
  for (const id of ["ds-fx", "ds-fy", "ds-fz", "ds-tx", "ds-ty", "ds-tz", "ds-px", "ds-py", "ds-pz", "ds-dur", "ds-link"]) { const e = $("#" + id); if (e) e.addEventListener("change", dsQuick); }
  padDraw();
  for (const c of ["x", "y", "z"]) { const e = $("#ds-f" + c); if (e) e.addEventListener("change", () => { if (!PAD.drag) padDraw(); }); }
});

// the Disturb card's direction: the force and torque hints say which frame the numbers are in
document.addEventListener("DOMContentLoaded", () => {
  const f = $("#ds-frame");
  if (!f) return;
  const say = () => { const link = f.value === "link"; document.querySelectorAll(".ds-fhint").forEach((e, i) => { e.textContent = (i === 0 ? "N, " : "N·m, ") + (link ? "the link's own axes (turning with it)" : i === 0 ? "world frame (z up)" : "world frame"); }); };
  f.addEventListener("change", say);
  say();
});

function dsTool() {   // the Disturb card aimed at the controller's tool (its link), so a push from a control mode's help lands there
  const sel = $("#ds-link"), ed = typeof edState === "function" ? edState() : null, tip = ed && ed.tip;
  if (sel && tip && [...sel.options].some((o) => o.value === tip)) { sel.value = tip; sel.dispatchEvent(new Event("change")); }
}
