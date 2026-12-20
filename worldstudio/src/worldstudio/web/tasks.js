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
  $("#tk-who").textContent = `${T.selected}: its controller and runner`;
  for (const b of $$("#tk-kind button")) b.classList.toggle("active", b.dataset.kind === TK.kind);
  for (const k of ["hold", "home", "teleop", "replay"]) $(`#tk-ed-${k}`).classList.toggle("hidden", k !== TK.kind);
  const ed = edState();
  if (ed) {
    if ($("#hm-joints").dataset.robot !== T.selected) buildHome();
    const links = $("#ds-link");
    if (links.dataset.robot !== T.selected) {
      links.replaceChildren(...ed.links.map((l) => h("option", { value: l, selected: l === ed.tip ? true : null }, l + (l === ed.tip ? " (tip)" : ""))));
      links.dataset.robot = T.selected;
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
  $("#tk-start-note").textContent = KIND_SAYS[TK.kind] + (c && c.kind !== TK.kind ? `. Starting it stops the ${c.kind} task (${c.id}).`
    : c && c.kind === TK.kind ? `. A ${c.kind} task runs (${c.id}): a new one replaces it.` : ".");
}

function renderTasksLive() {
  const T = tkState(), r = tkRobot();
  if (!r) return;
  renderStartNote();
  const node = (n, label, kind) => h("span", { class: "pill " + (r.nodes[n].up ? "good" : "neutral"), title: r.nodes[n].up ? `its task table came` : "no task table: is it running?" },
    `${label} ${r.nodes[n].up ? "up" : "down"} · ${kind}`);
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
    c.message ? h("span", { class: "hint" }, c.message) : null,
    h("button", { class: "btn small danger", style: "margin-left:auto", onclick: () => act("tasks_stop", { robot: T.selected, id: c.id }) }, "Stop"),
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

async function startSide() {
  const T = tkState();
  const num = (id) => (($(id).value || "").trim() === "" ? null : +$(id).value);
  let params;
  {
    params = { link: $("#ds-link").value, force: ["x", "y", "z"].map((a) => +$(`#ds-f${a}`).value || 0),
      torque: ["x", "y", "z"].map((a) => +$(`#ds-t${a}`).value || 0), duration: num("#ds-dur"), ramp: num("#ds-ramp") || 0 };
  }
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
function actuatorTable(A, robot, edit = false) {   // edit: the Drives card (Control tab); the Model card shows it read-only
  const d = (ACT.draft[robot] = ACT.draft[robot] || {}), editable = !!A.file && edit, n = A.joints.length;
  const val = (k, i, j) => (d[k] && d[k][i] !== undefined ? d[k][i] : j[k]);
  const cur = (k) => A.joints.map((j, i) => Number(val(k, i, j)));
  const ratioOf = (i) => { const j = A.joints[i], J = (j.j_link || 0) + cur("armature")[i]; return J > 0 ? cur("kd")[i] * A.dt / J : null; };
  const ratios = [], paint = (i) => {
    const r = ratioOf(i), el = ratios[i];
    el.textContent = r === null ? "–" : r.toFixed(2);
    el.className = "mono" + (!A.explicit || r === null ? "" : r > A.limit * 1.5 ? " sf-bad" : r > A.limit * 1.05 ? " sf-warn" : " sf-ok");
    el.title = A.explicit ? `kd dt / (link inertia ${A.joints[i].j_link === null ? "?" : A.joints[i].j_link} + armature): stable below about ${A.limit}` : "an implicit drive: the solver does the PD, no limit";
  };
  const inp = (k, i, j) => !editable ? h("span", { class: "mono" }, actNum(val(k, i, j))) : h("input", { type: "number", step: "any", min: "0", value: String(+Number(val(k, i, j)).toPrecision(4)),
    class: "num tiny cell" + (d[k] && d[k][i] !== undefined ? " changed" : ""),
    onchange: (ev) => { (d[k] = d[k] || {})[i] = Number(ev.target.value); ev.target.classList.add("changed"); paint(i); } });
  const rows = A.joints.map((j, i) => {
    ratios[i] = h("td", { class: "mono" });
    return h("tr", {}, h("td", { title: j.name }, j.name.replace(/_joint$/, "")), h("td", {}, inp("kp", i, j)), h("td", {}, inp("kd", i, j)), h("td", {}, inp("armature", i, j)),
      h("td", { class: "mono", title: "the links' own inertia at the pose where the joint is lightest" }, j.j_link === null || j.j_link === undefined ? "–" : String(+Number(j.j_link).toPrecision(3))), ratios[i]);
  });
  const t = h("table", { class: "t compact" },
    h("tr", {}, ...[["joint", ""], ["kp", "position gain, N m/rad"], ["kd", "velocity (damping) gain, N m s/rad"], ["armature", "the motor's rotor inertia at the joint, kg m²"],
      ["J link", "the links' own inertia at the pose where the joint is lightest, kg m²"],
      ["kd·dt / J", `kd dt / (link inertia + armature): an explicit PD shakes above about ${A.limit}. Green: stable; amber: marginal; red: it will shake`]].map(([x, tip]) => h("th", { title: tip }, x))),
    ...rows);
  rows.forEach((_, i) => paint(i));
  const post = async (name, body) => { const r = await act(name, body); return r && r.ok !== false ? r : null; };
  const body = () => ({ kp: cur("kp"), kd: cur("kd"), armature: cur("armature"), delay_steps: delayIn ? Number(delayIn.value) : undefined });
  const delayIn = editable && A.explicit ? h("input", { class: "num tiny", type: "number", min: "0", step: "1", value: String(A.delay_steps), style: "width:3.5em" }) : null;
  const runners = () => ((S.live && S.live.nodes && S.live.nodes.nodes) || []).filter((x) => x.name.startsWith("runner") && x.name.endsWith(" " + robot)).map((x) => x.name);
  const bar = editable ? h("div", { class: "row-actions" },
    ...(delayIn ? [h("span", { class: "hint" }, "torque delay (steps)"), delayIn] : []),
    h("button", { class: "btn small", title: "lower kd to what the inertia bears (kd dt / J at the target) and kp to match: from the links' inertia and the armature as set here",
      onclick: async () => { const r = await post("actuator_suggest", { ...body(), delay_steps: delayIn ? Number(delayIn.value) : A.delay_steps });
        if (r) { d.kp = {}; d.kd = {}; r.kp.forEach((x, i) => { d.kp[i] = x; d.kd[i] = r.kd[i]; }); actRedraw(); toast("info", "gains from the inertia: review, then Save"); } } }, "Suggest from inertia"),
    h("button", { class: "btn small primary", title: "write kp, kd, armature and the delay into the actuator file; the runner reads it when it starts",
      onclick: async () => { const r = await post("actuator_save", body()); if (r) { ACT.draft[robot] = {}; toast("ok", `saved to ${r.saved.split(/[\\/]/).pop()}: restart the runner to use it`); } } }, "Save"),
    h("button", { class: "btn small", title: "Save, then restart this robot's runner node",
      onclick: async () => { const r = await post("actuator_save", body()); if (!r) return; ACT.draft[robot] = {};
        const names = runners(); if (names.length) await act("nodes_restart", { names }); else toast("info", "saved; no runner node of this robot is running here"); } }, "Save and restart runner"),
    h("button", { class: "btn small ghost", onclick: () => { ACT.draft[robot] = {}; actRedraw(); } }, "Revert"),
    h("span", { class: "hint" }, `file: ${A.file.split(/[\\/]/).pop()}`)) : h("div", { class: "hint" }, edit ? "this actuator is written in the robot's config, not a file of its own: edit it in the Config tab" : "edit these in the Drives card below the Load check (Control tab)");
  const out = [t, bar];
  if (A.controller_gains) out.push(h("div", { class: "hint warn" }, "the controller sends its own kp, kd with each command (controller.kp, kd in the config): they override the gains above. Take them out of the config."));
  return out;
}

// the Control tab's jump bar: scroll to a card, opening it if it is collapsed
document.addEventListener("click", (ev) => {
  const b = ev.target.closest && ev.target.closest("#ctl-nav button");
  if (!b) return;
  const card = document.getElementById(b.dataset.go);
  if (!card) return;
  if (card.classList.contains("collapsed")) { const t = card.querySelector(".card-title"); if (t) t.click(); }
  card.scrollIntoView({ behavior: "smooth", block: "start" });
  document.querySelectorAll("#ctl-nav button").forEach((x) => x.classList.toggle("on", x === b));
});
