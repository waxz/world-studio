// World Studio: the Tasks tab. A robot's nodes take task requests (robotnode/tasks.py): control tasks, one at a time
// (hold, home, teleop, replay: a new one stops the one running) and tasks alongside (disturb on the runner, record on
// the controller); their tables say how each goes. Uses app.js's helpers; the teleop controls (app.js) and the replay
// editor (replay.js) live in this tab.
"use strict";

const TK = { kind: "hold", side: "disturb", home: {} };
const tkState = () => st() && st().tasks;
const tkRobot = () => tkState() && tkState().robots[tkState().selected];
const edState = () => st() && st().replay && st().replay[tkState().selected];
const STATE_PILL = { pending: "mid", running: "mid", done: "good", stopped: "neutral", error: "bad" };

function renderTasks() {
  const T = tkState();
  if (!T) return;
  const names = Object.keys(T.robots);
  const sel = $("#tk-robot");
  if (sel.dataset.sig !== names.join()) { sel.replaceChildren(...names.map((n) => h("option", { value: n }, n))); sel.dataset.sig = names.join(); }
  sel.value = T.selected;
  for (const b of $$("#tk-kind button")) b.classList.toggle("active", b.dataset.kind === TK.kind);
  for (const k of ["hold", "home", "teleop", "replay"]) $(`#tk-ed-${k}`).classList.toggle("hidden", k !== TK.kind);
  for (const b of $$("#tk-side button")) b.classList.toggle("active", b.dataset.side === TK.side);
  $("#tk-ed-disturb").classList.toggle("hidden", TK.side !== "disturb");
  $("#tk-ed-record").classList.toggle("hidden", TK.side !== "record");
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
}

function renderTasksLive() {
  const T = tkState(), r = tkRobot();
  if (!r) return;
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
  const rows = r.tasks;
  const tsig = rows.map((x) => [x.id, x.state, x.phase, x.message, x.result && x.result.samples].join("|")).join(",");
  if ($("#tk-table").dataset.sig === tsig) {
    for (const x of rows) { const el = document.querySelector(`#tk-table [data-prog="${x.id}"]`); if (el) el.textContent = pct(x) === null ? "" : `${pct(x)} %`; }
  } else {
  $("#tk-table").dataset.sig = tsig;
  $("#tk-table").replaceChildren(rows.length ? h("table", { class: "t" },
    h("tr", {}, ...["id", "kind", "node", "state", "phase", "progress", "message", ""].map((x) => h("th", {}, x))),
    ...rows.map((x) => h("tr", {},
      h("td", { class: "mono" }, x.id), h("td", {}, x.kind + (x.exclusive ? "" : " ·")), h("td", {}, x.node),
      h("td", {}, h("span", { class: "pill " + (STATE_PILL[x.state] || "neutral") }, x.state)), h("td", {}, x.phase || ""),
      h("td", { "data-prog": x.id }, pct(x) === null ? "" : `${pct(x)} %`),
      h("td", { style: "white-space:normal; max-width:260px" }, x.message || "" , x.result && x.result.samples ? ` (${x.result.samples} samples)` : ""),
      h("td", {}, ["pending", "running"].includes(x.state) ? h("button", { class: "btn small", onclick: () => act("tasks_stop", { robot: T.selected, id: x.id }) }, "Stop")
        : (["record", "replay"].includes(x.kind) && x.result && x.result.samples ? h("button", { class: "btn small ghost", onclick: () => openRecording(T.selected, String(x.id)) }, "Monitor") : null))))) :
    h("div", { class: "empty" }, "No tasks yet."));
  }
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
  if (TK.kind === "replay") body = { robot: T.selected, kind: "replay", design: designJSON() };
  if (TK.kind === "teleop") body.params = { frame: $("#tp-frame").value };
  const res = await act("tasks_start", body);
  if (res.ok) toast("info", `task ${res.id}: ${TK.kind}` + (res.count ? ` (${res.count} waypoints)` : ""));
}

async function startSide() {
  const T = tkState();
  const num = (id) => (($(id).value || "").trim() === "" ? null : +$(id).value);
  let params;
  if (TK.side === "disturb") {
    params = { link: $("#ds-link").value, force: ["x", "y", "z"].map((a) => +$(`#ds-f${a}`).value || 0),
      torque: ["x", "y", "z"].map((a) => +$(`#ds-t${a}`).value || 0), duration: num("#ds-dur"), ramp: num("#ds-ramp") || 0 };
  } else params = { duration: num("#rc-dur") };
  const res = await act("tasks_start", { robot: T.selected, kind: TK.side, params });
  if (res.ok) toast("info", `task ${res.id}: ${TK.side}`);
}

function tasksLive(T) {
  if (!T || !st()) return;
  st().tasks = T;
  if (S.tab === "tasks") { renderTasksLive(); renderTeleop(); }
}

function wireTasks() {
  $("#tk-robot").addEventListener("change", async (ev) => {
    if (tpBlank) tpBlank();
    await act("tasks_select", { robot: ev.target.value });
  });
  $$("#tk-kind button").forEach((b) => b.addEventListener("click", () => { TK.kind = b.dataset.kind; renderTasks(); if (TK.kind === "replay") drawPreview(); }));
  $$("#tk-side button").forEach((b) => b.addEventListener("click", () => { TK.side = b.dataset.side; renderTasks(); }));
  $("#tk-start").addEventListener("click", startControl);
  $("#tk-side-start").addEventListener("click", startSide);
  $("#hm-robot").addEventListener("click", () => { const ed = edState(); if (!ed.q) return toast("error", "no state from the robot"); TK.home[tkState().selected] = [...ed.q]; buildHome(); });
  $("#hm-config").addEventListener("click", () => { TK.home[tkState().selected] = [...edState().home]; buildHome(); });
  $("#hm-show").addEventListener("click", () => act("replay_ghost", { robot: tkState().selected, q: TK.home[tkState().selected] }));
}

wireTasks();
if (st()) renderTasks();
