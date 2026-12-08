// World Studio: the Monitor tab. A robot's joints live (app.js's plots: commanded and measured angle, speed,
// torque), a record task to start and stop, and the recordings (record and replay tasks, every control step): each
// plotted, sliced (drag over a plot, or type from and to), saved as a recording of its own, exported.
"use strict";

const MN = { rec: null, data: null, drag: null, loadedSamples: null, link: null, recDur: "" };
const mnState = () => st() && st().monitor;
const mnRobotName = () => mnState() && mnState().selected;
const mnRecs = () => (mnState() && mnState().robots[mnRobotName()] ? mnState().robots[mnRobotName()].recordings : []);
const mnRec = () => mnRecs().find((x) => x.id === MN.rec);

function renderMonitor() {
  const M = mnState();
  if (!M) return;
  $("#mn-who").textContent = `${M.selected}: per joint, commanded (dashed) and measured`;
  plotsFor(M.selected);
  const r = M.robots[M.selected], chips = $("#mn-joints");
  if (r && chips.dataset.sig !== M.selected + [...TP.hide].join()) {  // the joints shown: a chip each
    chips.dataset.sig = M.selected + [...TP.hide].join();
    chips.replaceChildren(...r.joints.map((j) => h("span", { class: "chip" + (TP.hide.has(j) ? "" : " active"), title: TP.hide.has(j) ? "show its plots" : "hide its plots",
      onclick: () => { TP.hide.has(j) ? TP.hide.delete(j) : TP.hide.add(j); rebuildPlots(); renderMonitor(); } }, j)),
    h("span", { class: "chip", onclick: () => { TP.hide.clear(); rebuildPlots(); renderMonitor(); } }, "all"));
  }
  renderMonitorLive();
}

function recordTask() {  // the record task running on the robot, if any
  const T = st() && st().tasks && st().tasks.robots[mnRobotName()];
  return T ? T.tasks.find((x) => x.kind === "record" && ["pending", "running"].includes(x.state)) : null;
}

function renderMonitorLive() {
  const ln = MN.link;
  $("#mn-link").textContent = ln ? (ln.connected && ln.t !== null ? `${ln.rate.toFixed(0)} states/s · t ${ln.t.toFixed(2)} s${ln.missed ? ` · missed ${ln.missed}` : ""}` : "no runner") : "";
  const rt = recordTask();
  const b = $("#mn-rec");
  b.textContent = rt ? `■ Stop recording (task ${rt.id})` : MN.recDur ? `● Record ${MN.recDur} s` : "● Record";
  for (const x of $$("#mn-rec-dur button")) { x.classList.toggle("active", x.dataset.d === MN.recDur); x.disabled = !!rt; }
  b.classList.toggle("danger", !!rt);
  const tc = $("#tab-mn");
  tc.textContent = rt ? "●" : ""; tc.className = "count" + (rt ? " err" : "");
  renderRecList();
  renderSelected();
}

function renderRecList() {
  const recs = mnRecs();
  const sig = mnRobotName() + "|" + MN.rec + "|" + recs.map((x) => x.id + x.name + (x.torque ? "" : "n")).join(",");
  const count = (x) => `${x.samples} samples · ${x.duration.toFixed(2)} s`;
  if ($("#mn-recs").dataset.sig === sig) {
    for (const x of recs) { const el = document.querySelector(`#mn-recs [data-rec="${CSS.escape(x.id)}"] .cnt`); if (el) el.textContent = count(x); }
    return;
  }
  $("#mn-recs").dataset.sig = sig;
  $("#mn-recs").replaceChildren(...(recs.length ? recs.map((x) => h("div", { "data-rec": x.id,
    class: "rp-rec" + (MN.rec === x.id ? " selected" : ""), onclick: () => selectRec(x.id) },
    h("span", { class: "name" }, x.name), h("span", { class: "pill neutral" }, x.source === "slice" ? "slice" : x.kind || "…"),
    h("span", { class: "hint" }, new Date(x.started * 1000).toLocaleTimeString()),
    x.samples && !x.torque ? h("span", { class: "pill mid", title: "the robot reports no torque (NaN): no torque sensor" }, "no torque") : null,
    h("span", { class: "meta cnt" }, count(x)))) : [h("div", { class: "empty" }, "No recordings yet: Record, or run a replay task.")]));
}

function selectRec(id) { MN.rec = id; MN.data = null; MN.loadedSamples = null; renderMonitorLive(); loadRecData(); }

function renderSelected() {
  const x = mnRec();
  $("#mn-sel").classList.toggle("hidden", !x);
  if (!x) return;
  const fill = (id, v) => { const el = $(id); if (document.activeElement !== el) el.value = v; };
  fill("#mn-name", x.name);
  fill("#mn-t0", x.slice ? x.slice[0].toFixed(3) : "");
  fill("#mn-t1", x.slice ? x.slice[1].toFixed(3) : "");
  $("#mn-slice-info").textContent = x.slice ? `${(x.slice[1] - x.slice[0]).toFixed(3)} s of ${x.duration.toFixed(2)} s` : `all ${x.duration.toFixed(2)} s`;
  $("#mn-replay-part").disabled = !x.phases.includes("replay");
  for (const [id, fmt] of [["#mn-csv", "csv"], ["#mn-json", "json"], ["#mn-npz", "npz"]]) {
    $(id).href = `/api/export?robot=${encodeURIComponent(mnRobotName())}&id=${encodeURIComponent(x.id)}&format=${fmt}`;
  }
  if (MN.loadedSamples !== x.samples) loadRecSoon();
}

let mnTimer = null;
function loadRecSoon() { if (!mnTimer) mnTimer = setTimeout(() => { mnTimer = null; loadRecData(); }, 600); }

async function loadRecData() {
  const x = mnRec();
  if (!x) return;
  const res = await api("/api/monitor_data", { robot: mnRobotName(), id: x.id });
  if (!res.ok) { MN.data = null; $("#rp-rplots").replaceChildren(h("div", { class: "empty" }, res.error || "")); return; }
  MN.data = res; MN.loadedSamples = x.samples;
  if ($("#rp-rplots").dataset.sig !== mnRobotName() + res.joints.join()) buildRecPlots(res);
  drawRec();
}

function buildRecPlots(d) {
  const r = st().teleop.robots.find((x) => x.name === mnRobotName());
  const svgLine = (color, dash) => { const s = document.createElementNS("http://www.w3.org/2000/svg", "svg"); s.setAttribute("width", "22"); s.setAttribute("height", "8");
    const l = document.createElementNS("http://www.w3.org/2000/svg", "line"); l.setAttribute("x1", "1"); l.setAttribute("x2", "21"); l.setAttribute("y1", "4"); l.setAttribute("y2", "4");
    l.setAttribute("stroke", color); l.setAttribute("stroke-width", "2"); if (dash) l.setAttribute("stroke-dasharray", "5 3"); s.append(l); return s; };
  $("#rp-legend").replaceChildren(h("span", {}, svgLine(SERIES.meas, false), "measured"), h("span", {}, svgLine(SERIES.cmd, true), "commanded (torque: feed-forward)"),
    h("span", { class: "hint" }, "the slice shaded: drag over a plot to set it"));
  const kids = [h("span"), ...["position", "velocity", "torque"].map((x) => h("span", { class: "hd" }, x))];
  d.joints.forEach((j, i) => {
    kids.push(h("span", { class: "jn", title: j }, j));
    for (const q of ["q", "dq", "tau"]) {
      const c = h("canvas", { "data-rj": i, "data-rq": q, "data-pr": r && r.prismatic[i] ? 1 : 0 });
      c.addEventListener("mousedown", (ev) => { MN.drag = { c, x0: xAt(c, ev), x1: xAt(c, ev) }; });
      c.addEventListener("mousemove", (ev) => { if (MN.drag && MN.drag.c === c) { MN.drag.x1 = xAt(c, ev); drawRec(); } });
      kids.push(c);
    }
  });
  $("#rp-rplots").replaceChildren(...kids);
  $("#rp-rplots").dataset.sig = mnRobotName() + d.joints.join();
}

function xAt(c, ev) {
  const m = c._map, rect = c.getBoundingClientRect();
  return m ? Math.min(Math.max(m.t0 + ((ev.clientX - rect.left - m.L) / (m.R - m.L)) * (m.t1 - m.t0), m.t0), m.t1) : 0;
}

function drawRec() {
  const d = MN.data, x = mnRec();
  if (!d || !x || S.tab !== "monitor") return;
  const css = getComputedStyle(document.documentElement);
  const ink = { grid: css.getPropertyValue("--line").trim(), text: css.getPropertyValue("--muted").trim(), cross: css.getPropertyValue("--line-hover").trim() };
  const X = d.x, t0 = X[0], t1 = X[X.length - 1];
  const cmdOf = { q: "q_cmd", dq: "dq_cmd", tau: "tau_ff" };
  const band = MN.drag ? [Math.min(MN.drag.x0, MN.drag.x1), Math.max(MN.drag.x0, MN.drag.x1)] : x.slice;
  for (const c of document.querySelectorAll("#rp-rplots canvas")) {
    const i = +c.dataset.rj, q = c.dataset.rq, pr = c.dataset.pr === "1", k = q === "tau" ? 1 : pr ? 1000 : DEG;
    const pick = (arr) => arr.map((row, n) => [X[n], row && row[i] !== null ? row[i] * k : null]).filter((p) => p[1] !== null);
    const unit = q === "tau" ? (pr ? "N" : "N m") : (pr ? "mm" : "°") + (q === "dq" ? "/s" : "");
    const saved = TP.hoverT; TP.hoverT = null;
    drawChart(c, [{ pts: pick(d[cmdOf[q]]), color: SERIES.cmd, dash: true }, { pts: pick(d[q]), color: SERIES.meas, dash: false }], t0, t1, unit, ink);
    TP.hoverT = saved;
    if (band && c._map) {  // the slice, shaded
      const g = c.getContext("2d"), m = c._map;
      g.fillStyle = "rgba(37, 99, 235, 0.13)";
      g.fillRect(m.X(band[0]), 0, Math.max(m.X(band[1]) - m.X(band[0]), 1), c.clientHeight);
    }
  }
}

async function setSlice(t0, t1) {
  const x = mnRec();
  if (!x) return;
  const res = await act("monitor_slice", { robot: mnRobotName(), id: x.id, t0, t1 });
  if (res.ok) { x.slice = res.slice; renderSelected(); drawRec(); }
}

function recordingsLive(R) {
  if (!R || !st() || !st().monitor) return;
  for (const [n, v] of Object.entries(R)) if (st().monitor.robots[n]) st().monitor.robots[n].recordings = v.recordings;
  if (S.tab === "monitor") renderMonitorLive();
}

function openRecording(robot, id) {
  openTab("monitor");
  selectRobot(robot).then(() => { st().monitor.selected = robot; renderMonitor(); selectRec(id); });
}

function wireMonitor() {
  $$("#mn-rec-dur button").forEach((b) => b.addEventListener("click", () => { MN.recDur = b.dataset.d; renderMonitorLive(); }));
  $$("#mn-quant button").forEach((b) => b.addEventListener("click", () => {
    if (TP.quant.has(b.dataset.q) && TP.quant.size === 1) return;  // at least one column
    TP.quant.has(b.dataset.q) ? TP.quant.delete(b.dataset.q) : TP.quant.add(b.dataset.q);
    b.classList.toggle("active", TP.quant.has(b.dataset.q));
    rebuildPlots();
  }));
  $("#mn-pause").addEventListener("click", (ev) => {
    TP.paused = !TP.paused;
    TP.frozenEnd = TP.paused ? tEnd() : null;
    ev.target.textContent = TP.paused ? "▶ Resume" : "❚❚ Pause";
    ev.target.classList.toggle("playing", TP.paused);
    drawPlots(true);
  });
  $("#mn-rec").addEventListener("click", async () => {
    const rt = recordTask();
    if (rt) return act("tasks_stop", { robot: mnRobotName(), id: rt.id });
    const res = await act("tasks_start", { robot: mnRobotName(), kind: "record", params: MN.recDur ? { duration: +MN.recDur } : {} });
    if (res.ok) { MN.rec = String(res.id); toast("info", `recording: task ${res.id}`); }
  });
  window.addEventListener("mouseup", () => {
    if (!MN.drag) return;
    const a = Math.min(MN.drag.x0, MN.drag.x1), b = Math.max(MN.drag.x0, MN.drag.x1);
    MN.drag = null;
    if (b - a > 1e-3) setSlice(a, b); else drawRec();
  });
  for (const id of ["#mn-t0", "#mn-t1"]) $(id).addEventListener("change", () => {
    const a = $("#mn-t0").value.trim(), b = $("#mn-t1").value.trim();
    setSlice(a === "" ? null : +a, b === "" ? null : +b);
  });
  $("#mn-reset").addEventListener("click", () => setSlice(null, null));
  $("#mn-replay-part").addEventListener("click", () => {
    const d = MN.data;
    if (!d) return;
    const xs = d.x.filter((_, n) => d.phase[n] === "replay");
    if (xs.length) setSlice(xs[0], xs[xs.length - 1]);
  });
  $("#mn-save").addEventListener("click", async () => {
    const x = mnRec();
    const res = await act("monitor_save_slice", { robot: mnRobotName(), id: x.id });
    if (res.ok) { toast("info", "the slice saved as a recording"); selectRec(res.id); }
  });
  $("#mn-del").addEventListener("click", async () => {
    const x = mnRec();
    if (!x || !confirm(`Delete the recording "${x.name}"?`)) return;
    const res = await act("monitor_delete", { robot: mnRobotName(), id: x.id });
    if (res.ok) { MN.rec = null; MN.data = null; renderMonitorLive(); }
  });
  $("#mn-name").addEventListener("change", (ev) => act("monitor_rename", { robot: mnRobotName(), id: MN.rec, name: ev.target.value }));
  window.addEventListener("resize", drawRec);
}

// the link line comes with the live events (app.js keeps the plot samples)
const _plotsLive = plotsLive;
plotsLive = function (ev) { if (ev) { MN.link = ev.link; if (S.tab === "monitor") renderMonitorLive(); } _plotsLive(ev); };  // eslint-disable-line no-global-assign

wireMonitor();
if (st()) renderMonitor();
