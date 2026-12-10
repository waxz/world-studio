// World Studio: the live plots (a window over the 3D view, whichever tab is open: app.js draws them), recording
// (what to keep: the joints' position, velocity, torque, the command, the target, the sensors; the Monitor tab's Record
// and the toolbar's ● Rec), and the recordings (record and replay tasks, every control step): each plotted, sliced
// (drag over a plot, or type from and to), looked at closer (⤢: a large view to zoom in), saved, exported.
"use strict";

const CHANNELS = [["position", "position"], ["velocity", "velocity"], ["torque", "torque"], ["command", "joint command"],
  ["target", "teleop target"], ["sensors", "sensors"]];
const MN = { rec: null, data: null, drag: null, loadedSamples: null, link: null, recDur: "",
  channels: new Set(JSON.parse(localStorage.getItem("ws.channels") || "null") || CHANNELS.map((c) => c[0])) };
const mnState = () => st() && st().monitor;
const mnRobotName = () => mnState() && mnState().selected;
const mnRecs = () => (mnState() && mnState().robots[mnRobotName()] ? mnState().robots[mnRobotName()].recordings : []);
const mnRec = () => mnRecs().find((x) => x.id === MN.rec);
const sensorsOf = (name) => { const r = robotCard(name); return (r && r.sensors) || []; };
const liveOn = () => !$("#live-float").classList.contains("hidden") && !$("#live-float").classList.contains("folded");

function renderMonitor() {
  const M = mnState();
  if (!M) return;
  $("#mn-who").textContent = `${M.selected} · commanded (dashed) and measured`;
  plotsFor(M.selected);
  const r = M.robots[M.selected], chips = $("#mn-joints");
  if (r && chips.dataset.sig !== M.selected + [...TP.hide].join()) {  // the joints shown: a chip each
    chips.dataset.sig = M.selected + [...TP.hide].join();
    chips.replaceChildren(...r.joints.map((j) => h("span", { class: "chip" + (TP.hide.has(j) ? "" : " active"), title: TP.hide.has(j) ? "show its plots" : "hide its plots",
      onclick: () => { TP.hide.has(j) ? TP.hide.delete(j) : TP.hide.add(j); rebuildPlots(); renderMonitor(); } }, j)),
    h("span", { class: "chip", onclick: () => { TP.hide.clear(); rebuildPlots(); renderMonitor(); } }, "all"));
  }
  renderChannels();
  renderMonitorLive();
}

// ---- what a recording keeps ----
function recChannels() {
  const ss = sensorsOf(mnRobotName());
  return CHANNELS.map((c) => c[0]).filter((c) => MN.channels.has(c) && (c !== "sensors" || ss.length));
}

function renderChannels() {
  const ss = sensorsOf(mnRobotName());
  const sig = mnRobotName() + [...MN.channels].join() + ss.length + (mnState().robots[mnRobotName()] || { joints: [] }).joints.length;
  const box = $("#mn-channels");
  const rb = $("#mn-rec-robot"), rn = st().monitor ? Object.keys(st().monitor.robots) : [];
  if (rb && rb.dataset.sig !== rn.join()) {
    rb.dataset.sig = rn.join();
    rb.replaceChildren(...rn.map((n) => h("option", { value: n }, n)));
    rb.onchange = (e) => selectRobot(e.target.value);
  }
  if (rb) rb.value = mnRobotName();
  $("#mn-rec-who").textContent = "every control step, by its controller";
  if (box.dataset.sig === sig) return;
  box.dataset.sig = sig;
  const R = mnState().robots[mnRobotName()], nj = R ? R.joints.length : 0;
  const what = { position: `${nj} joints, measured`, velocity: `${nj} joints`, torque: `${nj} joints (when the controller reports it)`,
    command: `${nj} joints, what the controller asked`, target: "the teleop target pose", sensors: ss.length ? ss.map((x) => x.name).join(", ") : "none in this robot's config" };
  const save = () => { localStorage.setItem("ws.channels", JSON.stringify([...MN.channels])); box.dataset.sig = ""; renderChannels(); renderQuickRec(); };
  box.replaceChildren(h("div", { class: "row-actions" },
    h("button", { class: "btn small", onclick: () => { CHANNELS.forEach(([c]) => (c !== "sensors" || ss.length) && MN.channels.add(c)); save(); } }, "all"),
    h("button", { class: "btn small", onclick: () => { MN.channels.clear(); save(); } }, "none")),
  ...CHANNELS.map(([c, label]) => {
    const off = c === "sensors" && !ss.length;
    return h("label", { class: "rec-ch" + (off ? " off" : ""), title: off ? "no sensors in this robot's config (sensors:)" : `keep the ${label}` },
      h("input", { type: "checkbox", checked: MN.channels.has(c) && !off, disabled: off,
        onchange: (e) => { e.target.checked ? MN.channels.add(c) : MN.channels.delete(c); save(); } }),
      h("span", { class: "nm" }, label), h("span", { class: "hint" }, what[c]));
  }));
  $("#mn-sensors").textContent = ss.length ? "sensors: " + ss.map((x) => `${x.name} (${x.kind.replace("_", "/")} at ${x.link})`).join(", ")
    : "no sensors: add sensors: to the robot's config (force_torque, imu on a link)";
}

function recordTask(robot) {  // the record task running on the robot, if any
  const T = st() && st().tasks && st().tasks.robots[robot || mnRobotName()];
  return T ? T.tasks.find((x) => x.kind === "record" && ["pending", "running"].includes(x.state)) : null;
}

async function toggleRecord() {
  const rt = recordTask();
  if (rt) return act("tasks_stop", { robot: mnRobotName(), id: rt.id });
  const ch = recChannels();
  if (!ch.length) return toast("error", "nothing to keep: choose what to record (Monitor, Record)");
  const res = await act("tasks_start", { robot: mnRobotName(), kind: "record",
    params: { channels: ch, ...(MN.recDur ? { duration: +MN.recDur } : {}) } });
  if (res.ok) { MN.rec = String(res.id); toast("info", `recording ${ch.join(", ")}: task ${res.id}`); }
}

function renderQuickRec() {  // the toolbar's ● Rec: the chosen robot's record task
  const rt = recordTask(), b = $("#q-rec");
  if (!b) return;
  const p = rt && rt.progress !== null && rt.progress !== undefined ? ` ${Math.round(rt.progress * 100)}%` : "";
  b.textContent = rt ? `■ Rec${p}` : MN.recDur ? `● Rec ${MN.recDur} s` : "● Rec";
  b.classList.toggle("danger-solid", !!rt);
  b.title = rt ? `stop recording (task ${rt.id})` : `record ${recChannels().join(", ")} on ${mnRobotName()}` + (MN.recDur ? ` for ${MN.recDur} s` : " until stopped");
}

function renderMonitorLive() {
  const ln = MN.link;
  $("#mn-link").textContent = ln ? (ln.connected && ln.t !== null ? `${ln.rate.toFixed(0)}/s · t ${ln.t.toFixed(1)} s${ln.missed ? ` · missed ${ln.missed}` : ""}` : "no runner") : "";
  const rt = recordTask();
  const b = $("#mn-rec");
  b.textContent = rt ? `■ Stop recording (task ${rt.id})` : MN.recDur ? `● Record ${MN.recDur} s` : "● Record";
  for (const x of $$("#mn-rec-dur button")) { x.classList.toggle("active", x.dataset.d === MN.recDur); x.disabled = !!rt; }
  b.classList.toggle("danger", !!rt);
  const tc = $("#tab-mn");
  tc.textContent = rt ? "●" : ""; tc.className = "count" + (rt ? " err" : "");
  renderQuickRec();
  renderRecList();
  renderSelected();
}

// ---- the recordings ----
function renderRecList() {
  const recs = mnRecs();
  const sig = mnRobotName() + "|" + MN.rec + "|" + recs.map((x) => x.id + x.name + (x.channels || []).join("")).join(",");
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
    h("span", { class: "hint", title: "what it kept" }, (x.channels || []).join(" · ")),
    x.samples && !x.torque && (x.channels || []).includes("torque") ? h("span", { class: "pill mid", title: "the robot reports no torque (NaN): no torque sensor" }, "no torque") : null,
    h("span", { class: "meta cnt" }, count(x)))) : [h("div", { class: "empty" }, "No recordings yet: ● Rec, or run a replay task.")]));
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
  const sig = mnRobotName() + res.joints.join() + Object.keys(res.signals || {}).join();
  if ($("#rp-rplots").dataset.sig !== sig) { buildRecPlots(res); $("#rp-rplots").dataset.sig = sig; }
  drawRec();
}

const svgLine = (color, dash) => { const s = document.createElementNS("http://www.w3.org/2000/svg", "svg"); s.setAttribute("width", "22"); s.setAttribute("height", "8");
  const l = document.createElementNS("http://www.w3.org/2000/svg", "line"); l.setAttribute("x1", "1"); l.setAttribute("x2", "21"); l.setAttribute("y1", "4"); l.setAttribute("y2", "4");
  l.setAttribute("stroke", color); l.setAttribute("stroke-width", "2"); if (dash) l.setAttribute("stroke-dasharray", "5 3"); s.append(l); return s; };
const CMD_OF = { q: "q_cmd", dq: "dq_cmd", tau: "tau_ff" };
const QTITLE = { q: "position", dq: "velocity", tau: "torque" };
const recUnit = (q, pr) => (q === "tau" ? (pr ? "N" : "N m") : (pr ? "mm" : "°") + (q === "dq" ? "/s" : ""));
const recK = (q, pr) => (q === "tau" ? 1 : pr ? 1000 : DEG);
// a signal's group and unit: target.x (m), target.qw (quaternion), goal.<joint> (°), <sensor>.<channel>
const sigGroup = (n) => n.split(".")[0];
const sigUnit = (n) => (n.startsWith("target.q") ? "" : n.startsWith("target.") ? "m" : n.startsWith("goal.") ? "°"
  : /\.f[xyz]$/.test(n) ? "N" : /\.t[xyz]$/.test(n) ? "N m" : /\.a[xyz]$/.test(n) ? "m/s²" : /\.g[xyz]$/.test(n) ? "rad/s" : "");
const sigK = (n) => (n.startsWith("goal.") ? DEG : 1);

function attachSlice(c) {  // drag over a plot: the slice
  c.addEventListener("mousedown", (ev) => { MN.drag = { c, x0: xAt(c, ev), x1: xAt(c, ev) }; });
  c.addEventListener("mousemove", (ev) => { if (MN.drag && MN.drag.c === c) { MN.drag.x1 = xAt(c, ev); drawRec(); } });
}

function buildRecPlots(d) {
  const r = st().teleop.robots.find((x) => x.name === mnRobotName());
  $("#rp-legend").replaceChildren(h("span", {}, svgLine(SERIES.meas, false), "measured"), h("span", {}, svgLine(SERIES.cmd, true), "commanded (torque: feed-forward)"),
    h("span", { class: "hint" }, "the slice shaded: drag over a plot to set it; ⤢ a closer look"));
  const kids = [h("span"), ...["position", "velocity", "torque"].map((x) => h("span", { class: "hd" }, x))];
  d.joints.forEach((j, i) => {
    const pr = r && r.prismatic[i];
    kids.push(h("span", { class: "jn", title: `${j}: a closer look` }, h("button", { class: "zoom-btn", onclick: () => zoomJoint(i) }, "⤢"), j));
    for (const q of ["q", "dq", "tau"]) {
      const c = h("canvas", { "data-rj": i, "data-rq": q, "data-pr": pr ? 1 : 0 });
      attachSlice(c);
      kids.push(c);
    }
  });
  $("#rp-rplots").replaceChildren(...kids);
  // the target and the sensors: a group each (folded but the first), a row a value
  const names = Object.keys(d.signals || {});
  const groups = [...new Set(names.map(sigGroup))];
  $("#rp-sigplots").replaceChildren(...groups.map((g, k) => h("details", { open: k === 0 ? true : null },
    h("summary", {}, g === "target" ? "target (the teleop pose target)" : g === "goal" ? "goal (the joints the controller goes to)" : `${g} (sensor)`,
      h("button", { class: "zoom-btn", title: "a closer look", onclick: (ev) => { ev.preventDefault(); zoomSignals(g); } }, "⤢")),
    h("div", { class: "sig-grid" }, ...names.filter((n) => sigGroup(n) === g).flatMap((n) => {
      const c = h("canvas", { "data-sig": n });
      attachSlice(c);
      return [h("span", { class: "jn", title: n }, n.slice(g.length + 1) + (sigUnit(n) ? ` ${sigUnit(n)}` : "")), c];
    })))));
}

function xAt(c, ev) {
  const m = c._map, rect = c.getBoundingClientRect();
  return m ? Math.min(Math.max(m.t0 + ((ev.clientX - rect.left - m.L) / (m.R - m.L)) * (m.t1 - m.t0), m.t0), m.t1) : 0;
}

const inkNow = () => { const css = getComputedStyle(document.documentElement);
  return { grid: css.getPropertyValue("--line").trim(), text: css.getPropertyValue("--muted").trim(), cross: css.getPropertyValue("--line-hover").trim() }; };
// [time, value * k] of a column (i: a joint's index in each row; null: the row is the value), the missing ones out
const pick = (X, arr, k, i) => (arr || []).map((row, n) => {
  const v = row === null || row === undefined ? null : i === null ? row : row[i];
  return [X[n], v === null || v === undefined ? null : v * k];
}).filter((p) => p[1] !== null);

function shade(c, band) {
  if (!band || !c._map) return;
  const g = c.getContext("2d"), m = c._map;
  g.fillStyle = "rgba(37, 99, 235, 0.13)";
  g.fillRect(m.X(band[0]), 0, Math.max(m.X(band[1]) - m.X(band[0]), 1), c.clientHeight);
}

function drawRec() {
  const d = MN.data, x = mnRec();
  if (!d || !x || S.tab !== "monitor") return;
  const ink = inkNow(), X = d.x, t0 = X[0], t1 = X[X.length - 1];
  const band = MN.drag ? [Math.min(MN.drag.x0, MN.drag.x1), Math.max(MN.drag.x0, MN.drag.x1)] : x.slice;
  const saved = TP.hoverT; TP.hoverT = null;
  for (const c of document.querySelectorAll("#rp-rplots canvas")) {
    const i = +c.dataset.rj, q = c.dataset.rq, pr = c.dataset.pr === "1", k = recK(q, pr);
    drawChart(c, [{ pts: pick(X, d[CMD_OF[q]], k, i), color: SERIES.cmd, dash: true }, { pts: pick(X, d[q], k, i), color: SERIES.meas, dash: false }], t0, t1, recUnit(q, pr), ink);
    shade(c, band);
  }
  for (const c of document.querySelectorAll("#rp-sigplots canvas")) {
    const n = c.dataset.sig;
    if (!c.closest("details").open) continue;
    drawChart(c, [{ pts: pick(X, d.signals[n], sigK(n), null), color: SERIES.meas, dash: false }], t0, t1, sigUnit(n), ink);
    shade(c, band);
  }
  TP.hoverT = saved;
}

// ---- a closer look: large plots of a joint (position, velocity, torque) or a signal group, zoomed by dragging ----
const ZM = { charts: [], t0: null, t1: null, drag: null, hover: null };

function zoomJoint(i) {
  const d = MN.data, r = st().teleop.robots.find((x) => x.name === mnRobotName()), pr = r && r.prismatic[i];
  openZoom(`${mnRec().name} · ${d.joints[i]}`, ["q", "dq", "tau"].map((q) => ({ label: QTITLE[q], unit: recUnit(q, pr),
    series: () => [{ name: q === "tau" ? "feed-forward" : "commanded", pts: pick(MN.data.x, MN.data[CMD_OF[q]], recK(q, pr), i), color: SERIES.cmd, dash: true },
      { name: "measured", pts: pick(MN.data.x, MN.data[q], recK(q, pr), i), color: SERIES.meas, dash: false }] })));
}

function zoomSignals(g) {
  const names = Object.keys(MN.data.signals).filter((n) => sigGroup(n) === g);
  openZoom(`${mnRec().name} · ${g}`, names.map((n) => ({ label: n, unit: sigUnit(n),
    series: () => [{ name: n, pts: pick(MN.data.x, MN.data.signals[n], sigK(n), null), color: SERIES.meas, dash: false }] })));
}

function openZoom(title, charts) {
  $("#zoom-title").textContent = title;
  ZM.charts = charts; ZM.t0 = null; ZM.t1 = null;
  const h0 = Math.max(110, Math.min(260, (window.innerHeight * 0.72) / charts.length - 22));
  $("#zoom-body").replaceChildren(...charts.flatMap((ch, k) => {
    const c = h("canvas", { "data-z": k, style: `height:${h0}px` });
    c.addEventListener("mousedown", (ev) => { ZM.drag = { c, a: xAt(c, ev), b: xAt(c, ev) }; });
    c.addEventListener("mousemove", (ev) => { const t = xAt(c, ev); ZM.hover = t; if (ZM.drag) ZM.drag.b = t; drawZoom(); zoomTip(ev, t); });
    c.addEventListener("mouseleave", () => { ZM.hover = null; $("#zoom-tip")?.remove(); drawZoom(); });
    c.addEventListener("dblclick", () => { ZM.t0 = ZM.t1 = null; drawZoom(); });
    return [h("div", { class: "hd" }, `${ch.label}${ch.unit ? ` (${ch.unit})` : ""}`), c];
  }));
  $("#zoom").classList.remove("hidden");
  drawZoom();
}

function drawZoom() {
  if ($("#zoom").classList.contains("hidden") || !MN.data) return;
  const X = MN.data.x, ink = inkNow();
  const t0 = ZM.t0 ?? X[0], t1 = ZM.t1 ?? X[X.length - 1];
  const saved = TP.hoverT; TP.hoverT = ZM.hover;
  for (const c of $$("#zoom-body canvas")) {
    const ch = ZM.charts[+c.dataset.z];
    const series = ch.series().map((s) => ({ ...s, pts: s.pts.filter((p) => p[0] >= t0 && p[0] <= t1) }));
    drawChart(c, series, t0, t1, ch.unit, ink);
    shade(c, ZM.drag ? [Math.min(ZM.drag.a, ZM.drag.b), Math.max(ZM.drag.a, ZM.drag.b)] : mnRec() && mnRec().slice);
  }
  TP.hoverT = saved;
}

function zoomTip(ev, t) {
  const X = MN.data.x;
  let k = 0, best = Infinity;
  for (let n = 0; n < X.length; n++) { const dd = Math.abs(X[n] - t); if (dd < best) { best = dd; k = n; } }
  let tip = $("#zoom-tip");
  if (!tip) { tip = h("div", { id: "zoom-tip", class: "tp-tip" }); document.body.append(tip); }
  tip.replaceChildren(h("div", {}, h("b", {}, `t ${X[k].toFixed(3)} s`)), ...ZM.charts.flatMap((ch) => ch.series().map((s) => {
    const p = s.pts.find((pp) => pp[0] === X[k]);
    return h("div", {}, h("span", { class: "sw" + (s.dash ? " dash" : ""), style: `border-color:${s.color}` }), `${ch.label} ${s.name === ch.label ? "" : s.name + " "}${p ? p[1].toFixed(4) : "–"} ${ch.unit}`);
  })));
  tip.style.left = Math.min(ev.clientX + 14, window.innerWidth - tip.offsetWidth - 8) + "px"; tip.style.top = (ev.clientY + 12) + "px";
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
  if (S.tab === "monitor") renderMonitorLive(); else renderQuickRec();
}

function openRecording(robot, id) {
  openTab("monitor");
  selectRobot(robot).then(() => { st().monitor.selected = robot; renderMonitor(); selectRec(id); });
}

// ---- the live window over the 3D view: moved by its head, sized by its corner, folded, closed; kept ----
function liveFloat(show) {
  const f = $("#live-float");
  f.classList.toggle("hidden", !show);
  $("#q-live").classList.toggle("active", show);
  localStorage.setItem("ws.live", show ? "1" : "0");
  if (show && st()) { renderMonitor(); rebuildPlots(); }
}

function wireLiveFloat() {
  const f = $("#live-float"), head = $("#live-head");
  const pos = JSON.parse(localStorage.getItem("ws.livepos") || "null");
  if (pos) { f.style.left = pos.left; f.style.top = pos.top; f.style.bottom = pos.top ? "auto" : ""; f.style.width = pos.width; f.style.height = pos.height; }
  const keep = () => localStorage.setItem("ws.livepos", JSON.stringify({ left: f.style.left, top: f.style.top,
    width: f.offsetWidth + "px", height: f.classList.contains("folded") ? (pos && pos.height) || "" : f.offsetHeight + "px" }));
  head.addEventListener("pointerdown", (e) => {
    if (e.target.closest("button")) return;
    const r = f.getBoundingClientRect(), p = f.parentElement.getBoundingClientRect(), dx = e.clientX - r.left, dy = e.clientY - r.top;
    head.setPointerCapture(e.pointerId);
    $("#viser").style.pointerEvents = "none";
    const move = (ev) => { f.style.left = Math.max(0, ev.clientX - p.left - dx) + "px"; f.style.top = Math.max(0, ev.clientY - p.top - dy) + "px"; f.style.bottom = "auto"; };
    const up = () => { head.removeEventListener("pointermove", move); head.removeEventListener("pointerup", up); $("#viser").style.pointerEvents = ""; keep(); };
    head.addEventListener("pointermove", move); head.addEventListener("pointerup", up);
  });
  let rt = null;
  new ResizeObserver(() => { if (liveOn()) drawPlots(true); clearTimeout(rt); rt = setTimeout(keep, 300); }).observe(f);
  $("#live-close").addEventListener("click", () => liveFloat(false));
  $("#live-min").addEventListener("click", () => { f.classList.toggle("folded"); if (liveOn()) drawPlots(true); });
  $("#q-live").addEventListener("click", () => liveFloat(f.classList.contains("hidden")));
  if (localStorage.getItem("ws.live") !== "0") liveFloat(true);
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
  $("#mn-rec").addEventListener("click", toggleRecord);
  $("#q-rec").addEventListener("click", toggleRecord);
  window.addEventListener("mouseup", () => {
    if (ZM.drag) {  // the closer look: the range dragged over
      const a = Math.min(ZM.drag.a, ZM.drag.b), b = Math.max(ZM.drag.a, ZM.drag.b);
      ZM.drag = null;
      if (b - a > 1e-3) { ZM.t0 = a; ZM.t1 = b; }
      drawZoom();
      return;
    }
    if (!MN.drag) return;
    const a = Math.min(MN.drag.x0, MN.drag.x1), b = Math.max(MN.drag.x0, MN.drag.x1);
    MN.drag = null;
    if (b - a > 1e-3) setSlice(a, b); else drawRec();
  });
  $("#zoom-close").addEventListener("click", () => { $("#zoom").classList.add("hidden"); $("#zoom-tip")?.remove(); });
  $("#zoom").addEventListener("click", (ev) => { if (ev.target.id === "zoom") $("#zoom-close").click(); });
  window.addEventListener("keydown", (ev) => { if (ev.key === "Escape" && !$("#zoom").classList.contains("hidden")) $("#zoom-close").click(); });
  $("#rp-sigplots").addEventListener("toggle", drawRec, true);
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
  window.addEventListener("resize", () => { drawRec(); drawZoom(); });
  wireLiveFloat();
}

// the link line comes with the live events (app.js keeps the plot samples)
const _plotsLive = plotsLive;
plotsLive = function (ev) { if (ev) { MN.link = ev.link; if (S.tab === "monitor" || liveOn()) renderMonitorLive(); } _plotsLive(ev); };  // eslint-disable-line no-global-assign

wireMonitor();
if (st()) renderMonitor();
