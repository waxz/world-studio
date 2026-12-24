// World Studio: the live plots (a window over the 3D view, whichever tab is open: app.js draws them), recording
// (what to keep: the joints' position, velocity, torque, the command, the target, the sensors; the Monitor tab's Record
// and the toolbar's ● Rec), and the recordings (record and replay tasks, every control step): each plotted, sliced
// (drag over a plot, or type from and to), looked at closer (⤢: a large view to zoom in), saved, exported.
"use strict";

const CHANNELS = [["position", "position"], ["velocity", "velocity"], ["torque", "torque"], ["command", "joint command"],
  ["target", "teleop target"], ["sensors", "sensors"], ["gains", "gains and wrench"]];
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
    command: `${nj} joints, what the controller asked`, target: "the teleop target pose", gains: "kp, kd per joint (the MIT command's gains) and a control mode's wrench", sensors: ss.length ? ss.map((x) => x.name).join(", ") : "none in this robot's config" };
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
  : n.startsWith("kp.") ? "N m/rad" : n.startsWith("kd.") ? "N m s/rad" : /^wrench\.(x|y|z)$/.test(n) ? "N" : n.startsWith("wrench.") ? "N m"
  : /\.f[xyz]$/.test(n) ? "N" : /\.t[xyz]$/.test(n) ? "N m" : /\.a[xyz]$/.test(n) ? "m/s²" : /\.g[xyz]$/.test(n) ? "rad/s" : "");
const sigK = (n) => (n.startsWith("goal.") ? DEG : 1);

function attachSlice(c) {  // drag over a plot: the slice
  c.addEventListener("mousedown", (ev) => { MN.drag = { c, x0: xAt(c, ev), x1: xAt(c, ev) }; });
  c.addEventListener("mousemove", (ev) => { if (MN.drag && MN.drag.c === c) { MN.drag.x1 = xAt(c, ev); drawRec(); } });
}

function buildRecPlots(d) {
  const r = st().teleop.robots.find((x) => x.name === mnRobotName());
  $("#rp-legend").replaceChildren(h("span", {}, svgLine(SERIES.meas, false), "measured"), h("span", {}, svgLine(SERIES.cmd, true), "commanded (torque: kp·error + kd·rate + feed-forward)"),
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

// the torque the drive is asked for: kp (q* - q) + kd (dq* - dq) + the feed-forward, with the actuator's gains (an implicit
// actuator's are fixed). The feed-forward alone is the controller's model (gravity): it does not know a load pushing on the arm.
function demandPts(i, pr) {
  const d = MN.data, R = typeof robotCard === "function" ? robotCard(mnRobotName()) : null, a = R && R.actuator && R.actuator.joints && R.actuator.joints[i];
  if (!a || pr || !Number.isFinite(a.kp) || !Number.isFinite(a.kd)) return null;
  const pts = [];
  d.x.forEach((t, n) => {
    const q = d.q[n] && d.q[n][i], qc = d.q_cmd[n] && d.q_cmd[n][i], dq = d.dq[n] && d.dq[n][i], dc = d.dq_cmd[n] && d.dq_cmd[n][i], ff = d.tau_ff[n] && d.tau_ff[n][i];
    if ([q, qc].some((v) => v === null || v === undefined || Number.isNaN(v))) return;
    pts.push([t, a.kp * (qc - q) + a.kd * ((dc ?? 0) - (dq ?? 0)) + (ff ?? 0)]);
  });
  return pts;
}

// the drive limit of a joint's torque as two dashed lines (±), so a peak in the table can be seen against it in the plot
function effortMarks(i, q, pr) {
  const lim = q === "tau" && !pr && typeof sfLimits === "function" && MN.data ? sfLimits(mnRobotName(), MN.data.joints.length)[i] : null;
  return lim && lim.effort ? [{ y: lim.effort, label: `limit ${+lim.effort.toFixed(2)}`, color: "#dc2626" }, { y: -lim.effort, label: `-${+lim.effort.toFixed(2)}`, color: "#dc2626" }] : [];
}

function drawRec() {
  const d = MN.data, x = mnRec();
  if (!d || !x || S.tab !== "monitor") return;
  if (typeof renderSafety === "function") renderSafety();
  const ink = inkNow(), X = d.x, t0 = X[0], t1 = X[X.length - 1];
  const band = MN.drag ? [Math.min(MN.drag.x0, MN.drag.x1), Math.max(MN.drag.x0, MN.drag.x1)] : x.slice;
  const saved = TP.hoverT; TP.hoverT = null;
  for (const c of document.querySelectorAll("#rp-rplots canvas")) {
    const i = +c.dataset.rj, q = c.dataset.rq, pr = c.dataset.pr === "1", k = recK(q, pr);
    const dem = q === "tau" ? demandPts(i, pr) : null;
    drawChart(c, [{ pts: dem || pick(X, d[CMD_OF[q]], k, i), color: SERIES.cmd, dash: true }, { pts: pick(X, d[q], k, i), color: SERIES.meas, dash: false }], t0, t1, recUnit(q, pr), ink, effortMarks(i, q, pr));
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
  const lim = !pr && typeof sfLimits === "function" ? sfLimits(mnRobotName(), d.joints.length)[i] : null;
  const urdfEff = (() => { try { const R = robotCard(mnRobotName()); return R && R.joints[i] && R.joints[i].effort > 0 ? R.joints[i].effort : null; } catch (e) { return null; } })();
  openZoom(`${mnRec().name} · ${d.joints[i]}`, ["q", "dq", "tau"].map((q) => ({ label: QTITLE[q], unit: recUnit(q, pr),
    limit: q === "tau" && lim && lim.effort ? lim.effort : null, urdf: q === "tau" ? urdfEff : null,
    series: () => {
      const dem = q === "tau" ? demandPts(i, pr) : null, ff = pick(MN.data.x, MN.data[CMD_OF[q]], recK(q, pr), i);
      return [...(dem ? [{ name: "commanded", pts: dem, color: SERIES.cmd, dash: true }, { name: "feed-forward", pts: ff, color: "#9ca3af", dash: true }]
        : [{ name: q === "tau" ? "feed-forward" : "commanded", pts: ff, color: SERIES.cmd, dash: true }]),
        { name: "measured", pts: pick(MN.data.x, MN.data[q], recK(q, pr), i), color: SERIES.meas, dash: false }];
    } })));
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
    c.addEventListener("mousemove", (ev) => { const t = xAt(c, ev); ZM.hover = t; if (ZM.drag) ZM.drag.b = t; drawZoom(); zoomTip(ev, t, k); });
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
    const marks = ch.limit ? [{ y: ch.limit, label: `drive limit ${+ch.limit.toFixed(2)} ${ch.unit}`, color: "#dc2626" }, { y: -ch.limit, label: `-${+ch.limit.toFixed(2)}`, color: "#dc2626" }] : [];
    drawChart(c, series, t0, t1, ch.unit, ink, marks);
    shade(c, ZM.drag ? [Math.min(ZM.drag.a, ZM.drag.b), Math.max(ZM.drag.a, ZM.drag.b)] : mnRec() && mnRec().slice);
  }
  TP.hoverT = saved;
}

// the tooltip of the plot under the cursor only: the time, then a line a curve (its value and unit); a torque also as a share of the drive limit
function zoomTip(ev, t, k) {
  const ch = ZM.charts[k], X = MN.data.x;
  let n = 0, best = Infinity;
  for (let m = 0; m < X.length; m++) { const dd = Math.abs(X[m] - t); if (dd < best) { best = dd; n = m; } }
  const near = (s) => { let p = null, bd = Infinity; for (const pp of s.pts) { const d = Math.abs(pp[0] - X[n]); if (d < bd) { bd = d; p = pp; } } return p; };
  const dec = (v) => (Math.abs(v) >= 100 ? 1 : Math.abs(v) >= 10 ? 2 : 3);
  let tip = $("#zoom-tip");
  if (!tip) { tip = h("div", { id: "zoom-tip", class: "tp-tip tp-tip2" }); document.body.append(tip); }
  tip.replaceChildren(h("div", { class: "tt-t" }, `${X[n].toFixed(3)} s`), ...ch.series().map((s) => {
    const p = near(s);
    return h("div", { class: "tt-r" }, h("span", { class: "sw" + (s.dash ? " dash" : ""), style: `border-color:${s.color}` }), h("span", { class: "tt-n" }, s.name),
      h("b", {}, p ? `${p[1].toFixed(dec(p[1]))} ${ch.unit}` : "–"), ch.limit && p ? h("span", { class: "tt-p" }, `${Math.round(Math.abs(p[1]) / ch.limit * 100)} %`) : null);
  }), ch.limit ? h("div", { class: "tt-f" }, `of the drive limit ${+ch.limit.toFixed(2)} ${ch.unit}`) : null);
  tip.style.left = Math.min(ev.clientX + 14, window.innerWidth - tip.offsetWidth - 8) + "px"; tip.style.top = Math.max(4, ev.clientY - tip.offsetHeight - 10) + "px";
}

async function setSlice(t0, t1) {
  const x = mnRec();
  if (!x) return;
  const res = await act("monitor_slice", { robot: mnRobotName(), id: x.id, t0, t1 });
  if (res.ok) { x.slice = res.slice; renderSelected(); drawRec(); renderCtlRecord(true); }
}

function recordingsLive(R) {
  if (!R || !st() || !st().monitor) return;
  for (const [n, v] of Object.entries(R)) if (st().monitor.robots[n]) st().monitor.robots[n].recordings = v.recordings;
  if (S.tab === "monitor") renderMonitorLive(); else { renderQuickRec(); renderCtlRecord(); }
}

function openRecording(robot, id) {
  openTab("monitor");
  selectRobot(robot).then(() => { st().monitor.selected = robot; renderMonitor(); selectRec(id); });
}

// ---- the Control tab's Record card: record, the command and feedback now, a recording sliced and exported by pick ----
const CR = { fb: new Set(["q", "dq", "tau"]), cmd: new Set(["q_cmd", "dq_cmd", "tau_ff"]), hide: new Set(), sigs: null, sigsOf: "", cells: [], liveAt: 0 };
const CR_FB = [["q", "position"], ["dq", "velocity"], ["tau", "torque"]];
const CR_CMD = [["q_cmd", "position"], ["dq_cmd", "velocity"], ["tau_ff", "feed-forward torque"]];

function crChips(box, items, set, label) {  // chips that switch items of a Set on and off
  box.replaceChildren(...items.map(([k, txt]) => h("span", { class: "chip" + (set.has(k) ? " active" : ""), title: set.has(k) ? `leave ${label || txt} out` : `keep ${label || txt}`,
    onclick: () => { set.has(k) ? set.delete(k) : set.add(k); renderCtlRecord(true); } }, txt)));
}

function crHref(fmt) {
  const x = mnRec();
  if (!x) return "#";
  const R = mnState().robots[mnRobotName()], joints = R ? R.joints.filter((j) => !CR.hide.has(j)) : [];
  const q = new URLSearchParams({ robot: mnRobotName(), id: x.id, format: fmt,
    cols: [...CR_FB, ...CR_CMD].map((c) => c[0]).filter((c) => CR.fb.has(c) || CR.cmd.has(c)).join(","), joints: joints.join(","),
    ...(CR.sigs ? { signals: [...CR.sigs].join(",") } : {}) });
  return "/api/export?" + q.toString();
}

function renderCtlRecord(force) {
  const M = mnState(), box = $("#cr-card");
  if (!M || !box || S.tab !== "control") return;
  const name = mnRobotName(), R = M.robots[name];
  if (!R) return;
  plotsFor(name);  // the live data of this robot (the live plots' feed)
  $("#cr-who").textContent = `${name} · every control step, by its controller`;
  // keep and duration, the record button
  const rt = recordTask(), b = $("#cr-rec"), ss = sensorsOf(name);
  b.textContent = rt ? `■ Stop${rt.progress !== null && rt.progress !== undefined ? ` ${Math.round(rt.progress * 100)}%` : ""}` : MN.recDur ? `● Record ${MN.recDur} s` : "● Record";
  b.classList.toggle("danger", !!rt);
  for (const x of $$("#cr-dur button")) { x.classList.toggle("active", x.dataset.d === MN.recDur); x.disabled = !!rt; }
  const chSig = name + [...MN.channels].join() + ss.length + R.joints.length;
  if (force || $("#cr-channels").dataset.sig !== chSig) {
    $("#cr-channels").dataset.sig = chSig;
    $("#cr-channels").replaceChildren(...CHANNELS.map(([c, label]) => {
      const off = c === "sensors" && !ss.length;
      return h("span", { class: "chip" + (MN.channels.has(c) && !off ? " active" : "") + (off ? " off" : ""),
        title: off ? "no sensors in this robot's config (sensors:)" : `keep the ${label}`,
        onclick: () => { if (off) return; MN.channels.has(c) ? MN.channels.delete(c) : MN.channels.add(c);
          localStorage.setItem("ws.channels", JSON.stringify([...MN.channels])); $("#cr-channels").dataset.sig = ""; $("#mn-channels").dataset.sig = ""; renderCtlRecord(); renderQuickRec(); } }, label);
    }));
  }
  // the live table: a row per joint
  const live = $("#cr-live"), lsig = name + R.joints.join();
  if (live.dataset.sig !== lsig) {
    live.dataset.sig = lsig;
    const u = (j, q) => { const p = R.prismatic[j]; return q === "tau" ? (p ? "N" : "N m") : (p ? "mm" : "°") + (q === "dq" ? "/s" : ""); };
    const short = (jn) => jn.replace(/_joint$/, "");
    const tips = { "pos margin": "what is left of the joint's range to the nearest limit", speed: "the measured speed, of the limit", "torque / rated": "the measured torque, of the rated (continuous) torque: a joint held above 100 % heats up",
      "torque / peak": "the measured torque, of the peak torque the drive can give for a moment: above 100 % the drive clips and the joint sags",
      "max / rated": "the largest torque since Reset peaks, of the rated torque", "max / peak": "the largest torque since Reset peaks, of the peak torque" };
    CR.cells = R.joints.map(() => Array.from({ length: 14 }, () => h("td", { class: "mono" }, "–")));
    CR.max = R.joints.map(() => 0);
    const th = (x, tip) => h("th", { title: tip || tips[x] || "" }, x);
    live.replaceChildren(
      h("tr", {}, h("th", {}), h("th", { colspan: 3, class: "grp", title: "what the controller sends" }, "command"), h("th", { colspan: 3, class: "grp", title: "what the joint does" }, "measured"),
        h("th", { colspan: 2, class: "grp", title: "what the arm's model says the joint must give to hold this pose: gravity, less a running push's wrench at its link and point. Standing still, the simulator's torque agrees with it; moving, the arm's acceleration and the drives' damping add to the measured one" }, "model"), h("th", { colspan: 2, class: "grp", title: "the joint's range and its speed limit" }, "of the limits")),
      h("tr", {}, th("joint"), th("position", "°"), th("speed", "°/s"), th("ff τ", "the feed-forward torque of the command, N m"), th("position", "°"), th("speed", "°/s"), th("torque", "N m"),
        th("torque", "the model's holding torque, N m"), th("Δ", "measured less the model, N m: within 0.05 N m (or 3 % of rated) it agrees"),
        th("range", tips["pos margin"]), th("speed", tips.speed)),
      ...R.joints.map((j, i) => h("tr", {}, h("td", { title: j }, short(j)), ...CR.cells[i].slice(0, 6), ...CR.cells[i].slice(12, 14), ...CR.cells[i].slice(6, 8))));
    live.title = "angles in °, speed in °/s, torque in N m (prismatic joints: mm, mm/s, N)";
  }
  driveBuild(R, name);
  crLive();
  // the recording picked
  const recs = mnRecs(), x = mnRec();
  $("#cr-none").classList.toggle("hidden", !!recs.length);
  $("#cr-sel").classList.toggle("hidden", !recs.length);
  if (!recs.length) return;
  if (!x) { MN.rec = recs[0].id; MN.data = null; MN.loadedSamples = null; return renderCtlRecord(true); }
  const pick = $("#cr-pick"), psig = name + "|" + recs.map((r) => r.id + r.name).join(",");
  if (pick.dataset.sig !== psig) {
    pick.dataset.sig = psig;
    pick.replaceChildren(...recs.map((r) => h("option", { value: r.id }, `${r.name} · ${r.kind || "…"} · ${new Date(r.started * 1000).toLocaleTimeString()}`)));
    pick.onchange = (e) => selectRec(e.target.value);
  }
  pick.value = x.id;
  const fill = (id, v) => { const el = $(id); if (document.activeElement !== el) el.value = v; };
  fill("#cr-t0", x.slice ? x.slice[0].toFixed(3) : "");
  fill("#cr-t1", x.slice ? x.slice[1].toFixed(3) : "");
  $("#cr-info").textContent = x.slice ? `${(x.slice[1] - x.slice[0]).toFixed(3)} s of ${x.duration.toFixed(2)} s` : `all ${x.duration.toFixed(2)} s · ${x.samples} samples`;
  if (MN.loadedSamples !== x.samples) loadRecSoon();  // the signals' names come with the data
  const groups = MN.data ? [...new Set(Object.keys(MN.data.signals || {}).map(sigGroup))] : [];
  if (CR.sigsOf !== x.id) { CR.sigsOf = x.id; CR.sigs = null; }
  if (CR.sigs === null && groups.length) CR.sigs = new Set(groups);
  const kept = new Set(x.channels || []);
  const fbItems = CR_FB.filter(([c]) => (c === "q" ? kept.has("position") : c === "dq" ? kept.has("velocity") : kept.has("torque") && x.torque));
  const cmdItems = kept.has("command") || !x.channels ? CR_CMD : [];
  const csig = [x.id, [...CR.fb], [...CR.cmd], [...CR.hide], [...(CR.sigs || [])], groups.join(), fbItems.length, cmdItems.length, R.joints.join()].join("|");
  if (force || box.dataset.csig !== csig) {
    box.dataset.csig = csig;
    crChips($("#cr-fb"), fbItems.length ? fbItems : CR_FB, CR.fb, "this feedback");
    crChips($("#cr-cmd"), cmdItems.length ? cmdItems : CR_CMD, CR.cmd, "this command");
    $("#cr-joints").replaceChildren(...R.joints.map((j) => h("span", { class: "chip" + (CR.hide.has(j) ? "" : " active"), title: CR.hide.has(j) ? "keep this joint" : "leave this joint out",
      onclick: () => { CR.hide.has(j) ? CR.hide.delete(j) : CR.hide.add(j); renderCtlRecord(true); } }, j)),
    h("span", { class: "chip", onclick: () => { CR.hide.clear(); renderCtlRecord(true); } }, "all"));
    $("#cr-sigs").replaceChildren(...(groups.length ? groups.map((g) => h("span", { class: "chip" + (CR.sigs && CR.sigs.has(g) ? " active" : ""), title: "the target, the goal or a sensor",
      onclick: () => { CR.sigs.has(g) ? CR.sigs.delete(g) : CR.sigs.add(g); renderCtlRecord(true); } }, g)) : [h("span", { class: "hint" }, "none kept in this recording")]));
    const nj = R.joints.filter((j) => !CR.hide.has(j)).length, nc = [...CR.fb, ...CR.cmd].length;
    $("#cr-what").textContent = `${nj} of ${R.joints.length} joints × ${nc} quantities` + (CR.sigs && CR.sigs.size ? ` + ${CR.sigs.size} signal group${CR.sigs.size === 1 ? "" : "s"}` : "") + (x.slice ? " · the slice" : " · all of it");
  }
  for (const [id, fmt] of [["#cr-csv", "csv"], ["#cr-json", "json"], ["#cr-npz", "npz"]]) $(id).href = crHref(fmt);
}

// ---- the Drives card: the motor, current and reduction of each joint, changed here to see what the torque bottleneck does ----
function driveActuator(force) {   // the gains table (tasks.js actuatorTable) under the drive table: kp, kd, armature, delay, stability
  const host = $("#cr-act"), r = st() && st().robot;
  if (!host || !r || !r.actuator || r.actuator.error) return;
  const sig = JSON.stringify([r.name, r.actuator]);
  if (!force && host.dataset.sig === sig) return;
  if (host.contains(document.activeElement) && !force) return;   // not under a hand that is typing
  host.dataset.sig = sig;
  host.replaceChildren(h("div", { class: "tt-title" }, "2 · Gains and stability ", h("span", { class: "hint" }, "(real: written to the actuator file)")),
    ...actuatorTable(r.actuator, r.name, true));
}

function driveBuild(R, name) {
  const body = $("#cr-drive-body");
  if (!body) return;
  driveActuator();
  const n = R.joints.length, sig = name + R.joints.join();
  if (body.dataset.sig === sig) return;
  body.dataset.sig = sig;
  // the current share and the efficiency are fractions: at most 1 (a value over 1 is taken as a percent and divided by 100)
  const FRAC = new Set(["current", "efficiency", "eff"]);
  const num = (j, k) => h("input", { class: "num tiny cell", type: "number", step: "any", min: "0", ...(FRAC.has(k) ? { max: "1", step: "0.01" } : {}), "data-dj": j, "data-dk": k,
    onchange: (ev) => { let v = ev.target.value;
      if (FRAC.has(k) && v !== "" && +v > 1) { v = String(+v > 100 ? 1 : +(+v / 100).toFixed(3)); ev.target.value = v; toast("info", `${k === "current" ? "current ×" : "efficiency"} is a fraction, at most 1: taken as ${v}`); }
      driveSet(name, j, k, v); } });
  const head = [["joint", ""], ["motor peak", "N m at the rotor: the most the motor gives for a moment (its datasheet peak)"], ["motor rated", "N m at the rotor: what it gives continuously"],
    ["current ×", "the share of the motor's peak current the driver lets through, 0 to 1: the joint's peak torque follows it. Drivers cap it below the datasheet's peak to keep the motor cool (the PAROL6 firmware: 0.85); 1 is marked amber"], ["ratio", "the reduction (gearbox × belt) from motor to joint"],
    ["eff.", "efficiency of the gearing, 0 to 1: the share of motor torque × ratio that reaches the joint (planetary about 0.9 a stage, belt 0.95, harmonic 0.7-0.8; 1 is marked amber)"], ["→ peak", "the joint's peak torque, N m = motor peak × current × ratio × efficiency"],
    ["→ rated", "the joint's rated (continuous) torque, N m = motor rated × ratio × efficiency"]];
  const driveOut = (nm, j, k) => h("input", { class: "num tiny cell", type: "number", step: "any", min: "0", "data-dj": j, "data-dk": k, title: k === "peak" ? "the joint's peak torque, N m: type it and the motor's peak follows (ratio, current and efficiency kept)" : "the joint's rated torque, N m: type it and the motor's rated torque follows",
    onchange: (ev) => driveSetOut(nm, j, k, ev.target.value) });
  CR.drv = R.joints.map((jn, j) => ({ name: jn, inputs: DRIVE_KEYS.map((k) => num(j, k)), peak: driveOut(name, j, "peak"), rated: driveOut(name, j, "rated"), tag: h("span", { class: "hint" }) }));
  body.replaceChildren(
    h("details", { class: "how" }, h("summary", {}, "How to use the tables"),
      h("div", {}, h("b", {}, "Torque limits"), " (edit here; Save writes the actuator file): a joint can push at most its motor's torque times the gearing. ", h("i", {}, "peak"),
        ": for a moment; above it the drive clips and the joint sags. ", h("i", {}, "rated"), ": continuously; above it the motor overheats. Change the motor, the current or the ratio and watch the ",
        h("b", {}, "Load check"), " and the ", h("b", {}, "Load test"), " above move against the new limits: does the bottleneck go away? The simulation has them when the runner restarts (",
        h("i", {}, "As YAML"), " gives the lines for the actuator file). ", h("b", {}, "Gains and stability"), " (real, written to the actuator file): the drive's PD. ",
        h("i", {}, "kd·dt / J"), " is how hard the explicit PD pushes the joint's inertia each step: green is stable, amber or red shakes (docs/explicit-pd-stability.md). ",
        h("i", {}, "Suggest"), " lowers kd and kp to what the inertia bears, ", h("i", {}, "Save"), " writes the file, ", h("i", {}, "Save and restart runner"), " applies it.")),
    h("div", { class: "tt-title" }, "1 · Torque limits from the motor and the gearing ", h("span", { class: "hint" }, "(edit any of them: the checks above and below use them at once; Save writes them into the actuator file)")),
    h("table", { class: "t compact", id: "cr-drive-t" },
      h("tr", {}, ...head.map(([x, tip]) => h("th", { title: tip }, x))),
      ...CR.drv.map((d) => h("tr", {}, h("td", { title: d.name }, d.name.replace(/_joint$/, ""), " ", d.tag), ...d.inputs.map((i) => h("td", {}, i)), h("td", {}, d.peak), h("td", {}, d.rated)))),
    h("div", { class: "row-actions" },
      h("button", { class: "btn small primary", title: "write the motor ratings, the ratio, the current and the efficiency of every joint into the actuator file; the studio's own limits follow at once", onclick: () => driveSave(name, false) }, "Save to file"),
      h("button", { class: "btn small", title: "Save, then restart this robot's runner node so the simulation has them", onclick: () => driveSave(name, true) }, "Save and restart runner"),
      h("button", { class: "btn small", onclick: () => { delete DRV.over[name]; localStorage.setItem("ws.drive", JSON.stringify(DRV.over)); driveFill(name); drawPlots(true); crLive(); } }, "Reset to the file"),
      h("button", { class: "btn small", title: "the values as the actuator file's lines: put them in it and restart the runner to change the simulation", onclick: () => driveYaml(name) }, "As YAML")),
    h("pre", { id: "cr-drive-yaml", class: "hidden mono" }),
    h("div", { id: "cr-act" }));
  $("#cr-act").dataset.sig = "";
  driveActuator(true);
  driveFill(name);
}

// ---- the Springs card (app.py springs_now): a balancer between two links or a coil at a joint, its numbers changed here ----
// draft: robot -> spring -> {k, x0, pa, pb}: the free length in m or the angle in rad; the mount points in m, each in its link's frame.
// A balancer's draft also goes to the server (spring_try): it draws it in the 3D view and gives its length and lever at the pose (x.try)
const SPR = { draft: {}, sig: "", rows: [] };
const springsNow = () => { const s = st(), l = s && S.live && S.live.robots_live && S.live.robots_live[s.selected]; return l ? l.springs : null; };
const sprKey = (x) => x.name || "@" + x.at;
function sprValues(robot, x) {   // the numbers in force: the draft's, else the file's; and what the spring would do with them at the pose now
  const d = (SPR.draft[robot] || {})[sprKey(x)] || {}, k = d.k ?? x.k, x0 = d.x0 ?? (x.at ? x.q0 : x.s0);
  const moved = !!(d.pa || d.pb), at = (moved && x.try) || x, pull = x.at ? null : k * Math.max(0, at.length - x0);
  return { k, x0, pa: d.pa || x.pa, pb: d.pb || x.pb, moved, length: at.length, pull, tau: x.at ? -k * (x.q - x0) : pull * (at.lever || 0), changed: moved || d.k !== undefined || d.x0 !== undefined };
}
function springLive() {
  const host = $("#cr-springs"), s = st();
  if (!host || !s || S.tab !== "control") return;
  const robot = s.selected, now = springsNow();
  const live = (S.live && S.live.robots_live) || {}, have = Object.keys(live).filter((n) => live[n].springs);   // no robot with a spring: no card
  $("#cr-spring-card").classList.toggle("hidden", !have.length);
  if (!now) {
    const none = "none" + robot + have.join();
    if (SPR.sig !== none) { SPR.sig = none; host.replaceChildren(h("div", { class: "hint" }, `${robot} has no spring in its URDF. `, ...have.map((n) => h("button", { class: "btn small", onclick: () => selectRobot(n) }, `Show ${n}'s`)))); }
    return;
  }
  if (!SPR.draft[robot] && now.rows.some((x) => x.try)) {   // a page opened anew: the server still has the draft
    const eq = (a, b) => JSON.stringify(a) === JSON.stringify(b), all = (SPR.draft[robot] = {});
    for (const x of now.rows) if (x.try) { const t = x.try, d = (all[sprKey(x)] = {}); if (t.k !== x.k) d.k = t.k; if (t.s0 !== x.s0) d.x0 = t.s0; if (!eq(t.pa, x.pa)) d.pa = t.pa; if (!eq(t.pb, x.pb)) d.pb = t.pb; }
  }
  const sig = JSON.stringify([robot, now.file, now.rows.map((x) => [sprKey(x), x.k, x.s0, x.q0, x.pa, x.pb])]);
  if (SPR.sig !== sig) { SPR.sig = sig; springBuild(host, robot, now); }
  const extra = {};   // what the drafts add to each joint, over the file's springs
  now.rows.forEach((x) => { extra[x.joint] = (extra[x.joint] || 0) + sprValues(robot, x).tau - x.tau; });
  let any = false;
  SPR.rows.forEach((r, i) => {
    const x = now.rows[i], v = sprValues(robot, x), hold = now.hold[x.joint] - extra[x.joint], rated = now.rated[x.joint];
    any = any || v.changed;
    r.len.textContent = x.at ? `${(x.q * DEG).toFixed(1)}°` : `${(1000 * v.length).toFixed(0)} mm`;
    const cell = (el, was, val, d, unit) => { el.replaceChildren(h("b", { class: v.changed ? "spr-new" : "" }, `${val.toFixed(d)} ${unit}`)); el.title = v.changed ? `with the file's numbers: ${was.toFixed(d)} ${unit}` : ""; };
    if (x.at) r.pull.textContent = "–"; else cell(r.pull, x.pull, v.pull, 0, "N");
    cell(r.tau, x.tau, v.tau, 2, "");
    cell(r.hold, now.hold[x.joint], hold, 2, rated ? `(${Math.round(100 * Math.abs(hold) / rated)}%)` : "");
    [...r.inputs, ...(r.ends || []).flatMap((e) => [...e.querySelectorAll("input")])].forEach((el) => el.classList.toggle("changed", v.changed && el.value !== el.dataset.file));
  });
  for (const b of host.querySelectorAll("button")) b.disabled = !any;
}
function springBuild(host, robot, now) {
  const set = (x, key, scale) => (ev) => {
    const v = Number(ev.target.value), all = (SPR.draft[robot] = SPR.draft[robot] || {}), d = (all[sprKey(x)] = all[sprKey(x)] || {});
    if (ev.target.value === "" || !Number.isFinite(v) || (key === "k" && v <= 0) || (key === "x0" && !x.at && v < 0)) {
      delete d[key]; ev.target.value = ev.target.dataset.file; toast("warn", key === "k" ? "the stiffness must be above 0" : "the free length is 0 or more");
    } else if (ev.target.value === ev.target.dataset.file) delete d[key]; else d[key] = v / scale;
    springLive(); springTry(robot);
  };
  // a mount point's coordinate: the whole point goes into the draft; back at the file's numbers it leaves it
  const setAt = (x, key, i) => (ev) => {
    const all = (SPR.draft[robot] = SPR.draft[robot] || {}), d = (all[sprKey(x)] = all[sprKey(x)] || {}), p = [...(d[key] || x[key])], v = Number(ev.target.value);
    if (ev.target.value === "" || !Number.isFinite(v)) { ev.target.value = mm(p[i]); toast("warn", "a mount point needs a number, in mm"); return; }
    p[i] = ev.target.value === ev.target.dataset.file ? x[key][i] : v / 1000;
    if (p.every((c, j) => c === x[key][j])) delete d[key]; else d[key] = p;
    springLive(); springTry(robot);
  };
  const mm = (v) => String(+(1000 * v).toFixed(2));
  const point = (x, key, link) => h("label", { title: `where the spring is fixed on ${link}: mm from the link's origin, along the link's own axes (they turn with it)` }, h("span", { class: "hint" }, `on ${link}`),
    ...[0, 1, 2].flatMap((i) => [h("span", { class: "hint" }, "xyz"[i]), h("input", { class: "num tiny cell", type: "number", step: 5, value: mm((((SPR.draft[robot] || {})[sprKey(x)] || {})[key] || x[key])[i]), "data-file": mm(x[key][i]), "data-spr": key + i, "aria-label": `${link} ${"xyz"[i]}, mm`, onchange: setAt(x, key, i) })]), h("span", { class: "hint" }, "mm"));
  const field = (x, key, val, scale, step, title) => {
    const file = String(+(val * scale).toFixed(3)), d = ((SPR.draft[robot] || {})[sprKey(x)] || {})[key];
    return h("input", { class: "num tiny cell", type: "number", step, value: d === undefined ? file : String(+(d * scale).toFixed(3)), "data-file": file, "data-spr": key, title, onchange: set(x, key, scale) });
  };
  SPR.rows = now.rows.map((x) => ({ x, ends: x.at ? null : [point(x, "pa", x.a), point(x, "pb", x.b)], len: h("td"), pull: h("td"), tau: h("td"), hold: h("td"), inputs: x.at
    ? [field(x, "k", x.k, 1, "any", "N m/rad"), field(x, "x0", x.q0, DEG, "any", "degrees: the joint angle where the spring gives no torque")]
    : [field(x, "k", x.k, 1, "any", "N/m: a stiffer spring pulls more at the same length"), field(x, "x0", x.s0, 1000, "any", "mm: the length at which it stops pulling. 0: the pull is stiffness × length (the coil's own length sits behind a roller)")] }));
  const J = robotCard(robot).joints.map((j) => j.name || j);
  host.replaceChildren(
    h("div", { class: "hint" }, `Real: written to ${now.file}. The right-hand columns follow at once, at the pose shown.`),
    h("table", { class: "t compact", id: "cr-spring-t" },
      h("tr", {}, ...[["spring", ""], ["stiffness", "N/m between two links; N m/rad at a joint"], ["free", "the length (mm) or the joint angle (degrees) where it gives nothing"], ["now", "its length, or the joint's angle"],
        ["pull", "stiffness × (length − free length)"], ["on joint, N m", "the torque it gives its joint"], ["motor holds, N m", "what the joint's motor must give to hold this pose, by the model, and its share of the rated torque"]].map(([t, tip]) => h("th", { title: tip }, t))),
      ...SPR.rows.flatMap((r) => [h("tr", {}, h("td", { title: r.x.at ? `a coil at ${r.x.at}` : `from ${r.x.a} to ${r.x.b}` }, r.x.name || r.x.at, " ", h("span", { class: "hint" }, J[r.x.joint].replace(/_joint$/, ""))),
        h("td", {}, r.inputs[0], h("span", { class: "hint" }, r.x.at ? " N m/rad" : " N/m")), h("td", {}, r.inputs[1], h("span", { class: "hint" }, r.x.at ? " °" : " mm")), r.len, r.pull, r.tau, r.hold),
        ...(r.ends ? [h("tr", { class: "spr-at" }, h("td", { colspan: 7 }, ...r.ends, h("div", { class: "hint" }, "The two mount points. The coil in the 3D view follows at once; a post or pin drawn in the robot's model stays where it is.")))] : [])])),
    h("div", { class: "row-actions" },
      h("button", { class: "btn small primary", id: "spr-restart", title: "write the springs into the URDF, then restart this robot's runner and controller, so that the simulation and the gravity compensation have them", onclick: () => springSave(robot, true) }, "Save and restart"),
      h("button", { class: "btn small", id: "spr-save", title: "write the springs into the URDF; the simulation and the controller keep the old ones until they restart", onclick: () => springSave(robot, false) }, "Save to file"),
      h("button", { class: "btn small", id: "spr-undo", onclick: () => { SPR.draft[robot] = {}; SPR.sig = ""; springLive(); springTry(robot); } }, "Undo the changes")));
}
async function springTry(robot) {   // the changed balancers, for the 3D view and their numbers at the pose; none: the file's again
  const now = springsNow(); if (!now || st().selected !== robot) return;
  await act("spring_try", { robot, springs: now.rows.filter((x) => !x.at && sprValues(robot, x).changed).map((x) => { const v = sprValues(robot, x); return { name: x.name, k: v.k, s0: v.x0, pa: v.pa, pb: v.pb }; }) });
}
async function springSave(robot, restart) {
  const now = springsNow(); if (!now) return;
  const springs = now.rows.filter((x) => sprValues(robot, x).changed).map((x) => { const v = sprValues(robot, x); return x.at ? { joint: x.at, k: v.k, q0: v.x0 } : { name: x.name, k: v.k, s0: v.x0, ...(v.moved ? { pa: v.pa, pb: v.pb } : {}) }; });
  if (!springs.length) return;
  const r = await act("spring_save", { robot, springs }); if (!r || r.ok === false) return;
  SPR.draft[robot] = {};
  toast("ok", `saved to ${now.file}` + (restart ? "" : ": restart the runner and the controller to use it"));
  if (!restart) return;
  const names = ((S.live && S.live.nodes && S.live.nodes.nodes) || []).filter((x) => r.robots.some((n) => x.name === "runner " + n || x.name === "controller " + n) && x.running !== false).map((x) => x.name);
  if (names.length) await act("nodes_restart", { names }); else toast("info", "no runner or controller of this robot is running here");
}

function driveFill(name) {
  (CR.drv || []).forEach((d, j) => {
    const p = driveParams(name, j);
    DRIVE_KEYS.forEach((k, i) => { const el = d.inputs[i]; if (document.activeElement !== el) el.value = p[k] === null ? "" : String(+p[k].toFixed(4)); el.classList.toggle("changed", p.changed.includes(k));
      // no driver runs a motor at its full datasheet current for long, and no gearing passes every newton metre: 1 here is a joint stronger than the real one
      const full = p.fromMotor && (k === "current" || k === "efficiency") && (p[k] ?? 1) >= 0.99;
      el.classList.toggle("full", full);
      el.title = full ? (k === "current" ? "100 % of the motor's peak current: the motor overheats within seconds there, so drivers cap it (the PAROL6's firmware runs at 85 %); the joint's peak is overstated"
                                         : "100 % efficient gearing: none is; a planetary stage passes about 0.9, a belt about 0.95, a harmonic drive 0.7-0.8; the joint's torque is overstated") : ""; });
    if (document.activeElement !== d.peak) d.peak.value = p.peak === null ? "" : String(+p.peak.toFixed(3));
    if (document.activeElement !== d.rated) d.rated.value = p.rated === null ? "" : String(+p.rated.toFixed(3));
    d.peak.classList.toggle("changed", p.changed.length > 0 && p.fromMotor); d.rated.classList.toggle("changed", p.changed.length > 0 && p.fromMotor);
    d.tag.textContent = p.changed.length ? "✎" : "";
    d.tag.title = p.changed.length ? `changed: ${p.changed.join(", ")}` : "";
  });
}

// a joint's peak or rated torque typed in: the motor's rating follows, the reduction, current and efficiency kept; a joint the file gives only output limits
// becomes a motor of ratio 1 (so every joint's limits and ratio can be edited, and saved)
function driveSetOut(name, j, k, v) {
  const x = Number(v), p = driveParams(name, j), R = robotCard(name), a = (R && R.actuator && R.actuator.joints && R.actuator.joints[j]) || {};
  if (!Number.isFinite(x) || x <= 0) { driveFill(name); return; }
  const o = (DRV.over[name] = DRV.over[name] || {}), oj = (o[j] = o[j] || {});
  const ratio = p.ratio > 0 ? p.ratio : 1, eff = p.efficiency ?? 1, cur = p.current ?? 1;
  oj.ratio = ratio; oj.efficiency = eff; oj.current = cur;
  if (!(p.motor_peak > 0)) oj.motor_peak = (Number.isFinite(a.effort_limit) && a.effort_limit > 0 ? a.effort_limit : x) / (ratio * cur * eff);
  if (!(p.motor_rated > 0) && Number.isFinite(a.rated_torque) && a.rated_torque > 0) oj.motor_rated = a.rated_torque / (ratio * eff);
  if (k === "peak") oj.motor_peak = x / (ratio * cur * eff); else oj.motor_rated = x / (ratio * eff);
  localStorage.setItem("ws.drive", JSON.stringify(DRV.over));
  driveFill(name); drawPlots(true); CR.liveAt = 0; crLive();
  if (typeof daRun === "function") daRun(true);
}

// the drive's limits as the request the server saves: every joint's motor ratings and reduction, or nothing when some joint has no motor numbers yet
function driveSaveBody(name) {
  const R = robotCard(name); if (!R) return {};
  const ps = R.joints.map((_, j) => driveParams(name, j));
  if (!ps.length || ps.some((p) => !(p.motor_peak > 0 && p.ratio > 0)) || !ps.some((p) => p.changed.length)) return {};
  const out = { motor_peak: ps.map((p) => p.motor_peak), ratio: ps.map((p) => p.ratio), current: ps.map((p) => p.current ?? 1), efficiency: ps.map((p) => p.efficiency ?? 1) };
  if (ps.every((p) => p.motor_rated > 0)) out.motor_rated = ps.map((p) => p.motor_rated);
  return out;
}

async function driveSave(name, restart) {
  const body = driveSaveBody(name);
  if (!body.motor_peak) { toast("warn", "nothing to save: change a limit, a ratio, or load a preset (every joint needs motor ratings and a ratio)"); return; }
  const r = await act("actuator_save", body); if (!r || r.ok === false) return;
  delete DRV.over[name]; localStorage.setItem("ws.drive", JSON.stringify(DRV.over));
  if (typeof ACT !== "undefined") ACT.draft[name] = {};
  toast("ok", `saved to ${r.saved.split(/[\\/]/).pop()}: ${r.keys.join(", ")}`);
  if (restart) { const names = ((S.live && S.live.nodes && S.live.nodes.nodes) || []).filter((x) => x.name.startsWith("runner") && x.name.endsWith(" " + name)).map((x) => x.name); if (names.length) await act("nodes_restart", { names }); else toast("info", "no runner node of this robot is running here"); }
  driveFill(name); drawPlots(true); CR.liveAt = 0; crLive(); if (typeof daRun === "function") daRun(true);
}

function driveSet(name, j, k, v) {
  const o = (DRV.over[name] = DRV.over[name] || {}), x = v === "" ? null : Number(v);
  if (k === "ratio" && Number.isFinite(x) && x > 0) {   // a new reduction turns the rotor's inertia by its square: the armature follows (Jm N^2)
    const old = driveParams(name, j).ratio, R = robotCard(name), a = (R && R.actuator && R.actuator.joints && R.actuator.joints[j]) || {};
    if (old > 0 && typeof ACT !== "undefined") {
      const dd = (ACT.draft[name] = ACT.draft[name] || {}), arm = dd.armature && dd.armature[j] !== undefined ? Number(dd.armature[j]) : Number(a.armature);
      if (Number.isFinite(arm)) { (dd.armature = dd.armature || {})[j] = arm * (x / old) * (x / old); if (typeof actRedraw === "function") actRedraw(); }
    }
    if (typeof ACTLIB !== "undefined" && ACTLIB.per[name] && ACTLIB.per[name][j]) { ACTLIB.per[name][j].ratio = x; ACTLIB.per[name][j].n = x; }
  }
  (o[j] = o[j] || {})[k] = Number.isFinite(x) ? x : null;
  localStorage.setItem("ws.drive", JSON.stringify(DRV.over));
  driveFill(name); drawPlots(true); CR.liveAt = 0; crLive();
}

function driveYaml(name) {
  const R = robotCard(name), P = R.joints.map((_, j) => driveParams(name, j)), f = (k) => `[${P.map((p) => (p[k] === null ? "null" : +p[k].toFixed(4))).join(", ")}]`;
  const t = ["motor_peak: " + f("motor_peak"), "motor_rated: " + f("motor_rated"), "current: " + f("current"), "ratio: " + f("ratio"), "efficiency: " + f("efficiency"),
    `# joint order: ${R.joints.join(", ")}`, `# gives peak ${P.map((p) => (p.peak === null ? "-" : p.peak.toFixed(2))).join(", ")} N m, rated ${P.map((p) => (p.rated === null ? "-" : p.rated.toFixed(2))).join(", ")} N m`].join("\n");
  const pre = $("#cr-drive-yaml");
  pre.textContent = t; pre.classList.remove("hidden");
  if (navigator.clipboard) navigator.clipboard.writeText(pre.textContent).catch(() => {});
}

function crLive() {  // the newest command and feedback of each joint (5 times a second)
  if (S.tab !== "control" || !CR.cells.length) return;
  const now = performance.now();
  if (now - CR.liveAt < 200) return;
  CR.liveAt = now;
  const r = plotRobot();
  if (!r || r.name !== mnRobotName() || r.joints.length !== CR.cells.length) return;
  const n = r.joints.length, s = TP.states[TP.states.length - 1], c = TP.cmds[TP.cmds.length - 1];
  const txt = (row, off, j, q) => { if (!row) return "–"; const v = row[1 + off * n + j]; return v === null || v === undefined || Number.isNaN(v) ? "–" : (v * q.k(r.prismatic[j])).toFixed(q.key === "vel" ? 1 : 2); };
  const lim = typeof sfLimits === "function" ? sfLimits(r.name, n) : [], th = SF.th;
  let worst = null;
  for (let j = 0; j < n; j++) {
    const cells = CR.cells[j];
    QUANT.forEach((q, i) => { cells[i].textContent = txt(c, q.off, j, q); cells[3 + i].textContent = txt(s, q.off, j, q); });
    // the safety columns: the newest state against the limits (the largest torque is kept until Reset peaks)
    const L = lim[j] || {}, q = s ? s[1 + j] : NaN, dq = s ? s[1 + n + j] : NaN, tau = s ? s[1 + 2 * n + j] : NaN, set = (cell, text, lv, tip) => {
      cell.textContent = text; cell.className = "mono" + (lv && lv !== "na" ? " sf-" + lv : ""); cell.title = tip || "";
    };
    const marg = L.real && Number.isFinite(q) ? Math.min(q - L.lower, L.upper - q) / (L.upper - L.lower) : null;
    set(cells[6], marg === null ? "–" : `${(marg * 100).toFixed(0)} %`, marg === null ? "na" : marg <= 0 ? "bad" : marg * 100 <= th.pos ? "warn" : "ok", "of the joint's range left to the nearest limit");
    const vf = L.velocity && Number.isFinite(dq) ? Math.abs(dq) / L.velocity : null;
    set(cells[7], vf === null ? "–" : `${Math.round(vf * 100)} %`, liveLv(vf, th.vel / 100), "of the speed limit");
    const tf = L.torque && Number.isFinite(tau) ? Math.abs(tau) / L.torque : null;   // against what the checks use: the rated torque where known, else the peak
    const fr = L.rated && Number.isFinite(tau) ? Math.abs(tau) / L.rated : null, fp = L.effort && Number.isFinite(tau) ? Math.abs(tau) / L.effort : null;
    const tip = (what, lim) => (Number.isFinite(tau) ? `${tau.toFixed(2)} N m of the ${what} ${+lim.toFixed(2)}` : "");
    set(cells[8], fr === null ? "–" : `${Math.round(fr * 100)} %`, liveLv(fr, th.tau / 100), L.rated ? tip("rated torque", L.rated) : "this actuator has no rated torque (the Drives card can give it one)");
    set(cells[9], fp === null ? "–" : `${Math.round(fp * 100)} %`, liveLv(fp, th.tau / 100), L.effort ? tip("peak torque", L.effort) : "no peak torque known");
    if (Number.isFinite(tau)) CR.max[j] = Math.max(CR.max[j] || 0, Math.abs(tau));
    const mr = L.rated && CR.max[j] ? CR.max[j] / L.rated : null, mp = L.effort && CR.max[j] ? CR.max[j] / L.effort : null;
    set(cells[10], mr === null ? "–" : `${Math.round(mr * 100)} %`, liveLv(mr, th.tau / 100), `the largest torque since Reset peaks: ${(CR.max[j] || 0).toFixed(2)} N m`);
    set(cells[11], mp === null ? "–" : `${Math.round(mp * 100)} %`, liveLv(mp, th.tau / 100), `the largest torque since Reset peaks: ${(CR.max[j] || 0).toFixed(2)} N m`);
    if (tf !== null && (!worst || tf > worst.tf)) worst = { j, tf, L, tau };
  }
  // the model column: the holding torque by the arm's model (the live event's model, app.py _model_tau)
  const M = S.live && S.live.model;
  for (let j = 0; j < n; j++) {
    const cells = CR.cells[j], L = lim[j] || {};
    if (!M || M.robot !== r.name || !M.tau || M.tau.length !== n) { cells[12].textContent = cells[13].textContent = "–"; continue; }
    cells[12].textContent = M.tau[j].toFixed(2);
    const fr = (M.friction || [])[j] || 0, d = M.measured[j] - M.tau[j], tol = Math.max(0.05, 0.03 * (L.rated || L.effort || 0)) + fr;
    cells[13].textContent = M.still ? (d >= 0.005 ? "+" : "") + (Math.abs(d) < 0.005 ? 0 : d).toFixed(2) : "moving";
    cells[13].className = "mono" + (M.still ? (Math.abs(d) <= tol ? " sf-ok" : " sf-warn") : "");
    cells[13].title = M.still ? `measured ${M.measured[j].toFixed(3)} less the model ${M.tau[j].toFixed(3)} N m${M.push ? " (the model counts the push)" : ""}${fr ? `. Standing still, the joint's dry friction (${fr.toFixed(3)} N m) can carry part of the load: the drive's torque is anywhere in the model ± ${fr.toFixed(3)}` : ""}` : "the arm is moving: the model holds for an arm standing still";
  }
  if (typeof driveFill === "function" && CR.drv) driveFill(r.name);
  // where the arm is closest to its limits now: the joint that gives out first
  const bn = $("#cr-bn");
  if (bn) {
    // why the arm may stand still: a collision hold (the runner ignores every command), or joints at the end of their range
    const trk = typeof tkRobot === "function" ? tkRobot() : null, hold = trk && trk.tasks.find((x) => x.kind === "collision" && x.state === "running");
    const atLim = r.joints.filter((_, j) => lim[j] && lim[j].real && Number.isFinite(s && s[1 + j]) && Math.min(s[1 + j] - lim[j].lower, lim[j].upper - s[1 + j]) <= 0.01 * (lim[j].upper - lim[j].lower));
    const why = [hold ? h("span", { class: "pill bad", title: hold.message }, "collision hold: " + hold.message.replace(/^holding: /, "").replace(/;.*/, "")) : null,
      atLim.length ? h("span", { class: "pill mid", title: "at the end of its range: a command past it cannot move it" }, "at its limit: " + atLim.join(", ")) : null];
    if (!worst) bn.replaceChildren(...why);
    else {
      const lv = liveLv(worst.tf, th.tau / 100), top = CR.max.reduce((m, v, i) => { const f = lim[i] && lim[i].torque ? v / lim[i].torque : 0; return f > m.v ? { v: f, i } : m; }, { v: 0, i: -1 });
      bn.className = "cr-bn";
      // over the rated (continuous) torque but under the peak: the drive holds it, warming: a time limit, not a stop. Over the peak: it clips
      const L = lim[worst.j] || {}, pk = L.effort > 0 ? Math.abs(worst.tau) / L.effort : null, thermal = worst.tf > 1 && L.rated && pk !== null && pk < 1;
      bn.replaceChildren(h("span", { class: "pill " + (thermal ? "mid" : lv === "bad" ? "bad" : lv === "warn" ? "mid" : "good"),
        title: thermal ? `${r.joints[worst.j]} needs ${Math.abs(worst.tau).toFixed(2)} N m: more than its rated ${L.rated.toFixed(1)} N m (what it holds for ever without overheating), ${Math.round(pk * 100)} % of its peak ${L.effort.toFixed(1)} N m. It holds the pose, warming up: for minutes, not for ever.` : "the joint nearest its torque limit now" },
        `bottleneck now: ${r.joints[worst.j]} ${Math.round(worst.tf * 100)} % of rated` + (pk !== null ? ` · ${Math.round(pk * 100)} % of peak` : "")),
        thermal ? h("span", { class: "hint" }, "above the continuous rating, below the peak: it holds, but heats") : null,
        ...why, top.i >= 0 ? h("span", { class: "hint" }, `largest since reset: ${r.joints[top.i]} ${Math.round(top.v * 100)} % of its ${lim[top.i] && lim[top.i].rated ? "rated" : "peak"} torque`) : null);
    }
  }
}

// ---- the live window over the 3D view: opened by the toolbar's Plots only; moved by its head, sized by its corner, folded, closed ----
function liveFloat(show) {
  const f = $("#live-float");
  f.classList.toggle("hidden", !show);
  $("#q-live").classList.toggle("active", show);
  localStorage.setItem("ws.live", show ? "1" : "0");
  if (show && st()) { renderMonitor(); rebuildPlots(); }
}

function wireLiveFloat() {
  const f = $("#live-float"), head = $("#live-head");
  let pos = JSON.parse(localStorage.getItem("ws.livepos2") || "null");
  if (pos && (parseInt(pos.width) < 560 || (pos.height && parseInt(pos.height) < 380))) pos = null;   // too small to read: the default
  if (pos) { f.style.left = pos.left; f.style.top = pos.top; f.style.bottom = pos.top ? "auto" : ""; f.style.width = pos.width; f.style.height = pos.height; }
  const keep = () => localStorage.setItem("ws.livepos2", JSON.stringify({ left: f.style.left, top: f.style.top,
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
  $("#live-max").addEventListener("click", () => {   // fill the 3D view, or go back to where it was
    const big = f.classList.toggle("big");
    if (big) { f.dataset.was = JSON.stringify({ l: f.style.left, t: f.style.top, w: f.style.width, h: f.style.height, b: f.style.bottom }); f.style.left = "8px"; f.style.top = "8px"; f.style.bottom = "auto"; f.style.width = "calc(100% - 16px)"; f.style.height = "calc(100% - 16px)"; }
    else { const o = JSON.parse(f.dataset.was || "{}"); f.style.left = o.l || ""; f.style.top = o.t || ""; f.style.bottom = o.b || ""; f.style.width = o.w || ""; f.style.height = o.h || ""; }
    if (liveOn()) drawPlots(true);
  });
  $("#live-min").addEventListener("click", () => { f.classList.toggle("folded"); if (liveOn()) drawPlots(true); });
  $("#q-live").addEventListener("click", () => liveFloat(f.classList.contains("hidden")));
  // never opened by itself: it covers the 3D view; the toolbar's Plots opens it (its place and size are kept)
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
  $("#cr-rec").addEventListener("click", toggleRecord);
  $$("#cr-dur button").forEach((b) => b.addEventListener("click", () => { MN.recDur = b.dataset.d; renderCtlRecord(true); }));
  for (const id of ["#cr-t0", "#cr-t1"]) $(id).addEventListener("change", () => {
    const a = $("#cr-t0").value.trim(), b = $("#cr-t1").value.trim();
    setSlice(a === "" ? null : +a, b === "" ? null : +b);
  });
  $("#cr-all").addEventListener("click", () => setSlice(null, null));
  $("#cr-monitor").addEventListener("click", () => { const x = mnRec(); if (x) openRecording(mnRobotName(), x.id); });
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
  $("#cr-reset").addEventListener("click", () => { CR.max = (CR.max || []).map(() => 0); CR.liveAt = 0; crLive(); });
  $("#cr-plots").addEventListener("click", () => liveFloat(true));
  $("#cr-resetj").addEventListener("click", async () => {   // the runner puts the joints back; then the controller holds there
    const robot = (typeof tkState === "function" && tkState().selected) || null;
    const res = await act("tasks_start", { robot, kind: "reset", params: {} });
    if (!res.ok) return;
    toast("info", "the joints put back; the arm is held there");
    setTimeout(() => act("tasks_start", { robot, kind: "hold", params: { here: "initial" } }), 400);
    CR.max = (CR.max || []).map(() => 0);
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
plotsLive = function (ev) { if (ev) { MN.link = ev.link; if (S.tab === "monitor" || liveOn()) renderMonitorLive(); } _plotsLive(ev); if (ev && S.tab === "control") crLive(); };  // eslint-disable-line no-global-assign

wireMonitor();
if (st()) renderMonitor();
