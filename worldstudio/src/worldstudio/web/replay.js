// World Studio: the Replay tab. A joint trajectory designed here (an initial state; a generator per joint, or a CSV's
// waypoints), previewed (plots, a see-through robot in 3D), sent to the robot's teleop controller (robotnode: to the
// initial state, steady, replay, every step recorded), its recording plotted and exported. Uses app.js's helpers.
"use strict";

const RP = { robot: null, designs: {}, preview: null, rec: null, recData: null, phases: "replay", playing: null,
  ghostAt: 0, timer: null, lastSamples: {} };
const KIND_PARAMS = {
  hold: [["offset", "offset °", 0]],
  sine: [["amp", "amp °", 10], ["freq", "Hz", 0.5], ["phase", "phase °", 0], ["offset", "offset °", 0]],
  chirp: [["amp", "amp °", 10], ["f0", "f0 Hz", 0.1], ["f1", "f1 Hz", 2], ["offset", "offset °", 0]],
  square: [["amp", "amp °", 10], ["freq", "Hz", 0.25], ["rise", "rise s", 0.3], ["offset", "offset °", 0]],
  triangle: [["amp", "amp °", 10], ["freq", "Hz", 0.25], ["offset", "offset °", 0]],
  keyframes: [["keys", "t s : angle °, …", "1:0, 3:20, 5:0"]],
};
const ANGLE_KEYS = new Set(["amp", "phase", "offset"]);

const rpState = () => st() && st().replay;
const rpRobot = () => rpState() && rpState().robots[RP.robot];
const unitK = (r, i) => (r.prismatic[i] ? 1000 : DEG);   // rad -> ° (m -> mm)
const unitS = (r, i) => (r.prismatic[i] ? "mm" : "°");

function design(name) {
  const r = rpState().robots[name];
  if (!RP.designs[name]) {
    RP.designs[name] = { initial: r.q ? [...r.q] : r.joints.map(() => 0), gens: Object.fromEntries(r.joints.map((j, i) =>
      [j, i === 0 ? { kind: "sine", amp: 10, freq: 0.5, phase: 0, offset: 0 } : { kind: "hold", offset: 0 }])), imported: null };
  }
  return RP.designs[name];
}

function designJSON() {
  const r = rpRobot(), d = design(RP.robot);
  const joints = {};
  r.joints.forEach((j, i) => {
    const g = d.gens[j], k = unitK(r, i), out = { kind: g.kind };
    for (const [key] of KIND_PARAMS[g.kind]) {
      if (key === "keys") {
        out.keys = String(g.keys || "").split(",").map((x) => x.trim()).filter(Boolean).map((p) => {
          const [ts, vs] = p.split(":"); return [+ts, +vs / k];
        }).filter((p) => isFinite(p[0]) && isFinite(p[1]));
      } else out[key] = ANGLE_KEYS.has(key) ? (+g[key] || 0) / (key === "phase" ? DEG : k) : +g[key] || 0;
    }
    joints[j] = out;
  });
  return { robot: RP.robot, duration: +$("#rp-dur").value, rate: +$("#rp-rate").value, taper: +$("#rp-taper").value,
    initial: d.initial, joints, imported: d.imported,
    settle: { tol_q: +$("#rp-tolq").value / DEG, tol_dq: +$("#rp-toldq").value / DEG, hold: +$("#rp-hold").value,
      timeout: +$("#rp-timeout").value },
    feedforward: $("#rp-ff").checked };
}

// ---- the panel ----
function renderReplay() {
  const R = rpState();
  if (!R) return;
  const names = Object.keys(R.robots);
  if (!RP.robot || !R.robots[RP.robot]) RP.robot = R.selected in R.robots ? R.selected : names[0];
  const sel = $("#rp-robot");
  if (sel.dataset.sig !== names.join()) { sel.replaceChildren(...names.map((n) => h("option", { value: n }, n))); sel.dataset.sig = names.join(); }
  sel.value = RP.robot;
  const r = rpRobot();
  if ($("#rp-initial").dataset.robot !== RP.robot) { buildInitial(); buildGens(); buildRecPlots(); schedulePreview(); }
  renderStatus(); renderRecs();
}

function renderStatus() {
  const r = rpRobot();
  if (!r) return;
  const s = r.status, snd = r.sending;
  const busy = s && s.command === "task" && ["approach", "settle", "replay"].includes(s.phase);
  $("#rp-status").replaceChildren(
    r.controller === "reach" ? h("span", { class: "hint" }, "this config's controller is reach: tasks need controller.kind teleop") : null,
    snd ? h("span", { class: "pill " + (snd.state === "taken" ? "good" : snd.state === "failed" ? "bad" : "mid") },
      `task ${snd.id}: ${snd.state === "sending" ? `sending ${snd.count} waypoints (try ${snd.attempt})` : snd.state}`) : null,
    s ? h("span", { class: "pill " + (busy ? "mid" : s.state === "error" ? "bad" : "neutral"), title: "the controller's RunStatus" },
      `${s.command} · ${s.phase} · ${s.state}`) : h("span", { class: "pill neutral" }, "no controller"),
    s && s.message ? h("span", { class: "hint", style: "width:100%" }, s.message) : null,
    snd && snd.state === "failed" ? h("div", { class: "issue error", style: "width:100%" }, h("b", {}, "send"), snd.message) : null);
  const tc = $("#tab-rp");
  tc.textContent = busy ? "●" : ""; tc.className = "count" + (busy ? " warn" : "");
}

function buildInitial() {
  const r = rpRobot(), d = design(RP.robot);
  $("#rp-initial").dataset.robot = RP.robot;
  $("#rp-initial").replaceChildren(...r.joints.map((j, i) => h("label", { title: j }, h("span", {}, j),
    h("input", { class: "num tiny", type: "number", step: "1", "data-ini": i, value: (d.initial[i] * unitK(r, i)).toFixed(2),
      onchange: (ev) => { d.initial[i] = +ev.target.value / unitK(r, i); schedulePreview(); } }), unitS(r, i))));
}

function buildGens() {
  const r = rpRobot(), d = design(RP.robot);
  const rows = [];
  r.joints.forEach((j) => {
    const g = d.gens[j];
    const params = h("span", { class: "ps" });
    const fill = () => params.replaceChildren(...KIND_PARAMS[g.kind].map(([key, label, def]) => {
      if (g[key] === undefined) g[key] = def;
      return h("label", {}, label + " ", h("input", { class: key === "keys" ? "text" : "num", type: key === "keys" ? "text" : "number",
        step: "any", value: g[key], oninput: (ev) => { g[key] = key === "keys" ? ev.target.value : +ev.target.value; schedulePreview(); } }));
    }));
    fill();
    rows.push(h("span", { class: "jn", title: j }, j),
      h("select", { onchange: (ev) => { g.kind = ev.target.value; fill(); schedulePreview(); } },
        ...Object.keys(KIND_PARAMS).map((k) => h("option", { value: k, selected: g.kind === k ? true : null }, k))),
      params);
  });
  $("#rp-gens").replaceChildren(...rows);
  const imp = design(RP.robot).imported;
  $("#rp-gens").classList.toggle("hidden", !!imp);
  $("#rp-clear-import").classList.toggle("hidden", !imp);
  $("#rp-import-note").textContent = imp ? `${imp.t.length} waypoints imported, ${(imp.t[imp.t.length - 1] - imp.t[0]).toFixed(2)} s` : "";
}

// ---- the preview: plots, the checks, the see-through robot ----
function schedulePreview() { clearTimeout(RP.timer); RP.timer = setTimeout(runPreview, 250); }

async function runPreview() {
  if (!rpRobot()) return;
  const res = await act("replay_preview", { robot: RP.robot, design: designJSON() });
  if (!res.ok) { RP.preview = null; $("#rp-issues").replaceChildren(h("div", { class: "issue error" }, h("b", {}, "design"), res.error || "")); return; }
  RP.preview = res;
  $("#rp-pinfo").textContent = `${res.count} waypoints · ${res.duration.toFixed(2)} s`;
  const cls = { error: "error", warn: "warning" };
  $("#rp-issues").replaceChildren(...(res.issues.length ? res.issues.map((i) => h("div", { class: `issue ${cls[i.level]}` }, h("b", {}, i.joint), i.message))
    : [h("div", { class: "issue info" }, h("b", {}, "checks"), "within every joint's range, speed and acceleration limits")]));
  drawPreview();
  setGhost(+$("#rp-scrub").value / 1000 * res.duration);
}

function buildPreviewGrid(r) {
  const kids = [h("span"), h("span", { class: "hd" }, "position"), h("span", { class: "hd" }, "velocity (from the angles)"), h("span")];
  r.joints.forEach((j, i) => kids.push(h("span", { class: "jn", title: j }, j), h("canvas", { "data-pj": i, "data-pq": "q" }),
    h("canvas", { "data-pj": i, "data-pq": "v" }), h("span")));
  $("#rp-plots").replaceChildren(...kids);
  $("#rp-plots").dataset.robot = RP.robot;
}

function drawPreview() {
  const r = rpRobot(), p = RP.preview;
  if (!r || !p || S.tab !== "replay") return;
  if ($("#rp-plots").dataset.robot !== RP.robot) buildPreviewGrid(r);
  const css = getComputedStyle(document.documentElement);
  const ink = { grid: css.getPropertyValue("--line").trim(), text: css.getPropertyValue("--muted").trim(), cross: css.getPropertyValue("--line-hover").trim() };
  const t = p.t, T = p.duration, now = +$("#rp-scrub").value / 1000 * T;
  for (const c of document.querySelectorAll("#rp-plots canvas")) {
    const i = +c.dataset.pj, k = unitK(r, i);
    let pts = t.map((x, n) => [x, p.q[n][i] * k]);
    if (c.dataset.pq === "v") pts = pts.slice(1).map(([x, y], n) => [x, (y - pts[n][1]) / Math.max(x - pts[n][0], 1e-9)]);
    const lo = r.limits.lower[i] * k, hi = r.limits.upper[i] * k;
    const series = [{ pts, color: SERIES.meas, dash: false }];
    if (c.dataset.pq === "q" && Math.abs(lo) < 1e8) {  // the range, where the motion comes near it
      const mn = Math.min(...pts.map((x) => x[1])), mx = Math.max(...pts.map((x) => x[1])), span = Math.max(mx - mn, 1);
      if (mn - lo < span) series.push({ pts: [[0, lo], [T, lo]], color: "#dc2626", dash: true });
      if (hi - mx < span) series.push({ pts: [[0, hi], [T, hi]], color: "#dc2626", dash: true });
    }
    const saved = TP.hoverT; TP.hoverT = now;
    drawChart(c, series, 0, T, c.dataset.pq === "q" ? unitS(r, i) : unitS(r, i) + "/s", ink);
    TP.hoverT = saved;
  }
}

function qAt(time) {
  const p = RP.preview;
  if (!p) return null;
  const t = p.t;
  let k = 0;
  while (k < t.length - 2 && t[k + 1] < time) k++;
  const s = Math.min(Math.max((time - t[k]) / Math.max(t[k + 1] - t[k], 1e-9), 0), 1);
  return p.q[k].map((v, i) => v + s * (p.q[k + 1][i] - v));
}

let ghostTimer = null, ghostPending = null;
function setGhost(time) {
  ghostPending = qAt(time);
  $("#rp-scrub-t").textContent = `${time.toFixed(2)} s`;
  if (ghostTimer) return;
  ghostTimer = setTimeout(() => { ghostTimer = null; if (ghostPending) act("replay_ghost", { robot: RP.robot, q: ghostPending }); }, 60);
}

function playPreview() {
  if (RP.playing) { clearInterval(RP.playing); RP.playing = null; $("#rp-play").textContent = "▶ Play"; return; }
  if (!RP.preview) return;
  const T = RP.preview.duration, t0 = performance.now() - (+$("#rp-scrub").value / 1000) * T * 1000;
  $("#rp-play").textContent = "■ Stop";
  RP.playing = setInterval(() => {
    const t = (performance.now() - t0) / 1000;
    if (t > T) { playPreview(); return; }
    $("#rp-scrub").value = Math.round(t / T * 1000);
    setGhost(t); drawPreview();
  }, 50);
}

// ---- the recordings ----
function renderRecs() {
  const r = rpRobot();
  if (!r) return;
  const recs = r.recordings;
  const line = (x) => (x.phase ? `${x.phase}${x.tr !== null ? ` · ${x.tr.toFixed(2)} s` : ""}` : "nothing yet");
  const count = (x) => `${x.replay} replay samples` + (x.duration ? ` of ${x.duration.toFixed(2)} s` : "");
  const sig = RP.robot + "|" + RP.rec + "|" + recs.map((x) => x.id + (x.replay && !x.torque ? "n" : "")).join(",");
  if ($("#rp-recs").dataset.sig === sig) {  // the same rows: their numbers in place (a click is not lost to a rebuild)
    for (const x of recs) {
      const row = document.querySelector(`#rp-recs [data-rec="${x.id}"]`);
      if (row) { row.querySelector(".cnt").textContent = count(x); row.querySelector(".meta").textContent = line(x); }
    }
  } else {
  $("#rp-recs").dataset.sig = sig;
  $("#rp-recs").replaceChildren(...(recs.length ? recs.map((x) => h("div", { "data-rec": x.id,
    class: "rp-rec" + (RP.rec === x.id ? " selected" : ""), onclick: () => { RP.rec = x.id; renderRecs(); loadRec(); },
  }, h("b", {}, `task ${x.id}`), h("span", { class: "hint" }, new Date(x.started * 1000).toLocaleTimeString()),
    h("span", { class: "cnt" }, count(x)),
    x.replay && !x.torque ? h("span", { class: "pill mid", title: "the robot reports no torque (NaN): no torque sensor" }, "no torque") : null,
    h("span", { class: "meta" }, line(x)))) :
    [h("div", { class: "empty" }, "No recordings yet: send a task.")]));
  }
  for (const [id, fmt] of [["#rp-csv", "csv"], ["#rp-json", "json"], ["#rp-npz", "npz"]]) {
    const a = $(id);
    if (RP.rec) { a.href = `/api/export?robot=${encodeURIComponent(RP.robot)}&id=${RP.rec}&format=${fmt}&phases=${RP.phases}`; a.classList.remove("disabled"); a.removeAttribute("aria-disabled"); }
    else { a.removeAttribute("href"); a.setAttribute("aria-disabled", "true"); }
  }
  const cur = recs.find((x) => x.id === RP.rec);  // still recording: the plots follow
  if (cur && RP.lastSamples[cur.id] !== cur.samples) { RP.lastSamples[cur.id] = cur.samples; loadRecSoon(); }
}

let recTimer = null;
function loadRecSoon() { if (!recTimer) recTimer = setTimeout(() => { recTimer = null; loadRec(); }, 700); }

async function loadRec() {
  if (!RP.rec) return;
  const res = await api("/api/replay_data", { robot: RP.robot, id: RP.rec, phases: RP.phases });
  if (!res.ok) { RP.recData = null; $("#rp-rplots").replaceChildren(h("div", { class: "empty" }, res.error || "")); return; }
  RP.recData = res;
  if ($("#rp-rplots").dataset.robot !== RP.robot || !$("#rp-rplots canvas")) buildRecPlots();
  drawRec();
}

function buildRecPlots() {
  const r = rpRobot();
  if (!r) return;
  const svgLine = (color, dash) => { const s = document.createElementNS("http://www.w3.org/2000/svg", "svg"); s.setAttribute("width", "22"); s.setAttribute("height", "8");
    const l = document.createElementNS("http://www.w3.org/2000/svg", "line"); l.setAttribute("x1", "1"); l.setAttribute("x2", "21"); l.setAttribute("y1", "4"); l.setAttribute("y2", "4");
    l.setAttribute("stroke", color); l.setAttribute("stroke-width", "2"); if (dash) l.setAttribute("stroke-dasharray", "5 3"); s.append(l); return s; };
  $("#rp-legend").replaceChildren(h("span", {}, svgLine(SERIES.meas, false), "measured (angle, speed, torque)"),
    h("span", {}, svgLine(SERIES.cmd, true), "commanded (torque: feed-forward)"));
  const kids = [h("span"), ...["position", "velocity", "torque"].map((x) => h("span", { class: "hd" }, x))];
  r.joints.forEach((j, i) => { kids.push(h("span", { class: "jn", title: j }, j)); for (const q of ["q", "dq", "tau"]) kids.push(h("canvas", { "data-rj": i, "data-rq": q })); });
  $("#rp-rplots").replaceChildren(...kids);
  $("#rp-rplots").dataset.robot = RP.robot;
}

function drawRec() {
  const r = rpRobot(), d = RP.recData;
  if (!r || !d || S.tab !== "replay") return;
  const css = getComputedStyle(document.documentElement);
  const ink = { grid: css.getPropertyValue("--line").trim(), text: css.getPropertyValue("--muted").trim(), cross: css.getPropertyValue("--line-hover").trim() };
  const x = RP.phases === "replay" ? d.tr : d.t.map((v) => v - d.t[0]);
  const xs = x.filter((v) => v !== null);
  const t0 = Math.min(...xs), t1 = Math.max(...xs);
  const cmdOf = { q: "q_cmd", dq: "dq_cmd", tau: "tau_ff" };
  for (const c of document.querySelectorAll("#rp-rplots canvas")) {
    const i = +c.dataset.rj, q = c.dataset.rq, k = q === "tau" ? 1 : unitK(r, i);
    const pick = (arr) => arr.map((row, n) => [x[n], row && row[i] !== null ? row[i] * k : null]).filter((p) => p[0] !== null && p[1] !== null);
    const unit = q === "tau" ? (r.prismatic[i] ? "N" : "N m") : q === "dq" ? unitS(r, i) + "/s" : unitS(r, i);
    const saved = TP.hoverT; TP.hoverT = null;
    drawChart(c, [{ pts: pick(d[cmdOf[q]]), color: SERIES.cmd, dash: true }, { pts: pick(d[q]), color: SERIES.meas, dash: false }], t0, t1, unit, ink);
    TP.hoverT = saved;
  }
}

function replayLive(R) {
  if (!R || !st()) return;
  st().replay = R;
  if (S.tab === "replay") { renderStatus(); renderRecs(); }
}

function wireReplay() {
  $("#rp-robot").addEventListener("change", (ev) => { RP.robot = ev.target.value; RP.rec = null; RP.recData = null; act("replay_select", { robot: RP.robot }); renderReplay(); });
  for (const id of ["#rp-dur", "#rp-rate", "#rp-taper"]) $(id).addEventListener("input", schedulePreview);
  $("#rp-from-robot").addEventListener("click", () => {
    const r = rpRobot();
    if (!r.q) return toast("error", "no state from the robot");
    design(RP.robot).initial = [...r.q]; buildInitial(); schedulePreview();
  });
  $("#rp-show-initial").addEventListener("click", () => act("replay_ghost", { robot: RP.robot, q: design(RP.robot).initial }));
  $("#rp-scrub").addEventListener("input", (ev) => { if (RP.preview) { setGhost(+ev.target.value / 1000 * RP.preview.duration); drawPreview(); } });
  $("#rp-play").addEventListener("click", playPreview);
  $("#rp-file").addEventListener("change", async (ev) => {
    const f = ev.target.files[0];
    if (!f) return;
    const res = await act("replay_import", { robot: RP.robot, csv: await f.text(), degrees: $("#rp-deg").checked });
    ev.target.value = "";
    if (!res.ok) return;
    const d = design(RP.robot);
    d.imported = res.imported;
    d.initial = [...res.imported.q[0]];
    buildInitial(); buildGens(); schedulePreview();
  });
  $("#rp-clear-import").addEventListener("click", () => { design(RP.robot).imported = null; buildGens(); schedulePreview(); });
  $("#rp-run").addEventListener("click", async () => {
    if (RP.playing) playPreview();
    act("replay_ghost", { robot: RP.robot, q: null });  // the real robot from here on
    const res = await act("replay_run", { robot: RP.robot, design: designJSON() });
    if (res.ok) { RP.rec = res.id; toast("info", `task ${res.id}: ${res.count} waypoints sent`); renderRecs(); }
  });
  $("#rp-stop").addEventListener("click", () => act("replay_stop", { robot: RP.robot }));
  $$("#rp-phases button").forEach((b) => b.addEventListener("click", () => {
    RP.phases = b.dataset.ph; $$("#rp-phases button").forEach((x) => x.classList.toggle("active", x === b)); renderRecs(); loadRec();
  }));
  window.addEventListener("resize", () => { drawPreview(); drawRec(); });
}

// replay.js loads after app.js, whose start has already run: wire this tab now (and draw it if the state is in)
wireReplay();
if (st()) renderReplay();
