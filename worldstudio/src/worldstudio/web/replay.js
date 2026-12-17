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

const rpState = () => st() && st().replay;  // per robot: joints, limits, q, home, links
const rpRobot = () => rpState() && rpState()[RP.robot];
const unitK = (r, i) => (r.prismatic[i] ? 1000 : DEG);   // rad -> ° (m -> mm)
const unitS = (r, i) => (r.prismatic[i] ? "mm" : "°");

function design(name) {
  const r = rpState()[name];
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
    feedforward: $("#rp-ff").checked, gains: { kp: +$("#rp-kps").value, kd: +$("#rp-kds").value } };
}

// ---- the panel ----
function renderReplay() {
  const R = rpState();
  if (!R || !st().tasks) return;
  RP.robot = st().tasks.selected in R ? st().tasks.selected : Object.keys(R)[0];
  if ($("#rp-initial").dataset.robot !== RP.robot) { buildInitial(); buildGens(); schedulePreview(); }
  renderDesigns();
}

// ---- designs kept in the robot's config (replays:) ----
function renderDesigns() {
  const r = robotCard(RP.robot), names = Object.keys((r && r.replays) || {});
  const sel = $("#rp-designs"), sig = RP.robot + names.join();
  if (sel.dataset.sig !== sig) {
    sel.dataset.sig = sig;
    sel.replaceChildren(...(names.length ? names.map((n) => h("option", { value: n }, n)) : [h("option", { value: "" }, "(none in the config)")]));
  }
  $("#rp-load").disabled = $("#rp-delete").disabled = !names.length;
}

function applyDesign(name, x) {  // a config's design (rad) into the editor (degrees, mm)
  const r = rpRobot(), d = design(RP.robot);
  d.initial = x.initial ? [...x.initial] : (r.q ? [...r.q] : r.joints.map(() => 0));
  d.imported = x.imported || null;
  r.joints.forEach((j, i) => {
    const g = (x.joints || {})[j] || { kind: "hold" }, k = unitK(r, i), out = { kind: g.kind || "hold" };
    for (const [key, , def] of KIND_PARAMS[out.kind]) {
      if (key === "keys") out.keys = (g.keys || []).map(([t, v]) => `${t}:${+(v * k).toFixed(3)}`).join(", ") || def;
      else out[key] = g[key] === undefined ? def : ANGLE_KEYS.has(key) ? +(g[key] * (key === "phase" ? DEG : k)).toFixed(4) : g[key];
    }
    d.gens[j] = out;
  });
  const setv = (id, v) => { if (v !== undefined && v !== null) $(id).value = v; };
  setv("#rp-dur", x.duration); setv("#rp-rate", x.rate); setv("#rp-taper", x.taper);
  const st0 = x.settle || {};
  setv("#rp-tolq", st0.tol_q !== undefined ? +(st0.tol_q * DEG).toFixed(4) : undefined);
  setv("#rp-toldq", st0.tol_dq !== undefined ? +(st0.tol_dq * DEG).toFixed(4) : undefined);
  setv("#rp-hold", st0.hold); setv("#rp-timeout", st0.timeout);
  if (x.feedforward !== undefined) $("#rp-ff").checked = !!x.feedforward;
  setv("#rp-kps", x.gains ? x.gains.kp : 1); setv("#rp-kds", x.gains ? x.gains.kd : 1);
  $("#rp-name").value = name;
  buildInitial(); buildGens(); schedulePreview();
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
  if (!r || !p || S.tab !== "control") return;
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
function wireReplay() {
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
  $("#rp-load").addEventListener("click", async () => {
    const name = $("#rp-designs").value;
    if (!name) return;
    const res = await act("replay_load", { robot: RP.robot, name });
    if (res.ok) { applyDesign(name, res.design); toast("info", `design ${name} loaded`); }
  });
  $("#rp-save").addEventListener("click", async () => {
    const name = $("#rp-name").value.trim();
    if (!name) return toast("error", "a name for the design first");
    const res = await act("replay_save", { robot: RP.robot, name, design: designJSON() });
    if (res.ok) { const r = robotCard(RP.robot); if (r) r.replays = res.replays; renderDesigns(); $("#rp-designs").value = name; }
  });
  $("#rp-delete").addEventListener("click", async () => {
    const name = $("#rp-designs").value;
    if (!name || !confirm(`Remove the design "${name}" from ${RP.robot}'s config?`)) return;
    const res = await act("replay_delete", { robot: RP.robot, name });
    if (res.ok) { const r = robotCard(RP.robot); if (r) r.replays = res.replays; renderDesigns(); }
  });
  window.addEventListener("resize", drawPreview);
}

// replay.js loads after app.js, whose start has already run: wire this tab now (and draw it if the state is in)
wireReplay();
if (st()) renderReplay();
