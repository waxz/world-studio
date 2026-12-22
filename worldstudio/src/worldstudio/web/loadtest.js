// The Control tab's Load test card: the torque each joint needs, and the payload it can carry.
//  1 · Workspace scan: random poses the arm can stand in; per pose the payload it holds within the rated (or the peak) torque. The weakest and the
//      strongest pose, a zoomable plot of payload against reach; a pose can be sent to the teleop target or taken as an end of the path.
//  2 · Path test: a path in joint space from a start to an end pose; static (the arm stops at each sample) or moving (one move, no stops), with the
//      payload's mass added at the tool. The server (loadtest.py) plans and measures; the percentages of the rated and the peak torque are worked
//      out here against the limits the Load check shows (the Drives card's what-if values count).
const LT = { mode: localStorage.getItem("ws.lt.mode") || "static", show: localStorage.getItem("ws.lt.show") || "rated", samples: 7, speed: 30, dwell: 2, scanN: 2000,
  payload: parseFloat(localStorage.getItem("ws.lt.payload") || "2.5"), scanKey: localStorage.getItem("ws.limit") || localStorage.getItem("ws.lt.key") || "rated", scan: null, sel: null, view: null, even: localStorage.getItem("ws.lt.even") !== "0", cloud: false, ghost: false, ranges: {} };

// the torque limit the payload is measured against, one setting for the Load test and the Drive study (so their payloads agree):
// "rated" (continuous, held for ever) or "peak" (for a moment)
function tqSetLimit(v) {
  LT.scanKey = v; localStorage.setItem("ws.limit", v);
  if (typeof ltScanRender === "function") ltScanRender();
  if (typeof hsDraw === "function") hsDraw();
}

const ltRobot = () => (typeof mnRobotName === "function" ? mnRobotName() : null);
const ltKey = (name) => `ws.lt.${name}`;
const ltPoses = (name, n) => { try { const p = JSON.parse(localStorage.getItem(ltKey(name)) || "null"); if (p && p.start && p.start.length === n && p.end.length === n) return p; } catch (e) { /* none */ } return null; };
const ltK = (R, j) => (R.prismatic[j] ? 1000 : 180 / Math.PI);   // radians (m) to the shown unit (° or mm)
const ltCurrent = (n) => { const s = TP.states[TP.states.length - 1]; return s ? Array.from({ length: n }, (_, j) => s[1 + j]) : null; };
function ltLimits(name, n) {   // the joints' limits (rad, m), finite
  const L = (st().replay && st().replay[name] && st().replay[name].limits) || {};
  return Array.from({ length: n }, (_, j) => [Math.max((L.lower || [])[j] ?? -Math.PI, -1e3), Math.min((L.upper || [])[j] ?? Math.PI, 1e3)]);
}
function ltRanges(R, name) {   // what to draw each joint from: its limits, the first (turning) joint only +-10 deg: a torque does not depend on it
  const n = R.joints.length;
  if (!LT.ranges[name] || LT.ranges[name].length !== n) {
    const lim = ltLimits(name, n);
    LT.ranges[name] = lim.map(([a, b], j) => (j === 0 && !R.prismatic[0] ? [Math.max(a, (a + b) / 2 - 0.1745), Math.min(b, (a + b) / 2 + 0.1745)] : [a, b]));
  }
  return LT.ranges[name];
}
const ltRobotCard = (name) => st().teleop.robots.find((r) => r.name === name);

function ltBuild(R, name) {
  const body = $("#lt-body");
  if (!body) return;
  const sig = name + R.joints.join() + LT.mode + LT.scanKey;
  if (body.dataset.sig === sig && body.childElementCount) return;
  body.dataset.sig = sig;
  try { ltBuild1(R, name, body); } catch (e) {   // never leave the card empty: say what went wrong, and build again at the next update
    body.dataset.sig = "";
    body.replaceChildren(h("div", { class: "hint" }, "The Load test card could not be built: " + e.message));
    console.error(e);
  }
}

function ltBuild1(R, name, body) {
  const n = R.joints.length;
  const q0 = ltCurrent(n) || Array(n).fill(0), saved = ltPoses(name, n) || { start: q0.slice(), end: q0.slice() };
  LT.start = saved.start.slice(); LT.end = saved.end.slice();
  const store = () => localStorage.setItem(ltKey(name), JSON.stringify({ start: LT.start, end: LT.end }));
  const sec = (k, title, sub) => h("div", { style: "margin:12px 0 4px;padding-top:6px;border-top:1px solid var(--line, #e5e7eb)" }, h("b", {}, `${k} · ${title}`), h("span", { class: "hint" }, "  " + sub));
  const num = (obj, k, w, tip, after) => h("input", { class: "num tiny", type: "number", step: "any", min: "0", style: `width:${w}em`, value: String(obj[k]), title: tip,
    onchange: (ev) => { const v = parseFloat(ev.target.value); if (v >= 0) { obj[k] = v; if (after) after(v); } } });
  const lbl = (t, tip) => h("span", { class: "hint", title: tip || "" }, t);
  const seg = (items, cur, fn) => h("span", { class: "seg small" }, ...items.map(([v, t, tip]) => h("button", { class: cur === v ? "active" : "", title: tip || "", onclick: () => fn(v) }, t)));

  const inp = (which, j) => h("input", { class: "num tiny", type: "number", step: "any", style: "width:5.5em",
    onchange: (ev) => { const v = parseFloat(ev.target.value); if (Number.isFinite(v)) { LT[which][j] = v / ltK(R, j); store(); } } });
  LT.inputs = { start: R.joints.map((_, j) => inp("start", j)), end: R.joints.map((_, j) => inp("end", j)) };
  LT.fill = () => ["start", "end"].forEach((w) => R.joints.forEach((_, j) => { const el = LT.inputs[w][j]; if (document.activeElement !== el) el.value = String(+(LT[w][j] * ltK(R, j)).toFixed(2)); }));
  const setPose = (which, q) => { if (q) { LT[which] = q.slice(); store(); LT.fill(); } };
  LT.setPose = setPose;
  const rebuild = () => { body.dataset.sig = ""; ltBuild(R, name); };

  body.replaceChildren(
    h("div", { class: "row-actions" }, h("b", {}, "Payload"), num(LT, "payload", 4.5, "the mass at the tool (kg): the scan and the tests both use it", (v) => { localStorage.setItem("ws.lt.payload", String(v)); ltScanRender(); }), lbl("kg at the tool"),
      lbl("   limit"), seg([["rated", "rated torque", "what a joint holds for ever (heat)"], ["peak", "peak torque", "what it gives for a moment"]], LT.scanKey, (v) => { tqSetLimit(v); rebuild(); }), h("span", { class: "hint" }, "(shared with the Drive study)")),

    sec(1, "Workspace scan", "where the arm is weak or strong"),
    h("div", { class: "row-actions" }, h("button", { id: "lt-scan-run", class: "btn small primary", title: "poses within the sampling ranges, no self-collision, tool above the base plane", onclick: () => ltScan(R, name) }, "Scan"),
      num(LT, "scanN", 5, "poses to find (100 to 8000)"), lbl("poses"),
      seg([[true, "even in reach", "the poses spread evenly over the tool's reach and height"], [false, "random angles", "plain random joint angles: they crowd near the base"]], LT.even, (v) => { LT.even = v; localStorage.setItem("ws.lt.even", v ? "1" : "0"); rebuild(); }),
      h("button", { class: "btn small", title: "the scan's tool positions in the 3D view, coloured: blue holds the payload, orange does not", onclick: () => { LT.cloud = !LT.cloud; ltShow3d(); rebuild(); } }, LT.cloud ? "Hide samples in 3D" : "Show samples in 3D"),
      h("span", { id: "lt-scan-msg", class: "hint" })),
    h("details", {}, h("summary", { class: "hint" }, "sampling space: the range each joint is drawn from"),
      h("table", { class: "t" }, h("tr", {}, h("th", {}, "joint"), h("th", {}, "from"), h("th", {}, "to"), h("th", {}, "limits")),
        ...R.joints.map((jn, j) => { const rg = ltRanges(R, name)[j], k = ltK(R, j), lim = ltLimits(name, n)[j];
          const e = (i) => h("input", { class: "num tiny", type: "number", step: "any", style: "width:5.5em", value: String(+(rg[i] * k).toFixed(1)), onchange: (ev) => { const v = parseFloat(ev.target.value); if (Number.isFinite(v)) rg[i] = v / k; } });
          return h("tr", {}, h("td", {}, jn, " ", h("span", { class: "hint" }, R.prismatic[j] ? "mm" : "°")), h("td", {}, e(0)), h("td", {}, e(1)), h("td", { class: "hint mono" }, `${(lim[0] * k).toFixed(0)} … ${(lim[1] * k).toFixed(0)}`)); })),
      h("div", { class: "row-actions" }, h("button", { class: "btn small", onclick: () => { delete LT.ranges[name]; rebuild(); } }, "Reset the ranges"),
        h("button", { class: "btn small", title: "every joint over its whole range", onclick: () => { LT.ranges[name] = ltLimits(name, n).map((x) => x.slice()); rebuild(); } }, "Full limits"),
        lbl("the first joint turns the arm about the vertical: its angle does not change a torque, so a narrow range leaves the poses to the other joints"))),
    h("div", { id: "lt-scan" }),

    sec(2, "Path test", "the torque along a path from a start to an end pose, with the payload"),
    h("div", { class: "tscroll" }, h("table", { class: "t", id: "lt-poses" },
      h("tr", {}, h("th", {}, "joint"), h("th", {}, "start ", h("button", { class: "btn small", title: "the arm's pose now", onclick: () => setPose("start", ltCurrent(n)) }, "now")),
        h("th", {}, "end ", h("button", { class: "btn small", title: "the arm's pose now", onclick: () => setPose("end", ltCurrent(n)) }, "now"))),
      ...R.joints.map((jn, j) => h("tr", {}, h("td", {}, jn, " ", h("span", { class: "hint" }, R.prismatic[j] ? "mm" : "°")), h("td", {}, LT.inputs.start[j]), h("td", {}, LT.inputs.end[j]))))),
    h("div", { class: "row-actions" },
      h("button", { class: "btn small", title: "the scan's weakest pose to its strongest", onclick: () => ltExtremes() }, "Weakest → strongest"),
      h("button", { class: "btn small", title: "two random poses of the scan", onclick: () => ltRandom(name) }, "Random path"), lbl("(from the scan; or type the poses)")),
    h("div", { class: "row-actions" }, lbl("test"), seg([["static", "Static", "the arm stops at each sample: the holding torque by reach"], ["moving", "Moving", "one move, no stops: gravity plus the motion's own torque"]], LT.mode, (v) => { LT.mode = v; localStorage.setItem("ws.lt.mode", v); rebuild(); }),
      ...(LT.mode === "static" ? [lbl("samples"), num(LT, "samples", 4, "poses along the path, the two ends included (2 to 60)"), lbl("dwell s"), num(LT, "dwell", 4, "how long the arm stands at each sample")] : []),
      lbl(LT.mode === "static" ? "move °/s" : "peak °/s"), num(LT, "speed", 4, "the peak joint speed of a move (the joint that travels farthest)"),
      h("span", { class: "hint" }, LT.mode === "static" ? "how fast the arm goes from one sample to the next" : "the top speed of the joint that travels farthest; the others scale down so all arrive together. Faster: more torque to accelerate")),
    h("div", { class: "row-actions" },
      h("button", { id: "lt-run", class: "btn small primary", onclick: () => ltStart(R, name) }, "Run"),
      h("button", { id: "lt-stop", class: "btn small", onclick: () => act("loadtest_stop", { robot: name }) }, "Stop"),
      h("button", { class: "btn small", onclick: () => act("loadtest_clear", { robot: name }) }, "Clear"),
      h("button", { class: "btn small", onclick: () => ltCsv(R, name) }, "CSV"),
      h("span", { id: "lt-msg", class: "hint" })),
    h("div", { id: "lt-out" }));
  LT.fill();
  ltScanRender();
}

async function ltStart(R, name) {
  await act("loadtest_start", { robot: name, mode: LT.mode, start: LT.start, end: LT.end, samples: Math.round(LT.samples),
    speed: LT.speed * (Math.PI / 180), dwell: LT.dwell, payload: LT.payload });
}

function ltLevel(f) { return f === null ? "" : f > 1 ? " sf-bad" : f > 0.8 ? " sf-warn" : " sf-ok"; }

function ltRows(R, name, run) {
  const n = R.joints.length, lim = typeof sfLimits === "function" ? sfLimits(name, n) : [];
  const moving = run.mode === "moving";
  return run.rows.map((r) => {
    const tau = r.n ? (moving ? r.tau_max : r.tau_max) : null;   // the largest |torque| of the samples that stood (static) or passed (moving)
    return { r, frac: (tau || []).map((t, j) => ({ rated: lim[j] && lim[j].rated ? t / lim[j].rated : null, peak: lim[j] && lim[j].effort ? t / lim[j].effort : null, nm: t })) };
  });
}

function ltRender() {
  if (S.tab !== "control") return;
  const name = ltRobot(), R = name && st().teleop.robots.find((r) => r.name === name);
  if (!R || !$("#lt-body")) return;
  ltBuild(R, name);
  const ds = JSON.stringify(DRV.over[name] || {});
  if (LT.scanSig !== ds) { LT.scanSig = ds; ltScanRender(); }   // the what-if drives change what a pose carries
  const run = st().loadtest && st().loadtest[name];
  const msg = $("#lt-msg"), out = $("#lt-out");
  const busy = run && (run.state === "planning" || run.state === "running");
  $("#lt-run").disabled = !!busy; $("#lt-stop").disabled = !busy;
  if (!run) { msg.textContent = ""; out.replaceChildren(); out.dataset.sig = ""; return; }
  msg.textContent = `${run.state}: ${run.message}${busy && run.progress ? ` · ${Math.round(run.progress * 100)} %` : ""} · ${run.mode} test, ${run.payload || 0} kg, ${run.duration.toFixed(0)} s`;
  const rows = ltRows(R, name, run), n = R.joints.length;
  const sig = JSON.stringify([run.wall, run.state, run.rows.length, run.rows.map((r) => r.n), run.rows.filter((r) => r.tau_model).length, LT.show, LT.hasDrv = JSON.stringify(DRV.over[name] || {})]);
  if (out.dataset.sig === sig) return;
  out.dataset.sig = sig;
  const key = LT.show;   // rated | peak | nm
  const cellv = (f) => (key === "nm" ? f.nm : f[key]);
  const txt = (f) => { const v = cellv(f); return v === null || v === undefined ? "–" : key === "nm" ? v.toFixed(2) : `${Math.round(v * 100)} %`; };
  const fmax = (f) => Math.max(...f.map((x) => (x[key === "nm" ? "nm" : key] ?? -1)), -1);
  let worst = null;
  rows.forEach((x) => x.frac.forEach((f, j) => { const v = f.rated ?? f.peak; if (v !== null && (!worst || v > worst.v)) worst = { v, j, x, f }; }));
  const pick = h("span", { class: "seg small" }, ...[["rated", "% of rated"], ["peak", "% of peak"], ["nm", "N m"]].map(([k, t]) => h("button", { class: LT.show === k ? "active" : "", onclick: () => { LT.show = k; localStorage.setItem("ws.lt.show", k); ltRender(); } }, t)));
  const head = h("tr", {}, h("th", {}, run.mode === "static" ? "sample" : "along"), h("th", { title: "the tool's horizontal distance from the robot's base axis" }, "reach mm"), h("th", { title: "the tool's height" }, "z mm"), ...R.joints.map((j) => h("th", {}, j)));
  const body = rows.map(({ r, frac }) => h("tr", {}, h("td", {}, run.mode === "static" ? String(r.i + 1) : `${Math.round(r.s * 100)} %`), h("td", { class: "mono" }, (r.reach * 1000).toFixed(0)), h("td", { class: "mono" }, (r.z * 1000).toFixed(0)),
    ...(r.n ? frac.map((f, j) => h("td", { class: "mono" + ltLevel(f.rated ?? f.peak), title: `${f.nm.toFixed(2)} N m${f.rated ? ` · ${Math.round(f.rated * 100)} % of rated` : ""}${f.peak ? ` · ${Math.round(f.peak * 100)} % of peak` : ""}` }, txt(f)))
      : R.joints.map(() => h("td", { class: "mono hint" }, run.state === "running" || run.state === "planning" ? "…" : "–")))));
  out.replaceChildren(
    h("div", { class: "cr-bn" }, pick, worst ? h("span", { class: "pill " + (worst.v > 1 ? "bad" : worst.v > 0.8 ? "warn" : "good"), title: "the joint and the sample that come nearest to (or past) the rated torque; the peak torque where no rated torque is known" },
      `worst: ${R.joints[worst.j]} at ${run.mode === "static" ? "sample " + (worst.x.r.i + 1) : Math.round(worst.x.r.s * 100) + " % of the path"}, reach ${(worst.x.r.reach * 1000).toFixed(0)} mm: ${worst.f.nm.toFixed(2)} N m = ${worst.f.rated !== null ? Math.round(worst.f.rated * 100) + " % of rated" : ""}${worst.f.rated !== null && worst.f.peak !== null ? ", " : ""}${worst.f.peak !== null ? Math.round(worst.f.peak * 100) + " % of peak" : ""}`) : null),
    ltAgree(R, name, run),
    ltChart(R, rows, key),
    h("div", { class: "tscroll lt-scroll", title: `${body.length} rows: scroll` }, h("table", { class: "t compact" }, h("thead", {}, head), h("tbody", {}, ...body))),
    h("div", { class: "hint" }, run.mode === "static" ? "Each value is the largest torque while the arm stood at the sample (settled part): the holding torque. Red: over the limit, orange: over 80 %." : "Each value is the largest torque in that stretch of the move, including the acceleration; the bins where the arm did not pass are empty."));
}

// the simulator's torque against the model's, sample by sample (loadtest.py: the model is inverse dynamics with the rotors' armature, the damping,
// the friction and the payload; standing, gravity and the payload)
function ltAgree(R, name, run) {
  const got = run.rows.filter((r) => r.tau && r.tau_model);
  if (!got.length) return run.state === "done" ? h("div", { class: "hint" }, "No model torque for this run (an older run: run it again).") : null;
  const lim = typeof sfLimits === "function" ? sfLimits(name, R.joints.length) : [];
  let w = { d: -1 }, bad = 0;
  const fr = (S.live && S.live.model && S.live.model.robot === name && S.live.model.friction) || [];   // standing, the joints' dry friction carries part of the load
  got.forEach((r) => r.tau.forEach((t, j) => { const d = Math.abs(t - r.tau_model[j]), L = lim[j] || {}, tol = Math.max(0.05, 0.03 * (L.rated || L.effort || 0)) + (run.mode === "static" ? fr[j] || 0 : 0);
    if (d > tol) bad++; if (d > w.d) w = { d, j, r, t, m: r.tau_model[j] }; }));
  const where = run.mode === "static" ? `sample ${w.r.i + 1}` : `${Math.round(w.r.s * 100)} % of the path`;
  return h("div", { class: "hint" + (bad ? " warn" : ""), title: run.mode === "static" ? "the model: gravity and the payload at the pose the arm stood in" : "the model: inverse dynamics (gravity, Coriolis, inertia) with the rotors' armature times the acceleration, the drives' damping and friction, and the payload; the mean of the states in each bin" },
    bad ? `The simulator and the model differ: by up to ${w.d.toFixed(3)} N m (${R.joints[w.j]}, ${where}: measured ${w.t.toFixed(2)}, model ${w.m.toFixed(2)}); ${bad} of ${got.length * R.joints.length} values outside 0.05 N m or 3 % of rated${run.mode === "static" ? ", plus the joint's friction" : ""}.`
      : `The simulator and the model agree: within ${w.d.toFixed(3)} N m on every joint and ${run.mode === "static" ? "sample" : "bin"} (largest: ${R.joints[w.j]}, ${where}).`);
}

function ltChart(R, rows, key) {   // each joint's torque along the samples, as lines against 100 % (or N m)
  const W = 440, H = 150, P = 28;
  const pts = (j) => rows.map((x, i) => [i, x.frac[j] ? (key === "nm" ? x.frac[j].nm : x.frac[j][key]) : null]).filter((p) => p[1] !== null && p[1] !== undefined);
  const all = R.joints.flatMap((_, j) => pts(j).map((p) => p[1]));
  if (!all.length) return null;
  const top = Math.max(key === "nm" ? 0 : 1.05, ...all) * 1.05, nx = Math.max(rows.length - 1, 1);
  const X = (i) => P + (i / nx) * (W - P - 6), Y = (v) => H - 18 - (v / top) * (H - 26);
  const colors = ["#2563eb", "#dc2626", "#16a34a", "#d97706", "#7c3aed", "#0891b2", "#be185d", "#4b5563"];
  const ns = "http://www.w3.org/2000/svg", el = (t, a, ...k) => { const e = document.createElementNS(ns, t); for (const [kk, v] of Object.entries(a)) e.setAttribute(kk, v); k.forEach((c) => e.append(c)); return e; };
  const svg = el("svg", { viewBox: `0 0 ${W} ${H}`, width: "100%", style: "max-width:520px;display:block;margin:4px 0" });
  if (key !== "nm") svg.append(el("line", { x1: P, x2: W - 6, y1: Y(1), y2: Y(1), stroke: "#dc2626", "stroke-dasharray": "4 3", "stroke-width": 1 }), el("text", { x: P - 3, y: Y(1) + 3, "text-anchor": "end", "font-size": 9, fill: "currentColor" }, "100%"));
  svg.append(el("line", { x1: P, x2: W - 6, y1: Y(0), y2: Y(0), stroke: "currentColor", opacity: 0.3 }), el("text", { x: P - 3, y: Y(0) + 3, "text-anchor": "end", "font-size": 9, fill: "currentColor" }, "0"));
  R.joints.forEach((jn, j) => {
    const p = pts(j);
    if (!p.length) return;
    const c = colors[j % colors.length];
    svg.append(el("polyline", { points: p.map(([i, v]) => `${X(i).toFixed(1)},${Y(v).toFixed(1)}`).join(" "), fill: "none", stroke: c, "stroke-width": 1.6 }));
    p.length < 30 && p.forEach(([i, v]) => svg.append(el("circle", { cx: X(i), cy: Y(v), r: 2.2, fill: c, stroke: "var(--card, #fff)", "stroke-width": 1 })));
  });
  const leg = h("div", { class: "hint" }, ...R.joints.map((jn, j) => h("span", { style: `margin-right:8px;color:${colors[j % colors.length]}` }, "● " + jn)));
  return h("div", {}, svg, leg);
}

function ltCsv(R, name) {
  const run = st().loadtest && st().loadtest[name];
  if (!run || !run.rows.length) return;
  const lim = sfLimits(name, R.joints.length);
  const head = ["i", "s", "reach_m", "z_m", "n", ...R.joints.map((j) => j + "_nm"), ...R.joints.map((j) => j + "_pct_rated"), ...R.joints.map((j) => j + "_pct_peak")];
  const lines = run.rows.map((r) => [r.i, r.s.toFixed(4), r.reach.toFixed(4), r.z.toFixed(4), r.n,
    ...R.joints.map((_, j) => (r.n ? r.tau_max[j].toFixed(4) : "")),
    ...R.joints.map((_, j) => (r.n && lim[j].rated ? (r.tau_max[j] / lim[j].rated * 100).toFixed(1) : "")),
    ...R.joints.map((_, j) => (r.n && lim[j].effort ? (r.tau_max[j] / lim[j].effort * 100).toFixed(1) : ""))].join(","));
  const a = document.createElement("a");
  a.href = URL.createObjectURL(new Blob([[head.join(","), ...lines].join("\n")], { type: "text/csv" }));
  a.download = `loadtest_${name}_${run.mode}.csv`; a.click();
}

// ---------- the workspace scan: the payload each pose can carry ----------

// ---------- the workspace scan: the payload each pose can carry ----------
async function ltScan(R, name) {
  const btn = $("#lt-scan-run"), msg = $("#lt-scan-msg");
  btn.disabled = true; msg.textContent = "scanning…";
  const r = await act("loadtest_scan", { robot: name, samples: Math.round(LT.scanN), seed: Math.floor(Math.random() * 1e6), ranges: ltRanges(R, name), even: LT.even });
  btn.disabled = false;
  if (r && r.q) {
    LT.scan = { ...r, name }; LT.sel = null; LT.view = null; ltShown = "";
    msg.textContent = `${r.samples} poses (left out: ${r.colliding} colliding${r.collision_check ? "" : " (collision check not available)"}, ${r.below_base} below the base plane)`;
    ltScanRender();
  } else msg.textContent = "";
}

function ltCaps(sc, lim, key) {   // per pose: the payload (kg) it holds within the limit, the joint that gives out first, and the arm alone's load when that is over
  const n = sc.joints.length;
  return sc.q.map((_, i) => {
    let cap = Infinity, at = -1, alone = 0, aloneAt = -1;
    for (let j = 0; j < n; j++) {
      const L = key === "rated" ? lim[j] && lim[j].rated : lim[j] && lim[j].effort, g = sc.g[i][j], d = sc.d[i][j];
      if (!L) continue;
      if (Math.abs(g) / L > alone) { alone = Math.abs(g) / L; aloneAt = j; }
      if (Math.abs(d) < 1e-9) continue;
      const m = d > 0 ? (L - g) / d : (-L - g) / d;
      if (m < cap) { cap = m; at = j; }
    }
    return alone > 1 ? { cap: 0, at: aloneAt, over: alone } : { cap: Math.max(0, Math.min(cap, 99)), at, over: 0 };
  });
}

const ltShow = (c) => (c.over ? `arm alone: ${Math.round(c.over * 100)} %` : c.cap >= 99 ? ">99" : c.cap.toFixed(1));

function ltScanRender() {
  const box = $("#lt-scan"), sc = LT.scan, name = ltRobot();
  if (!box) return;
  if (!sc || sc.name !== name) { box.replaceChildren(h("div", { class: "hint" }, "Press Scan: the plot of the payload each pose holds against its reach appears here.")); return; }
  const R = ltRobotCard(name), n = R.joints.length;
  const mm = $("#lt-scan-msg");
  if (mm && !mm.textContent) mm.textContent = `${sc.samples} poses (left out: ${sc.colliding} colliding${sc.collision_check ? "" : " (collision check not available)"}, ${sc.below_base} below the base plane)`;
  const lim = sfLimits(name, n), caps = ltCaps(sc, lim, LT.scanKey);
  LT.caps = caps;
  const order = caps.map((c, i) => i).sort((a, b) => caps[a].cap - caps[b].cap || caps[b].over - caps[a].over || a - b);
  const ok = caps.filter((c) => c.cap >= LT.payload && !c.over).length, share = Math.round((100 * ok) / caps.length);
  const weakest = order[0], strongest = order[order.length - 1];
  const basis = LT.scanKey === "rated" ? "held for ever" : "held for a moment";
  const chip = (label, i) => h("button", { class: "btn small" + (LT.sel === i ? " primary" : ""), title: `reach ${(sc.reach[i] * 1000).toFixed(0)} mm, z ${(sc.z[i] * 1000).toFixed(0)} mm`, onclick: () => { LT.sel = i; ltScanRender(); } }, `${label}: ${ltShow(caps[i])}${caps[i].over ? "" : " kg"}`);
  box.replaceChildren(
    h("div", { class: "cr-bn" }, h("span", { class: "pill " + (share >= 99 ? "good" : share >= 70 ? "warn" : "bad") }, `${LT.payload} kg ${basis}: ${share} % of ${caps.length} poses can`),
      h("span", { class: "hint" }, ` median ${caps[order[order.length >> 1]].cap.toFixed(1)} kg · weakest and strongest: `), chip("weakest", weakest), chip("strongest", strongest)),
    ltPlot(sc, caps),
    ltDetail(R, name, sc, caps, lim));
  ltShow3d();
}

// the 3D view: the cloud of the scan's tool positions (blue: holds the payload, orange: does not, grey: the arm alone is over) and the selected pose as a see-through arm
let ltShown = "";
function ltShow3d() {
  const sc = LT.scan, caps = LT.caps, name = ltRobot();
  if (!sc || !caps || sc.name !== name) return;
  const msg = {};
  const colors = LT.cloud ? caps.map((c) => (c.over ? [156, 163, 175] : c.cap >= LT.payload ? [37, 99, 235] : [245, 158, 11])) : null;
  const q = LT.ghost && LT.sel !== null && LT.sel !== undefined ? sc.q[LT.sel] : null;
  const key = JSON.stringify([LT.cloud ? caps.map((c) => (c.over ? 2 : c.cap >= LT.payload ? 1 : 0)).join("") : null, q, name]);
  if (key === ltShown) return;
  ltShown = key;
  msg.robot = name; msg.colors = colors; msg.q = q;
  act("loadtest_show", msg);
}

// the plot: payload held (y) against reach (x), one dot per pose. Wheel: zoom at the pointer, drag: pan, double click: all, click a dot: select it.
function ltPlot(sc, caps) {
  const W = 460, H = 190, L = 34, B = 20, T = 8, Rr = 8, ns = "http://www.w3.org/2000/svg";
  const el = (t, a, ...k) => { const e = document.createElementNS(ns, t); for (const [kk, v] of Object.entries(a)) e.setAttribute(kk, v); k.forEach((c) => e.append(c)); return e; };
  const xmax = Math.max(...sc.reach) * 1000 * 1.03 || 1, ymax = Math.min(25, Math.max(...caps.map((c) => c.cap), 1) * 1.08);
  const full = { x0: 0, x1: xmax, y0: 0, y1: ymax };
  const v = LT.view || (LT.view = { ...full });
  const svg = el("svg", { viewBox: `0 0 ${W} ${H}`, width: "100%", style: "max-width:600px;display:block;margin:4px 0;touch-action:none;cursor:crosshair;user-select:none" });
  const X = (r) => L + ((r - v.x0) / (v.x1 - v.x0)) * (W - L - Rr), Y = (k) => H - B - ((k - v.y0) / (v.y1 - v.y0)) * (H - B - T);
  const inv = (px, py) => [v.x0 + ((px - L) / (W - L - Rr)) * (v.x1 - v.x0), v.y0 + ((H - B - py) / (H - B - T)) * (v.y1 - v.y0)];
  const nice = (a, b, k) => { const raw = (b - a) / k, p = 10 ** Math.floor(Math.log10(raw)), m = raw / p, s = (m < 1.5 ? 1 : m < 3.5 ? 2 : m < 7.5 ? 5 : 10) * p; const out = []; for (let t = Math.ceil(a / s) * s; t <= b + 1e-9; t += s) out.push(+t.toFixed(6)); return out; };
  const draw = () => {
    svg.replaceChildren();
    const clip = el("clipPath", { id: "lt-clip" }, el("rect", { x: L, y: T, width: W - L - Rr, height: H - B - T }));
    svg.append(el("defs", {}, clip));
    nice(v.y0, v.y1, 5).forEach((t) => svg.append(el("line", { x1: L, x2: W - Rr, y1: Y(t), y2: Y(t), stroke: "currentColor", opacity: 0.12 }), el("text", { x: L - 4, y: Y(t) + 3, "text-anchor": "end", "font-size": 9, fill: "currentColor" }, String(t))));
    nice(v.x0, v.x1, 7).forEach((t) => svg.append(el("line", { x1: X(t), x2: X(t), y1: T, y2: H - B, stroke: "currentColor", opacity: 0.12 }), el("text", { x: X(t), y: H - 7, "text-anchor": "middle", "font-size": 9, fill: "currentColor" }, String(t))));
    svg.append(el("text", { x: L, y: T + 8, "font-size": 9, fill: "currentColor", opacity: 0.7 }, "payload held, kg"), el("text", { x: W - Rr, y: H - 1, "text-anchor": "end", "font-size": 9, fill: "currentColor", opacity: 0.7 }, "reach mm"));
    const g = el("g", { "clip-path": "url(#lt-clip)" });
    if (LT.payload > 0) g.append(el("line", { x1: L, x2: W - Rr, y1: Y(LT.payload), y2: Y(LT.payload), stroke: "#dc2626", "stroke-dasharray": "4 3" }));
    const r = v.x1 - v.x0 < xmax / 4 ? 2.6 : 1.8;
    caps.forEach((c, i) => { const cx = X(sc.reach[i] * 1000), cy = Y(c.cap); if (cx < L - 4 || cx > W || cy < T - 4 || cy > H - B + 4) return;
      g.append(el("circle", { cx, cy, r, fill: c.over ? "#9ca3af" : c.cap >= LT.payload ? "#2563eb" : "#f59e0b", opacity: 0.55 })); });
    const ring = (i, col) => i !== null && i !== undefined && g.append(el("circle", { cx: X(sc.reach[i] * 1000), cy: Y(caps[i].cap), r: 5.5, fill: "none", stroke: col, "stroke-width": 1.6 }));
    const order = caps.map((c, i) => i).sort((a, b) => caps[a].cap - caps[b].cap);
    ring(order[0], "#dc2626"); ring(order[order.length - 1], "#16a34a"); ring(LT.sel, "currentColor");
    svg.append(g);
  };
  draw();
  const pt = (ev) => { const b = svg.getBoundingClientRect(); return [((ev.clientX - b.left) / b.width) * W, ((ev.clientY - b.top) / b.height) * H]; };
  svg.addEventListener("wheel", (ev) => {
    ev.preventDefault();
    const [px, py] = pt(ev), [dx, dy] = inv(px, py), f = ev.deltaY < 0 ? 0.8 : 1.25;
    v.x0 = Math.max(0, dx - (dx - v.x0) * f); v.x1 = Math.min(xmax * 1.5, dx + (v.x1 - dx) * f);
    v.y0 = Math.max(0, dy - (dy - v.y0) * f); v.y1 = Math.min(ymax * 1.5, dy + (v.y1 - dy) * f);
    draw();
  }, { passive: false });
  let drag = null;
  svg.addEventListener("pointerdown", (ev) => { drag = { p: pt(ev), v: { ...v }, moved: false }; svg.setPointerCapture(ev.pointerId); });
  svg.addEventListener("pointermove", (ev) => {
    if (!drag) return;
    const [px, py] = pt(ev), dxp = px - drag.p[0], dyp = py - drag.p[1];
    if (Math.abs(dxp) + Math.abs(dyp) > 3) drag.moved = true;
    if (!drag.moved) return;
    const sx = (drag.v.x1 - drag.v.x0) / (W - L - Rr), sy = (drag.v.y1 - drag.v.y0) / (H - B - T);
    v.x0 = drag.v.x0 - dxp * sx; v.x1 = drag.v.x1 - dxp * sx; v.y0 = drag.v.y0 + dyp * sy; v.y1 = drag.v.y1 + dyp * sy;
    draw();
  });
  svg.addEventListener("pointerup", (ev) => {
    const d = drag; drag = null;
    if (!d || d.moved) return;
    const [px, py] = pt(ev); let best = null, bd = 12;   // the nearest dot within 12 px (of the 460-wide drawing)
    caps.forEach((c, i) => { const dd = Math.hypot(X(sc.reach[i] * 1000) - px, Y(c.cap) - py); if (dd < bd) { bd = dd; best = i; } });
    if (best !== null) { LT.sel = best; ltScanRender(); }
  });
  svg.addEventListener("dblclick", () => { LT.view = null; ltScanRender(); });
  return h("div", {}, svg, h("div", { class: "hint" }, "blue: holds the payload, orange: does not, grey: the arm alone is over the limit · red ring weakest, green ring strongest · wheel zoom, drag pan, double click all, click a dot to select"));
}

function ltDetail(R, name, sc, caps, lim) {   // the selected pose: its joints' torques with the payload against the limits; use it
  const i = LT.sel;
  if (i === null || i === undefined || !sc.q[i]) return h("div", { class: "hint" }, "Click a dot (or weakest / strongest) to see the pose and use it.");
  const n = R.joints.length, c = caps[i], m = LT.payload;
  const rows = R.joints.map((jn, j) => {
    const alone = sc.g[i][j], tot = alone + m * sc.d[i][j], l = lim[j] || {};
    const f = (t, L) => (L ? `${Math.round((Math.abs(t) / L) * 100)} %` : "–");
    const lvl = (L) => (L ? ltLevel(Math.abs(tot) / L) : "");
    return h("tr", {}, h("td", {}, jn), h("td", { class: "mono" }, (sc.q[i][j] * ltK(R, j)).toFixed(1)), h("td", { class: "mono" }, alone.toFixed(2)), h("td", { class: "mono" }, tot.toFixed(2)),
      h("td", { class: "mono" + lvl(l.rated) }, f(tot, l.rated)), h("td", { class: "mono" + lvl(l.effort) }, f(tot, l.effort)));
  });
  return h("div", {},
    h("div", { class: "row-actions" }, h("b", {}, "Selected pose"), h("span", { class: "hint" }, `reach ${(sc.reach[i] * 1000).toFixed(0)} mm, z ${(sc.z[i] * 1000).toFixed(0)} mm · holds ${ltShow(c)}${c.over ? "" : " kg"} (${LT.scanKey}${c.at >= 0 && !c.over ? ", " + R.joints[c.at] + " gives out first" : c.over ? ", " + R.joints[c.at] : ""})`)),
    h("div", { class: "tscroll" }, h("table", { class: "t" },
      h("tr", {}, ...["joint", "pose °/mm", "arm alone N m", `with ${m} kg N m`, "% rated", "% peak"].map((t) => h("th", {}, t))), ...rows)),
    h("div", { class: "row-actions" },
      h("button", { class: "btn small primary", title: "the teleop controller drives the arm to this pose (joint target): the arm moves", onclick: () => ltTeleop(R, name, sc.q[i]) }, "Teleop target"),
      h("button", { class: "btn small", title: "this pose as a see-through arm in the 3D view", onclick: () => { LT.ghost = !LT.ghost; ltShown = ""; ltScanRender(); } }, LT.ghost ? "Hide in 3D" : "Show in 3D")));
}

async function ltTeleop(R, name, q) {
  await act("teleop_select", { robot: name });
  const r = await act("teleop_joint_set", { values: Object.fromEntries(R.joints.map((j, k) => [j, q[k]])) });
  if (!r || r.ok !== false) toast("ok", "teleop target set: the arm goes there");
}

function ltExtremes() {
  const sc = LT.scan, caps = LT.caps;
  if (!sc || !caps || sc.name !== ltRobot()) { toast("error", "scan the workspace first"); return; }
  const order = caps.map((c, i) => i).sort((a, b) => caps[a].cap - caps[b].cap || caps[b].over - caps[a].over);
  LT.setPose("start", sc.q[order[0]]); LT.setPose("end", sc.q[order[order.length - 1]]);
}

function ltRandom(name) {
  const sc = LT.scan;
  if (!sc || sc.name !== name) { toast("error", "scan the workspace first: the path's ends are two of its poses"); return; }
  const i = Math.floor(Math.random() * sc.q.length); let k = Math.floor(Math.random() * sc.q.length);
  if (k === i) k = (k + 1) % sc.q.length;
  LT.setPose("start", sc.q[i]); LT.setPose("end", sc.q[k]);
}
