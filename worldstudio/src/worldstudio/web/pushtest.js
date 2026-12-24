// The push test (robotnode/push_test.py): the arm in a fresh simulator, holding still, pushed on the tool and let go, in each control mode;
// the tool's give along the push over time. What the Drive study works out with equations, as a curve.
const PT = { busy: false, last: null, show: { position: true, impedance: true, free: false } };
const PT_COLOR = { position: "#2563eb", impedance: "#d97706", free: "#16a34a" };
const PT_NAME = { position: "position (joints held)", impedance: "impedance", free: "free (hand guiding)" };
const PT_DIRS = { "+x": [1, 0, 0], "-x": [-1, 0, 0], "+y": [0, 1, 0], "-y": [0, -1, 0], "+z": [0, 0, 1], "-z": [0, 0, -1] };

const PT_PROFILES = { step: "step", smooth: "S-curve", sine: "sine ±F", sine_pos: "sine 0→F" };

function ptForm() {
  const num = (id, v, step, min, max, title) => h("input", { id, class: "num tiny", type: "number", value: v, step, min, max, title });
  const dir = h("select", { id: "pt-dir", title: "the push's direction, the world frame" },
    ...Object.keys(PT_DIRS).map((k) => h("option", { value: k, selected: k === "-z" }, k)));
  const prof = h("select", { id: "pt-profile", title: "the force over time (the Disturb card's profiles)", onchange: ptFormSync },
    ...Object.entries(PT_PROFILES).map(([k, v]) => h("option", { value: k }, v)));
  const modes = h("span", { class: "pt-modes" }, ...Object.keys(PT_NAME).map((m) => h("button", { class: "cm-chip" + (PT.show[m] ? " on" : ""), "data-m": m, "aria-pressed": PT.show[m] ? "true" : "false",
    title: m === "position" ? "the joints held by their kp, kd" : m === "impedance" ? "the tool a spring K and damper D (below)" : "stiffness 0: the push moves the arm (back-drivability)",
    onclick: (e) => { PT.show[m] = !PT.show[m]; e.currentTarget.classList.toggle("on", PT.show[m]); e.currentTarget.setAttribute("aria-pressed", PT.show[m] ? "true" : "false"); } },
    h("i", { class: "cmp-dot", style: `background:${PT_COLOR[m]}` }), PT_NAME[m])));
  return h("div", { class: "pt-form" },
    h("span", { class: "k" }, "push"), h("span", {}, num("pt-force", 10, 1, 0.1, 200, "N on the tool"), " N along ", dir, " · ", prof,
      h("span", { id: "pt-freq-box", class: "hidden" }, " at ", num("pt-freq", 1, 0.5, 0.1, 50, "Hz"), " Hz")),
    h("span", { class: "k" }, "timing"), h("span", {}, "push ", num("pt-push", 2, 0.5, 0.2, 6, "s pushed"), " s, then watch ", num("pt-after", 2, 0.5, 0.2, 6, "s after letting go"), " s · ramp ",
      num("pt-ramp", 0.05, 0.05, 0, 3, "s to ramp the force on and off (step, S-curve)"), " s"),
    h("span", { class: "k" }, "impedance"), h("span", {}, "stiffness ", num("pt-k", 300, 50, 1, 5000, "N/m on x y z (the rotations: the controller's default)"), " N/m · damping ",
      num("pt-d", 40, 5, 1, 500, "N s/m on x y z"), " N·s/m"),
    h("span", { class: "k" }, "modes"), modes,
    h("span", {}), h("span", { class: "pt-run-row" }, h("button", { id: "pt-run", class: "btn primary", onclick: ptRun }, "▶ Run the push test"),
      h("span", { id: "pt-run-note", class: "hint" }, "in a fresh simulator: the live arm is not touched")));
}
function ptFormSync() { const p = $("#pt-profile"); if (p) $("#pt-freq-box").classList.toggle("hidden", !p.value.startsWith("sine")); }

function ptCard() {
  const body = $("#pt-body"); if (!body) return;
  if (!body.firstChild) {
    body.append(ptForm(),
      h("details", { class: "how" }, h("summary", {}, "What it does"), h("div", { class: "hint" }, "A fresh MuJoCo simulator of this robot at its initial pose: the controller holds the tool, a force pushes it, then lets go. ",
        "Position: the joints' springs (kp) give; impedance: the tool's spring K gives F ÷ K; free: stiffness 0, the push moves the arm (back-drivability as a hand feels it). ",
        "Dashed: the give the equations predict. Play shows the arm's motion in the 3D view, see-through, with the push as an arrow.")),
      h("div", { id: "pt-plot" }), h("div", { id: "pt-read", class: "hint", style: "min-height:1.2em" }), h("div", { id: "pt-play" }), h("div", { id: "pt-table" }));
  }
}

async function ptRun() {
  if (PT.busy) return;
  const modes = Object.keys(PT.show).filter((m) => PT.show[m]);
  if (!modes.length) { toast("error", "choose a mode to run"); return; }
  const k = +$("#pt-k").value, d = +$("#pt-d").value;
  const body = { force: +$("#pt-force").value, direction: PT_DIRS[$("#pt-dir").value], push: +$("#pt-push").value, after: +$("#pt-after").value, modes,
    stiffness: [k, k, k, 3, 3, 3], damping: [d, d, d, 0.3, 0.3, 0.3], profile: $("#pt-profile").value, freq: +$("#pt-freq").value || 1, ramp: +$("#pt-ramp").value || 0 };
  ptStop();
  const btn = $("#pt-run"), note = $("#pt-run-note"), t0 = performance.now();
  PT.busy = true; btn.disabled = true; btn.classList.add("busy");
  const tick = setInterval(() => { btn.textContent = `Running… ${((performance.now() - t0) / 1000).toFixed(0)} s`; }, 250);
  note.textContent = `${modes.length} mode${modes.length > 1 ? "s" : ""}, about ${modes.length * 7} s`;
  try {
    const r = await act("push_test", body);
    if (r && r.ok !== false && r.modes) { PT.last = r; PT.playMode = modes.find((m) => r.modes[m] && r.modes[m].q) || null; ptDraw(); ptPlayBar(); }
  } finally {
    clearInterval(tick); PT.busy = false; btn.disabled = false; btn.classList.remove("busy"); btn.textContent = "▶ Run the push test";
    note.textContent = PT.last ? `done in ${((performance.now() - t0) / 1000).toFixed(1)} s` : "in a fresh simulator: the live arm is not touched";
  }
}

// ---- the run in the 3D view: a see-through arm (orange) at the moment chosen, the push as an arrow; played in real time or slower ----
function ptPlayBar() {
  const r = PT.last, host = $("#pt-play"); if (!r || !host) return;
  const ran = Object.keys(r.modes).filter((m) => r.modes[m].q);
  if (!ran.length) { host.replaceChildren(); return; }
  const n = r.t.length;
  host.replaceChildren(h("div", { class: "pt-play" },
    h("span", { class: "hint" }, "in 3D:"),
    h("span", { class: "seg small" }, ...ran.map((m) => h("button", { class: m === PT.playMode ? "active" : "", onclick: () => { PT.playMode = m; ptPlayBar(); ptShow(PT.at || 0); } },
      h("i", { class: "cmp-dot", style: `background:${PT_COLOR[m]}` }), m))),
    h("button", { id: "pt-play-btn", class: "btn small primary", onclick: ptPlay }, PT.timer ? "■ Stop" : "▶ Play"),
    h("span", { class: "seg small" }, ...[1, 0.5, 0.25].map((v) => h("button", { class: (PT.speed || 1) === v ? "active" : "", title: v === 1 ? "real time" : `${v}× real time`,
      onclick: () => { PT.speed = v; ptPlayBar(); } }, `${v}×`))),
    h("span", { class: "seg small", title: "the motion scaled up from where the arm stood: a give of a few mm is hard to see on a whole arm" },
      ...[1, 5, 20].map((v) => h("button", { class: (PT.mag || 1) === v ? "active" : "", onclick: () => { PT.mag = v; ptPlayBar(); ptShow(PT.at || 0); } }, v === 1 ? "true size" : `×${v} motion`))),
    h("input", { id: "pt-scrub", type: "range", min: 0, max: n - 1, value: PT.at || 0, oninput: (e) => { ptStop(); ptShow(+e.target.value); } }),
    h("span", { id: "pt-scrub-t", class: "hint mono" }, `${(r.t[PT.at || 0] || 0).toFixed(2)} s`),
    h("button", { class: "btn small ghost", title: "take the see-through arm out of the 3D view", onclick: () => { ptStop(); act("push_ghost", {}); } }, "hide")));
}
function ptShow(i) {   // one moment: the ghost, the arrow, the plot's cursor
  const r = PT.last, m = r && r.modes[PT.playMode]; if (!m || !m.q) return;
  i = Math.max(0, Math.min(r.t.length - 1, i | 0)); PT.at = i;
  const u = r.direction, F = r.force[i] || 0;
  const s = $("#pt-scrub"); if (s) s.value = i;
  const st = $("#pt-scrub-t"); if (st) st.textContent = `${r.t[i].toFixed(2)} s · ${F.toFixed(1)} N · ${m.along[i].toFixed(2)} mm`;
  if (PT.cursor) { const x = PT.X(r.t[i]); PT.cursor.setAttribute("x1", x); PT.cursor.setAttribute("x2", x); PT.cursor.setAttribute("opacity", 0.6); }
  const now = performance.now();
  const k = PT.mag || 1, q0 = m.q[0], p0 = m.tool_xyz[0];   // exaggerated: from the pose it stood in
  PT.pending = { q: m.q[i].map((v, j) => q0[j] + k * (v - q0[j])), pos: m.tool_xyz[i].map((v, j) => p0[j] + k * (v - p0[j])), force: Math.abs(F) > 1e-6 ? u.map((c) => c * F) : null };
  if (now - (PT.sent || 0) > 60) { PT.sent = now; act("push_ghost", PT.pending); PT.pending = null; }
  else if (!PT.flush) PT.flush = setTimeout(() => { PT.flush = null; if (PT.pending) { PT.sent = performance.now(); act("push_ghost", PT.pending); PT.pending = null; } }, 70);
}
function ptPlay() {
  if (PT.timer) { ptStop(); return; }
  const r = PT.last; if (!r) return;
  const T = r.t[r.t.length - 1];
  if ((PT.at || 0) >= r.t.length - 1) PT.at = 0;
  const start = performance.now() - (r.t[PT.at || 0] / (PT.speed || 1)) * 1000;
  PT.timer = setInterval(() => {
    const t = ((performance.now() - start) / 1000) * (PT.speed || 1);
    if (t >= T) { ptShow(r.t.length - 1); ptStop(); return; }
    let i = PT.at || 0; while (i < r.t.length - 1 && r.t[i] < t) i++;
    ptShow(i);
  }, 50);
  const b = $("#pt-play-btn"); if (b) b.textContent = "■ Stop";
}
function ptStop() { if (PT.timer) { clearInterval(PT.timer); PT.timer = null; } const b = $("#pt-play-btn"); if (b) b.textContent = "▶ Play"; }

function ptDraw() {
  const r = PT.last, plot = $("#pt-plot"); if (!r || !plot) return;
  const NS = "http://www.w3.org/2000/svg", W = 720, H = 240, L = 48, R = 12, T = 10, B = 28;
  const t = r.t, tmax = t[t.length - 1];
  const ran = Object.keys(r.modes).filter((m) => r.modes[m].along);
  let lo = 0, hi = 0;
  const springy = ran.filter((m) => m !== "free"), scaled = springy.length ? springy : ran;   // the free mode runs off: the scale is the springs'
  for (const m of scaled) { for (const v of r.modes[m].along) { lo = Math.min(lo, v); hi = Math.max(hi, v); } const p = r.modes[m].summary.predicted_mm; if (p != null) hi = Math.max(hi, p); }
  if (hi - lo < 1e-3) hi = lo + 1;
  const pad = (hi - lo) * 0.08; lo -= pad; hi += pad;
  const X = (v) => L + (v / tmax) * (W - L - R), Y = (v) => T + (1 - (Math.max(lo, Math.min(hi, v)) - lo) / (hi - lo)) * (H - T - B);
  const el = (tag, a) => { const e = document.createElementNS(NS, tag); for (const k in a) e.setAttribute(k, a[k]); return e; };
  const svg = el("svg", { viewBox: `0 0 ${W} ${H}`, width: "100%", class: "cm-plot", role: "img", "aria-label": "the tool's give along the push over time, per control mode" });
  svg.append(el("rect", { x: X(0), y: T, width: X(r.push_s) - X(0), height: H - T - B, fill: "currentColor", opacity: 0.06 }));
  const lab = (x, y, s, anchor = "middle") => { const e = el("text", { x, y, "text-anchor": anchor, "font-size": 11, fill: "currentColor", opacity: 0.7 }); e.textContent = s; return e; };
  svg.append(lab((X(0) + X(r.push_s)) / 2, T + 12, `pushed ${r.force_n} N`));
  const step = Math.pow(10, Math.floor(Math.log10((hi - lo) / 4))); const st = [1, 2, 5].map((k) => k * step).find((s) => (hi - lo) / s <= 6) || step * 10;
  for (let v = Math.ceil(lo / st) * st; v <= hi; v += st) {
    svg.append(el("line", { x1: L, x2: W - R, y1: Y(v), y2: Y(v), stroke: "currentColor", opacity: Math.abs(v) < 1e-9 ? 0.35 : 0.1 }));
    svg.append(lab(L - 4, Y(v) + 4, +v.toFixed(3) + "", "end"));
  }
  for (let s = 0; s <= tmax + 1e-9; s += tmax > 5 ? 1 : 0.5) svg.append(lab(X(s), H - B + 14, `${s} s`));
  svg.append(lab(12, T + (H - T - B) / 2, "mm", "middle"));
  if (scaled !== ran && r.modes.free) svg.append(lab(W - R - 4, T + 12, `free runs off the scale: ${r.modes.free.summary.peak_mm.toFixed(0)} mm (the table)`, "end"));
  for (const m of ran) {
    const a = r.modes[m].along, sm = r.modes[m].summary;
    let d = ""; for (let i = 0; i < a.length; i++) d += `${i ? "L" : "M"}${X(t[i]).toFixed(1)},${Y(a[i]).toFixed(1)}`;
    svg.append(el("path", { d, fill: "none", stroke: PT_COLOR[m], "stroke-width": 2 }));
    if (sm.predicted_mm != null) svg.append(el("line", { x1: X(0), x2: X(r.push_s), y1: Y(sm.predicted_mm), y2: Y(sm.predicted_mm), stroke: PT_COLOR[m], "stroke-dasharray": "5 4", "stroke-width": 1.5 }));
  }
  const cross = el("line", { y1: T, y2: H - B, stroke: "currentColor", opacity: 0, "pointer-events": "none" });
  PT.cursor = el("line", { y1: T, y2: H - B, stroke: "#ea580c", "stroke-width": 1.5, opacity: 0, "pointer-events": "none" });
  PT.X = X;
  // the force's profile, faint, scaled to the plot's height (its own axis: the share of the force)
  let fd = ""; for (let i = 0; i < t.length; i += 2) fd += `${i ? "L" : "M"}${X(t[i]).toFixed(1)},${(H - B - (Math.abs(r.force[i]) / Math.max(r.force_n, 1e-9)) * (H - T - B) * 0.25).toFixed(1)}`;
  svg.append(el("path", { d: fd, fill: "none", stroke: "#ea580c", "stroke-width": 1, opacity: 0.5 }), cross, PT.cursor);
  svg.addEventListener("click", (e) => {   // a click: that moment in the 3D view
    const b = svg.getBoundingClientRect(), tt = Math.max(0, Math.min(tmax, ((((e.clientX - b.left) / b.width) * W - L) / (W - L - R)) * tmax));
    let i = 0; while (i < t.length - 1 && t[i] < tt) i++;
    ptStop(); ptShow(i);
  });
  svg.addEventListener("mousemove", (e) => {
    const b = svg.getBoundingClientRect(), x = ((e.clientX - b.left) / b.width) * W, tt = Math.max(0, Math.min(tmax, ((x - L) / (W - L - R)) * tmax));
    let i = 0; while (i < t.length - 1 && t[i] < tt) i++;
    cross.setAttribute("x1", X(t[i])); cross.setAttribute("x2", X(t[i])); cross.setAttribute("opacity", 0.4);
    $("#pt-read").textContent = `t ${t[i].toFixed(2)} s · force ${r.force[i].toFixed(1)} N · ` + ran.map((m) => `${PT_NAME[m]} ${r.modes[m].along[i].toFixed(2)} mm`).join(" · ");
  });
  svg.addEventListener("mouseleave", () => { cross.setAttribute("opacity", 0); $("#pt-read").textContent = ""; });
  const key = h("div", { class: "cmp-legend" }, ...ran.map((m) => h("span", {}, h("i", { class: "cmp-dot", style: `background:${PT_COLOR[m]}` }), PT_NAME[m])), h("span", {}, "dashed: predicted"), h("span", {}, h("i", { class: "cmp-dot", style: "background:#ea580c;opacity:.6" }), "force (|F| ÷ F, bottom quarter)"), h("span", { class: "hint" }, "click: that moment in 3D"));
  plot.replaceChildren(key, svg);
  const f = (v, d = 2) => (v == null ? "–" : (+v).toFixed(d));
  const rows = Object.keys(r.modes).map((m) => {
    const x = r.modes[m];
    if (x.refused) return h("tr", {}, h("td", {}, PT_NAME[m]), h("td", { colspan: 8, class: "hint" }, x.refused));
    const s = x.summary, off = s.predicted_mm ? Math.abs(s.give_mm - s.predicted_mm) / Math.abs(s.predicted_mm) : null;
    return h("tr", {}, h("td", {}, h("i", { class: "cmp-dot", style: `background:${PT_COLOR[m]}` }), PT_NAME[m]),
      h("td", {}, f(s.give_mm)), h("td", { title: "half the swing over the push's second half: a sine push's amplitude" }, f(s.swing_mm)), h("td", { title: off == null ? "" : `${(off * 100).toFixed(1)} % apart` }, f(s.predicted_mm)),
      h("td", {}, f(s.stiffness_n_per_mm, 3)), h("td", {}, s.overshoot_pct == null ? "–" : `${f(s.overshoot_pct, 0)} %`), h("td", {}, f(s.settle_s)),
      h("td", {}, m === "free" ? `${f(s.speed_end_mm_s, 1)} mm/s` : "–"), h("td", {}, f(s.left_after_mm, 3)));
  });
  $("#pt-table").replaceChildren(h("table", { class: "t" },
    h("thead", {}, h("tr", {}, ...["mode", "give (mm)", "swing ± (mm)", "predicted (mm)", "stiffness (N/mm)", "overshoot", "settles in (s)", "still moving", "left after letting go (mm)"].map((c) => h("th", {}, c)))),
    h("tbody", {}, ...rows)),
    h("div", { class: "hint" }, `Pushed at ${r.body} (the tool's point), from ${r.tool.map((v) => (v * 1e3).toFixed(0)).join(", ")} mm. Predicted: position J kp⁻¹ Jᵀ F (the joints' springs), impedance F ÷ K. `,
      "Overshoot and ringing: the step excites the arm (the joints' damping kd against the inertia); the free mode has no spring, so it keeps moving while pushed."));
}

document.addEventListener("DOMContentLoaded", () => { ptCard(); ptFormSync(); });
