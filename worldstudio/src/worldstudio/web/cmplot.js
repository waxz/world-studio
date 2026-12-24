// The charts of the tool, in the dock over the 3D view (jointmon.js), recorded as the state comes (no task, no recording needed).
//   Tool        the target, the planned path (where the controller's command puts the tool) and the tool itself, per axis
//   Error       position: tool less target, tool less planned. Impedance: the error and the spring-damper force it makes, and force against
//               error (the spring's line: its stiffness). Force: the commanded force against the one asked for, and the tool's speed
//   Difference  the mirrored robot's tool less this one's
// Uses app.js's helpers ($, h, st) and compliance.js's state (CM, cmTask, cmInfo).

const CMP = { rows: [], robot: "", hover: null };
const svgMk = (tag, a, text) => { const e = document.createElementNS("http://www.w3.org/2000/svg", tag); for (const k in a) e.setAttribute(k, a[k]); if (text !== undefined) e.textContent = text; return e; };
const CMP_BOT = ["#7c3aed", "#b45309", "#0891b2", "#be185d", "#4d7c0f"];   // the mirrored robots: a colour each, not an axis
const CMP_AX = ["x", "y", "z"], CMP_INK = ["#dc2626", "#16a34a", "#2563eb"];   // the 3D view's axes: x red, y green, z blue

function cmpSample() {
  const T = st() && st().teleop, R = T && T.robots && typeof tpRobot === "function" ? tpRobot() : null;
  if (!T || !R) return;
  if (CMP.robot !== R.name) { CMP.robot = R.name; CMP.rows = []; }
  const others = {}, tk = (S.live && S.live.tasks && S.live.tasks.robots) || {};
  if (MR.live && MR.live.robots[R.name]) for (const n of MR.live.group) {
    if (n === R.name) continue;
    const m = MR.live.robots[n], c = ((tk[n] || {}).tasks || []).find((x) => x.kind === "compliance" && x.state === "running"), x = (c && c.result) || {};
    if (m && m.tool) others[n] = { tool: m.tool.pos, planned: m.planned, target: m.target && m.target.pos, force: x.force || null, error: x.error || null };
  }
  const now = performance.now() / 1000, run = cmTask(), x = (run && run.result) || {};
  const tool = T.tool && T.tool.pos, last = CMP.rows[CMP.rows.length - 1];
  if (!tool || (last && now - last.t < 0.05)) return;
  CMP.rows.push({ t: now, others, mode: (run && run.params && run.params.mode) || "position", tool: tool.slice(), planned: T.planned ? T.planned.slice() : null,
    target: T.target && T.target.pos ? T.target.pos.slice() : null, force: x.force ? x.force.slice() : null, error: x.error ? x.error.slice() : null,
    wrench: run && run.params && run.params.wrench ? run.params.wrench.slice() : null, axes: run && run.params && run.params.axes ? run.params.axes.slice() : [] });
  while (CMP.rows.length && CMP.rows[0].t < now - 120) CMP.rows.shift();
}

// one chart in its box {x0, x1, y0, y1}: lines over time, its own y scale; s.series: [{name, ink, dash, width, v: (row) => number|null}]
function cmpStrip(svg, rows, X, box, s) {   // s.scale: the series its scale has to hold (charts to compare)
  const mk = svgMk, { x0, x1, y0, y1 } = box;
  let lo = Infinity, hi = -Infinity;
  for (const q of s.scale || s.series) for (const r of rows) { const v = q.v(r); if (Number.isFinite(v)) { lo = Math.min(lo, v); hi = Math.max(hi, v); } }
  svg.append(mk("text", { x: x0, y: y0 + 10, "font-size": 11, fill: "currentColor", "font-weight": 600 }, `${s.title} (${s.unit})`));
  if (!Number.isFinite(lo)) { svg.append(mk("text", { x: x0, y: (y0 + y1) / 2, "font-size": 11, fill: "currentColor", opacity: ".7" }, s.none || "no data yet")); return null; }
  const least = s.unit === "mm" || s.unit === "mm/s" ? 2 : 0.2;   // a flat line: a span this wide, so the ticks stay apart
  if (hi - lo < least) { const c = (hi + lo) / 2; lo = c - least / 2; hi = c + least / 2; }
  const pad = (hi - lo) * 0.08, top = y0 + 16;
  lo -= pad; hi += pad;
  const Y = (v) => y1 - (v - lo) / (hi - lo) * (y1 - top);
  [lo + pad, (lo + hi) / 2, hi - pad].forEach((v, i) => svg.append(
    mk("line", { x1: x0, x2: x1, y1: Y(v), y2: Y(v), stroke: "currentColor", opacity: i === 1 ? ".08" : ".15" }),
    mk("text", { x: x0 - 3, y: Y(v) + 4, "text-anchor": "end", "font-size": 11, fill: "currentColor", opacity: ".8" }, (Math.abs(v) >= 100 ? v.toFixed(0) : Math.abs(hi - lo) < 5 ? v.toFixed(2) : v.toFixed(1)))));
  if (lo < 0 && hi > 0) svg.append(mk("line", { x1: x0, x2: x1, y1: Y(0), y2: Y(0), stroke: "currentColor", opacity: ".3" }));
  const step = Math.max(1, Math.floor(rows.length / 300));
  for (const q of s.series) {
    const segs = [[]];
    for (let i = 0; i < rows.length; i += step) {
      const v = q.v(rows[i]);
      if (Number.isFinite(v)) segs[segs.length - 1].push(`${X(rows[i].t).toFixed(1)},${Y(v).toFixed(1)}`);
      else if (segs[segs.length - 1].length) segs.push([]);
    }
    for (const pts of segs) if (pts.length > 1) svg.append(mk("polyline", { points: pts.join(" "), fill: "none", stroke: q.ink, "stroke-width": q.width || 1.5, "stroke-dasharray": q.dash || "", "stroke-linejoin": "round" }));
  }
  return Y;
}

// what a view shows in a mode: {strips, legend, note, side}
function cmpView(view, mode, rows, bots, me) {
  const last = rows[rows.length - 1], ax = (v, more) => CMP_AX.map((a, i) => ({ name: a, ink: CMP_INK[i], v: v(i), ...more })), axes = CMP_AX.map((a, i) => [CMP_INK[i], "", a]);
  const mm = (k, i) => (r) => (r[k] ? r[k][i] * 1000 : NaN), ofBot = (n, f) => (r) => (r.others && r.others[n] ? f(r.others[n]) : NaN);
  const mirrored = (own) => {   // the same charts for each mirrored robot, on the same scale
    if (!bots.length) return own;
    const out = own.flatMap((s) => { const all = [{ ...s, title: `${me}: ${s.title}` }, ...bots.map((n) => ({ ...s, title: `${n}: ${s.title}`, series: s.series.map((x) => ({ ...x, v: ofBot(n, x.v) })) }))];
      const scale = all.flatMap((x) => x.series); return all.map((x) => ({ ...x, scale })); });
    return out;
  };
  if (view === "gap") return { strips: bots.map((n) => ({ title: `tool: ${n} − ${me}`, unit: "mm", series: cmpGap(n) })), legend: axes,
    note: "Each tool in its own robot's base frame. While they move, a few ms between the two simulations show here too." };
  if (view === "tool") return {
    strips: CMP_AX.map((a, i) => ({ title: `tool ${a}`, unit: "mm", series: [{ name: "target", ink: "currentColor", dash: "2 3", width: 1, v: mm("target", i) }, { name: "planned", ink: CMP_INK[i], dash: "6 3", width: 1.2, v: mm("planned", i) },
      ...bots.map((n, k) => ({ name: n, ink: CMP_BOT[k % CMP_BOT.length], width: 4, v: ofBot(n, mm("tool", i)) })), { name: bots.length ? me : "tool", ink: CMP_INK[i], v: mm("tool", i) }] })),
    legend: [["currentColor", "2 3", "target"], ["#6b7280", "6 3", "planned path"], ["#6b7280", "", bots.length ? me : "tool"], ...bots.map((n, k) => [CMP_BOT[k % CMP_BOT.length], "", `${n} (wide, underneath)`])],
    note: "Dashed: the planner's path to each new target. Solid: where the tool really goes. A gap that stays is the drives' error under load." };
  if (mode === "cartesian_impedance") return {
    strips: mirrored([{ title: "tool error from the target", unit: "mm", series: ax((i) => mm("error", i)) }, { title: "spring-damper force", unit: "N", series: ax((i) => (r) => (r.force ? r.force[i] : NaN)) }]),
    legend: axes, side: cmpScatter(rows, svgMk), note: "Push the tool and let go: the error rises and the force follows it, then both fall back as the spring returns it. A ringing line is too little damping." };
  if (mode === "force") {
    const fa = (last && last.axes) || [], on = (s) => s.filter((_, i) => fa.includes(CMP_AX[i])), f = (i) => (r) => (r.force ? r.force[i] : NaN), none = "tick a force axis to see it here";
    const speed = (i) => (r) => { const k = rows.indexOf(r); if (k < 2) return NaN; const p = rows[k - 2]; return (r.tool[i] - p.tool[i]) / (r.t - p.t) * 1000; };
    return { strips: [{ title: "force: commanded, and asked for", unit: "N", none, series: [...on(ax(f)), ...on(ax((i) => (r) => (r.wrench ? r.wrench[i] : NaN), { dash: "4 3", width: 1 })).map((x) => ({ ...x, name: `${x.name} asked` }))] },
      { title: "tool speed", unit: "mm/s", none, series: on(ax(speed)) }, ...bots.map((n) => ({ title: `${n}: commanded force`, unit: "N", none, series: on(ax((i) => ofBot(n, f(i)))) }))],
    legend: [...axes.filter((x) => fa.includes(x[2])), ["currentColor", "4 3", "asked for"]],
    note: "In free air the tool moves at most at force ÷ damping (the joints' own damping and friction slow it more); at contact the speed drops to 0 and the commanded force holds what was asked." };
  }
  const err = (k) => (i) => (r) => (r.tool && r[k] ? (r.tool[i] - r[k][i]) * 1000 : NaN);
  return { strips: mirrored([{ title: "tool error", unit: "mm", series: [...ax(err("target")).map((x) => ({ ...x, name: `${x.name} − target` })), ...ax(err("planned"), { dash: "4 3", width: 1 }).map((x) => ({ ...x, name: `${x.name} − planned` }))] }]),
    legend: [...axes, ["#6b7280", "", "tool − target"], ["#6b7280", "4 3", "tool − planned path"]], side: cmpErrTable(rows, bots),
    note: "Tool − target: large while moving, then the steady error. Tool − planned: how well the drives follow the planner's path." };
}

function cmpDraw(view) {   // called by the dock (jmDraw), four times a second
  const host = $("#cm-plot");
  if (!host || !host.clientWidth) return;
  cmpSample();
  const win = JM.win, t1 = CMP.rows.length ? CMP.rows[CMP.rows.length - 1].t : 0, t0 = t1 - win, rows = CMP.rows.filter((r) => r.t >= t0), last = rows[rows.length - 1];
  const mode = last ? last.mode : CM.mode, bots = last ? Object.keys(last.others || {}) : [], mk = svgMk;
  const { strips, legend, note, side } = cmpView(view, mode, rows, bots, CMP.robot);
  // side by side where there is room, else one under the other
  const W = Math.max(280, host.clientWidth), cols = Math.max(1, Math.min(strips.length, Math.floor(W / 250), bots.length && strips.length > 3 ? 2 : 3)), nr = Math.ceil(strips.length / cols);
  const sh = nr === 1 ? 175 : 112, H = nr * sh + 4, cw = W / cols;
  const box = strips.map((_, k) => { const c = k % cols, r = Math.floor(k / cols); return { x0: c * cw + 40, x1: (c + 1) * cw - 8, y0: r * sh + 2, y1: (r + 1) * sh - 18 }; });
  const X = box.map((b) => (t) => b.x0 + (t - t0) / win * (b.x1 - b.x0));
  const svg = mk("svg", { viewBox: `0 0 ${W} ${H}`, width: "100%", style: "display:block", role: "img", "aria-label": strips.map((s) => s.title).join("; ") });
  const Ys = strips.map((s, k) => {
    [0, 1].forEach((f) => svg.append(mk("text", { x: f ? box[k].x1 : box[k].x0, y: box[k].y1 + 13, "text-anchor": f ? "end" : "start", "font-size": 11, fill: "currentColor", opacity: ".8" }, `${(-win * (1 - f)).toFixed(0)} s`)));
    return cmpStrip(svg, rows, X[k], box[k], s);
  });
  // the hover: a line in every chart at that time, a dot on each of their lines, and a tooltip with the values of the chart under the pointer (kept through the redraws)
  const marks = mk("g", { "pointer-events": "none" }), hit = mk("rect", { x: 0, y: 0, width: W, height: H, fill: "transparent" });
  svg.append(marks, hit);
  const tip = h("div", { class: "cmp-tip hidden", role: "tooltip" });
  const show = (at) => {
    const b0 = box[at.k] || box[0], t = t0 + (at.x - b0.x0) / (b0.x1 - b0.x0) * win;
    let best = null; for (const r of rows) if (!best || Math.abs(r.t - t) < Math.abs(best.t - t)) best = r;
    if (!best) return;
    marks.replaceChildren();
    const rowsOf = strips.map((s, k) => {
      const x = X[k](best.t);
      marks.append(mk("line", { x1: x, x2: x, y1: box[k].y0 + 14, y2: box[k].y1, stroke: "currentColor", opacity: ".35" }));
      return s.series.map((q) => {
        const v = q.v(best);
        if (Ys[k] && Number.isFinite(v)) marks.append(mk("circle", { cx: x, cy: Ys[k](v), r: 3, fill: q.ink, stroke: "var(--panel)", "stroke-width": 1 }));
        return h("div", { class: "cmp-tip-row" }, cmpKey(mk, q.ink, q.dash), h("span", {}, q.name), h("b", {}, Number.isFinite(v) ? `${v.toFixed(Math.abs(v) >= 100 ? 1 : 2)} ${s.unit}` : "–"));
      });
    });
    const k = strips[at.k] ? at.k : 0;
    tip.replaceChildren(h("div", { class: "cmp-tip-title" }, `${strips[k].title} · ${(best.t - t1).toFixed(1)} s`), ...rowsOf[k]);
    tip.classList.remove("hidden");
    tip.style.top = `${svg.getBoundingClientRect().top - host.getBoundingClientRect().top + box[k].y0}px`;
    const px = X[k](best.t);   // beside the line, on the side with room
    tip.style.left = px > W / 2 ? "" : `${px + 12}px`;
    tip.style.right = px > W / 2 ? `${W - px + 12}px` : "";
  };
  hit.addEventListener("mousemove", (ev) => { const b = svg.getBoundingClientRect(), x = (ev.clientX - b.left) / b.width * W, y = (ev.clientY - b.top) / b.height * H;
    CMP.hover = { x, k: Math.min(strips.length - 1, Math.min(nr - 1, Math.floor(y / sh)) * cols + Math.min(cols - 1, Math.floor(x / cw))) }; show(CMP.hover); });
  hit.addEventListener("mouseleave", () => { CMP.hover = null; marks.replaceChildren(); tip.classList.add("hidden"); });
  host.replaceChildren(h("div", { class: "cmp-legend", title: note }, ...legend.map(([ink, dash, label]) => h("span", {}, cmpKey(mk, ink, dash), label))), svg, h("div", { class: "hint" }, note), tip);
  $("#cm-side").replaceChildren(...(side && JM.table ? [side] : []));
  if (CMP.hover) show(CMP.hover);
}

// a mirrored robot's tool less this one's, per axis (each in its own base frame), mm
const cmpGap = (n) => CMP_AX.map((a, i) => ({ name: a, ink: CMP_INK[i], v: (r) => (r.tool && r.others && r.others[n] ? (r.others[n].tool[i] - r.tool[i]) * 1000 : NaN) }));

function cmpKey(mk, ink, dash) {
  const s = mk("svg", { width: 22, height: 8, style: "vertical-align:middle;margin-right:4px" });
  s.append(mk("line", { x1: 1, x2: 21, y1: 4, y2: 4, stroke: ink, "stroke-width": CMP_BOT.includes(ink) ? 4 : 2, "stroke-dasharray": dash || "" }));
  return s;
}

// force against error per axis: the spring's line; its slope is the stiffness the panel sets (N/m), the scatter around it the damping
function cmpScatter(rows, mk) {
  const W = 440, H = 150, pts = rows.filter((r) => r.error && r.force);
  const svg = mk("svg", { viewBox: `0 0 ${W} ${H}`, width: "100%", style: "display:block", role: "img", "aria-label": "force against error" });
  let em = 0.5, fm = 0.5;
  for (const r of pts) for (let i = 0; i < 3; i++) { em = Math.max(em, Math.abs(r.error[i] * 1000)); fm = Math.max(fm, Math.abs(r.force[i])); }
  em *= 1.1; fm *= 1.1;
  const X = (e) => 40 + (e + em) / (2 * em) * 396, Y = (f) => H - 18 - (f + fm) / (2 * fm) * (H - 30);
  svg.append(mk("line", { x1: 40, x2: 436, y1: Y(0), y2: Y(0), stroke: "currentColor", opacity: ".3" }), mk("line", { x1: X(0), x2: X(0), y1: 6, y2: H - 18, stroke: "currentColor", opacity: ".3" }),
    mk("text", { x: 436, y: H - 4, "text-anchor": "end", "font-size": 9, fill: "currentColor", opacity: ".75" }, `error, mm (±${em.toFixed(1)})`),
    mk("text", { x: 42, y: 14, "font-size": 9.5, fill: "currentColor", "font-weight": 600 }, `force against error (N, ±${fm.toFixed(1)}): the line is the stiffness set`));
  for (let i = 0; i < 3; i++) {
    const k = CM.stiffness[i] / 1000;  // N per mm
    const e = Math.min(em, fm / Math.max(k, 1e-9));
    svg.append(mk("line", { x1: X(-e), x2: X(e), y1: Y(-k * e), y2: Y(k * e), stroke: CMP_INK[i], "stroke-dasharray": "4 3", opacity: ".7" }));
  }
  const step = Math.max(1, Math.floor(pts.length / 200));
  for (let j = 0; j < pts.length; j += step) for (let i = 0; i < 3; i++) svg.append(mk("circle", { cx: X(pts[j].error[i] * 1000).toFixed(1), cy: Y(pts[j].force[i]).toFixed(1), r: 2, fill: CMP_INK[i], opacity: ".55" }));
  return svg;
}

// the position mode's error over the window: the distance in bold, x y z under it; against the target and against the planned path
function cmpErrTable(rows, bots) {
  const stats = (k, rows) => {
    const out = [[], [], [], []];
    for (const r of rows) {
      if (!r.tool || !r[k]) continue;
      const e = CMP_AX.map((a, i) => (r.tool[i] - r[k][i]) * 1000);
      [Math.hypot(...e), ...e].forEach((v, i) => out[i].push(v));
    }
    return out[0].length ? [(a) => a[a.length - 1], (a) => a.reduce((x, y) => x + y, 0) / a.length, (a) => Math.sqrt(a.reduce((x, y) => x + y * y, 0) / a.length), (a) => a.reduce((x, y) => Math.max(x, Math.abs(y)), 0)].map((f) => out.map(f)) : null;
  };
  const f = (v) => (Math.abs(v) < 0.005 ? 0 : v).toFixed(Math.abs(v) >= 10 ? 1 : 2);
  const row = (label, S) => h("tr", {}, h("td", {}, label), ...[0, 1, 2, 3].map((k) => h("td", { class: "num" }, S ? h("b", {}, f(S[k][0])) : "–", S ? h("small", { class: "err-xyz" }, S[k].slice(1).map(f).join("  ")) : null)));
  return h("table", { class: "t compact" },
    h("thead", {}, h("tr", {}, h("th", {}, "mm"), ...[["now", ""], ["mean", ""], ["RMS", "root mean square"], ["largest", ""]].map(([c, t]) => h("th", { class: "num", title: t }, c)))),
    h("tbody", {}, ...[null, ...bots].flatMap((n) => { const rr = n ? rows.map((r) => (r.others && r.others[n]) || {}) : rows;
      return [bots.length ? h("tr", {}, h("th", { colspan: 5 }, n || CMP.robot)) : null, row("tool − target", stats("target", rr)), row("tool − planned", stats("planned", rr))]; }),
    h("tr", {}, h("td", { colspan: 5, class: "hint" }, `over the last ${JM.win} s · bold: the distance; under it x, y, z`))));
}
