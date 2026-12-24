// The co-design metrics in the Benchmark card (robotnode/codesign.py, the bench "codesign"): the job they are measured at, and under the comparison
// a view of them: goals against a reference design, the job's limits, and side-view maps of load and stop.
const CD = { job: JSON.parse(localStorage.getItem("ws.cd.job") || "null"), jobDefault: null, limits: {}, ref: localStorage.getItem("ws.cd.ref") || "" };
const CD_JOB = [
  ["zone_min", "work zone from", "m", 0.05, "the tool's distance from the base axis: the zone's inner edge"],
  ["zone_max", "work zone to", "m", 0.05, "the zone's outer edge; the load must also hold in its outer 0.1 m"],
  ["load", "workpiece", "kg", 0.5, "limit: the arm moves it in 90 % of the zone's poses; also the load of the stop"],
  ["press", "press force", "N", 5, "limit: up, out and sideways, in 90 % of the zone's poses"],
  ["reach", "reach", "m", 0.05, "limit: the arm stretched out level"],
  ["speed", "tool speed", "m/s", 0.25, "the speed of the tool when the stop signal comes"],
  ["stop_within", "stop within", "mm", 10, "for the highest speed: the way the tool may still move after the signal", 1e3]];
// one hue, light to dark: dark is the bad end of both maps (little load, a long way), so the two read alike
const CD_RAMP = ["#fde4e1", "#f6b5ae", "#e07a73", "#b93a3c", "#6e0f19"];
const CD_MAPS = [
  { k: "load_kg", name: "Load it can move", unit: "kg", steps: [4, 3, 2, 1], up: true },
  { k: "stop_mm", name: "Stop with the load", unit: "mm", steps: [30, 50, 75, 100], up: false }];
const CD_GOALS = ["load_kg", "stop_load_mm", "price_usd"];
const CD_ROWS = ["load_kg", "stop_load_mm", "price_usd", "top_speed", "stop_empty_mm", "press_n", "push_hard_n", "reach_m"];

const cdKeys = () => Object.keys(CD.jobDefault || CD.job || {}).sort();
const cdSameJob = (a, b) => !b || (!!a && cdKeys().every((k) => a[k] === b[k]));
const cdRun = (c) => (c.col && c.col.runs.codesign) || null;
const cdMixedJobs = (cols) => { const js = cols.map(cdRun).filter(Boolean).map((r) => r.job); return js.some((j) => !cdSameJob(j, js[0])); };
const cdSave = () => { localStorage.setItem("ws.cd.job", JSON.stringify(CD.job)); bmDraw(); };

function cdSetup(r) {   // bench_list's defaults; a saved job from an older version gets the new keys
  CD.jobDefault = r.job || null; CD.limits = r.job_limits || {};
  if (CD.jobDefault) CD.job = Object.fromEntries(Object.entries(CD.jobDefault).map(([k, v]) => [k, CD.job && typeof CD.job[k] === typeof v ? CD.job[k] : v]));
}
const cdJobText = (j) => `${j.load} kg in ${j.zone_min} to ${j.zone_max} m, ${j.press} N, reach ${j.reach} m, stop from ${j.speed} m/s${j.full_peak ? ", full peak torque" : ""}`;

function cdJobPanel(busy) {
  if (!CD.job) return null;
  const same = cdSameJob(CD.job, CD.jobDefault);
  return h("details", { class: "bm-cond", id: "cd-job", open: !same },
    h("summary", {}, "Job of the co-design metrics ", h("span", { class: "hint" }, cdJobText(CD.job), same ? " (the default)" : " (changed: compares only with runs at the same job)")),
    h("div", { class: "bm-cond-grid" }, ...CD_JOB.map(([k, label, unit, step, tip, scale = 1]) => h("label", { title: tip }, label,
      h("input", { type: "number", id: `cd-${k}`, step, min: 0, value: +(CD.job[k] * scale).toPrecision(6), disabled: busy,
        onchange: (e) => { const v = Number(e.target.value) / scale, [lo, hi] = CD.limits[k] || [0, Infinity], n = { ...CD.job, [k]: v };
          const bad = e.target.value === "" || !Number.isFinite(v) || v < lo || v > hi ? `${label}: ${lo * scale} to ${hi * scale} ${unit}` : n.zone_max < n.zone_min + 0.05 - 1e-9 ? "the zone's outer edge must be at least 0.05 m beyond its inner edge" : "";
          if (bad) { toast("warn", bad); e.target.value = +(CD.job[k] * scale).toPrecision(6); return; }
          CD.job = n; cdSave(); } }),
      h("span", { class: "hint" }, unit)))),
    h("label", { class: "cd-check", title: "off: the torque the design's driver allows (its actuator's current, often 85 %). On: the motors' datasheet peak" },
      h("input", { type: "checkbox", id: "cd-full_peak", checked: CD.job.full_peak, disabled: busy, onchange: (e) => { CD.job = { ...CD.job, full_peak: e.target.checked }; cdSave(); } }), " use the motors' full peak torque, not the driver's limit"),
    h("div", { class: "bm-bar" }, h("button", { class: "btn small ghost", disabled: busy || same, onclick: () => { CD.job = { ...CD.jobDefault }; localStorage.removeItem("ws.cd.job"); bmDraw(); } }, "the default")));
}

// ---- the view ----
function cdPanel() {
  const cols = BM.cols.map((c, i) => ({ ...c, col: bmColumn(c), ink: BM_PAL[i % BM_PAL.length] })), have = cols.filter(cdRun);
  const head = h("b", {}, "3 · Co-design metrics");
  if (!CD.jobDefault) return h("div", { class: "cd", id: "cd-view" }, head, h("div", { class: "hint" }, "This studio was started before the co-design metrics were added: restart it to use them."));
  if (!have.length) return h("div", { class: "cd", id: "cd-view" }, h("div", { class: "bm-bar" }, head, BM.target ? h("button", { class: "btn small", disabled: !!BM.busy, onclick: () => bmRun(["codesign"]) }, `▶ measure ${bmName(BM.target)}`) : null),
    h("div", { class: "hint" }, "How good is the body together with its controller, for one job? Load, stop with a load, touch and price. No loaded design has them for this job yet."));
  const id = (c) => `${c.config}|${c.batch || ""}`, ref = have.find((c) => id(c) === CD.ref) || have[0], mixed = cdMixedJobs(cols);
  const pick = h("select", { id: "cd-ref", title: "the design the others are compared with", onchange: (e) => { CD.ref = e.target.value; localStorage.setItem("ws.cd.ref", CD.ref); bmDraw(); } },
    ...have.map((c) => h("option", { value: id(c), selected: c === ref }, bmName(c.config) + (c.batch ? ` (${c.col.label || c.batch})` : ""))));
  return h("div", { class: "cd", id: "cd-view" },
    h("div", { class: "bm-bar" }, head, have.length > 1 ? h("span", { class: "hint" }, "compared with") : null, have.length > 1 ? pick : null),
    mixed ? h("div", { class: "bm-verdict warn" }, "These columns were measured at different jobs, so they are not compared: ", have.map((c) => `${bmName(c.config)}: ${cdJobText(cdRun(c).job)}`).join("; "))
      : h("div", { class: "hint" }, `Job: ${cdJobText(cdRun(ref).job)}`),
    h("div", { class: "bm-scroll" }, cdTable(have, ref, mixed)),
    cdFront(have, ref, mixed),
    ...CD_MAPS.map((m) => cdMaps(have, m)),
    cdNotes(have), cdHow());
}

function cdTable(have, ref, mixed) {
  const m0 = cdRun(ref).metrics;
  const cell = (c, k) => {
    const r = cdRun(c), m = r.metrics[k], v = m && m.value;
    if (v == null) return h("td", { class: "num" }, k === "stop_load_mm" || k === "stop_empty_mm" ? "does not stop" : "–");
    const ok = r.checks[k], out = [bmFmt(v), m.pm ? h("span", { class: "hint" }, ` ± ${bmFmt(m.pm)}`) : null];
    if (ok !== undefined) out.push(h("div", { class: ok ? "cd-ok" : "cd-no" }, ok ? "✓ job" : "✗ job"));
    const b = m0[k] && m0[k].value;
    if (c !== ref && !mixed && b) {
      const p = 100 * (v / b - 1), sure = Math.abs(v - b) > 2 * Math.hypot(m.pm || 0, m0[k].pm || 0) && Math.abs(p) >= 0.5;
      const good = m.better && sure ? ((p > 0) === (m.better === "higher") ? " cd-ok" : " cd-no") : "";
      out.push(h("div", { class: "cd-d" + good, title: sure ? "" : "within what the sampled poses leave open: not a real difference" }, sure ? `${p > 0 ? "+" : "−"}${Math.abs(p).toFixed(0)} % ${good === " cd-ok" ? "better" : "worse"}` : "about the same"));
    }
    return h("td", { class: "num" }, ...out);
  };
  return h("table", { class: "t bm-t cd-t" }, h("thead", {}, h("tr", {}, h("th", {}, "metric"), ...have.map((c) => h("th", { class: "bm-col", style: `color:${c.ink}` }, "● ", bmName(c.config), c === ref && have.length > 1 ? h("div", { class: "hint" }, "reference") : null)))),
    h("tbody", {}, ...CD_ROWS.map((k) => { const m = have.map((c) => cdRun(c).metrics[k]).find(Boolean);
      return h("tr", { class: CD_GOALS.includes(k) ? "cd-goal" : "" }, h("td", {}, m.label, h("span", { class: "hint" }, ` ${m.unit}`)), ...have.map((c) => cell(c, k))); })));
}

function cdFront(have, ref, mixed) {   // which designs no other beats in all three goals (load, stop, price)
  if (have.length < 2 || mixed) return null;
  const G = have.map((c) => CD_GOALS.map((k) => { const m = cdRun(c).metrics[k]; return !m || (m.value == null && k !== "stop_load_mm") ? null : { v: m.value == null ? Infinity : (m.better === "higher" ? -1 : 1) * m.value, pm: m.pm || 0 }; }));   // (no stop: the worst)
  const full = G.map((g) => g.every(Boolean));
  if (full.filter(Boolean).length < 2) return h("div", { class: "hint" }, "Which design is beaten? This needs the motors' price of two designs.");
  const less = (a, b) => b.v - a.v > 2 * Math.hypot(a.pm, b.pm) + 1e-9;
  const beats = (a, b) => a.every((x, i) => !less(b[i], x)) && a.some((x, i) => less(x, b[i]));
  return h("div", { class: "bm-verdict" }, ...have.map((c, i) => {
    const by = full[i] ? have.filter((_, j) => j !== i && full[j] && beats(G[j], G[i])).map((d) => bmName(d.config)) : null;
    return h("div", {}, h("b", { style: `color:${c.ink}` }, "● ", bmName(c.config)), !by ? ": not judged, a goal is missing" : by.length ? `: beaten by ${by.join(", ")} (not worse in load, stop and price, better in one)` : ": not beaten, a good choice for some job and budget");
  }));
}

function cdMaps(have, m) {
  const colour = (v) => { if (v == null) return "transparent"; if (v < 0) return "#111"; let i = 0; for (const s of m.steps) if (m.up ? v < s : v > s) i++; return CD_RAMP[i]; };
  const W = Math.max(...have.map((c) => cdRun(c).maps.rmax)), H = Math.max(...have.map((c) => cdRun(c).maps.zmax)), px = 190 / Math.max(W, H);   // one scale for every arm
  const one = (c) => {
    const M = cdRun(c).maps, z = cdRun(c).job, s = M.cell * px, X = 30, Y = 8 + H * px, NS = "http://www.w3.org/2000/svg";
    const el = (t, a, txt) => { const e = document.createElementNS(NS, t); for (const [k, v] of Object.entries(a)) e.setAttribute(k, v); if (txt !== undefined) e.textContent = txt; return e; };
    const svg = el("svg", { viewBox: `0 0 ${X + W * px + 14} ${Y + 32}`, width: X + W * px + 14, height: Y + 32, role: "img", "aria-label": `${m.name}, ${bmName(c.config)}, side view` });
    M[m.k].forEach((row, i) => row.forEach((v, j) => { if (v == null) return;
      const e = el("rect", { x: X + j * s, y: Y - (i + 1) * s, width: s + 0.3, height: s + 0.3, fill: colour(v) });
      e.append(el("title", {}, `${(j * M.cell).toFixed(2)} to ${((j + 1) * M.cell).toFixed(2)} m out, ${(i * M.cell).toFixed(2)} to ${((i + 1) * M.cell).toFixed(2)} m high: ${v < 0 ? "does not stop" : `${bmFmt(v)} ${m.unit}`}`)); svg.append(e); }));
    for (const x of [z.zone_min, z.zone_max]) if (x <= W) svg.append(el("line", { x1: X + x * px, x2: X + x * px, y1: 6, y2: Y, class: "cd-zone" }));
    svg.append(el("path", { d: `M${X} 6V${Y}H${X + W * px + 6}`, class: "cd-axis" }));
    const step = Math.max(W, H) > 1.2 ? 0.5 : 0.2;
    for (let v = 0; v <= W + 1e-9; v += step) svg.append(el("text", { x: X + v * px, y: Y + 13, "text-anchor": "middle" }, +v.toFixed(1)));
    for (let v = step; v <= H + 1e-9; v += step) svg.append(el("text", { x: X - 5, y: Y - v * px + 4, "text-anchor": "end" }, +v.toFixed(1)));
    svg.append(el("text", { x: X + (W * px) / 2, y: Y + 27, "text-anchor": "middle" }, "distance from the base (m)"));
    return h("figure", {}, h("figcaption", { style: `color:${c.ink}` }, "● ", bmName(c.config)), svg);
  };
  const lab = m.steps.map((s, i) => (i ? `${m.up ? s : m.steps[i - 1]}–${m.up ? m.steps[i - 1] : s}` : m.up ? `over ${s}` : `under ${s}`)).concat(m.up ? `under ${m.steps.at(-1)}` : `over ${m.steps.at(-1)}`);
  return h("div", { class: "cd-maps" },
    h("div", { class: "bm-bar" }, h("b", {}, m.name), h("span", { class: "hint" }, `side view, typical value at each place; between the dashed lines: the work zone`)),
    h("div", { class: "cd-legend" }, ...lab.map((t, i) => h("span", {}, h("i", { style: `background:${CD_RAMP[i]}` }), `${t} ${m.unit}`)),
      have.some((c) => cdRun(c).maps[m.k].flat().includes(-1)) ? h("span", {}, h("i", { style: "background:#111" }), "does not stop") : null),
    h("div", { class: "cd-figs" }, ...have.map(one)));
}

function cdNotes(have) {
  const N = have.flatMap((c) => (cdRun(c).notes || []).map((t) => [c, t]));
  return N.length ? h("div", { class: "cd-notes" }, ...N.map(([c, t]) => h("div", { class: "hint" }, h("span", { style: `color:${c.ink}` }, "● "), `${bmName(c.config)}: ${t}`))) : null;
}

function cdHow() {
  const row = (n, eq, t) => h("div", { class: "cd-eq" }, h("b", {}, n), h("div", { class: "mono" }, eq), h("div", { class: "hint" }, t));
  return h("details", { class: "cd-how" }, h("summary", {}, "How are they calculated?"),
    h("div", {},
      row("Load", "P = max m, with |M q̈ + τg + Jᵀ m (a + g)| ≤ τpeak", "the largest load that no joint is too weak for, moved with 2 m/s²"),
      row("Stop", "τ = Kp (qs − q) − Kd q̇ + weight, |τ| ≤ τpeak", "the controller holds the stop position with the design's own gains; the tool's longest way, worst of 6 directions"),
      row("Highest speed", "v max, with stop ≤ limit", "the same stop, turned round"),
      row("Smallest force", "Fs = min τfriction / |Jᵀe|", "the push that is just larger than the friction of one joint"),
      row("First peak of a hit", "F = v √(k m)", "0.25 m/s against a hand of 75 N/mm; m: the mass felt at the tool")),
    h("div", { class: "hint" }, "Calculated, not measured. 6,000 poses, the same for every run. Not included: the arm touching itself, the drives' speed limits, bending. The friction is often an estimate, and then so is the smallest force."));
}
