// The Benchmark card (robotnode/benchmark.py, the studio's bench_* actions). A design is a robot config of the workspace; each has a report
// (<workspace>/reports/benchmark/<config>.jsonl) that every run is added to. Run the tests on any design in one click, load the reports of
// the designs to compare, and read off the best: per test the winner, over all the tests a ranking.
const BM = { benches: {}, designs: [], folder: "", reports: {}, pick: JSON.parse(localStorage.getItem("ws.bm.pick") || "null"),
  cond: JSON.parse(localStorage.getItem("ws.bm.cond") || "null"), condDefault: null, limits: {}, target: null, label: "", cols: JSON.parse(localStorage.getItem("ws.bm.cols") || "[]"), busy: null, seen: null };
const BM_PAL = ["#0072B2", "#E69F00", "#009E73", "#D55E00", "#56B4E9", "#CC79A7", "#8c564b", "#555555"];   // Okabe-Ito, one a column, fixed order

const bmIsFree = (bench) => bench === "ik" || bench === "design" || bench === "codesign" || bench.startsWith("cd_") || bench.startsWith("sim_");   // tests that run under no conditions (robotnode/benchmark.py: FREE)
const bmTests = () => Object.keys(BM.benches).filter((b) => !/^(cd|sim)_/.test(b));   // the control tests of part 1; the co-design modules have a part of their own
const bmSaveCols = () => localStorage.setItem("ws.bm.cols", JSON.stringify(BM.cols));
const bmDesign = (cfg) => BM.designs.find((d) => d.config === cfg);
const bmName = (cfg) => (bmDesign(cfg) || { name: String(cfg).split(/[\\/]/).pop().replace(/\.ya?ml$/, "") }).name;

async function bmLoad() {
  const r = await act("bench_list", {});
  if (!r || !r.designs) return;
  BM.benches = r.benches; BM.designs = r.designs; BM.folder = r.folder; BM.condDefault = r.conditions; BM.limits = r.limits || {};
  cdSetup(r);
  if (!BM.cond) BM.cond = { ...r.conditions };
  if (!BM.pick) BM.pick = bmTests();
  const cur = BM.designs.find((d) => d.current);
  if (!BM.target || !bmDesign(BM.target)) BM.target = cur ? cur.config : BM.designs[0] && BM.designs[0].config;
  BM.cols = BM.cols.filter((c) => bmDesign(c.config));
  if (!BM.cols.length) {   // first time: the design shown, then others with reports
    const ds = BM.designs.filter((d) => d.runs && !d.current).slice(0, 3);
    BM.cols = [...(cur && cur.runs ? [cur] : []), ...ds].map((d) => ({ config: d.config, batch: null }));
  }
  await Promise.all([...new Set(BM.cols.map((c) => c.config))].map((c) => bmReport(c, true)));
  bmDraw();
}
async function bmReport(cfg, again) {   // a design's report, loaded once (again: after a run)
  if (BM.reports[cfg] && !again) return BM.reports[cfg];
  const r = await act("bench_load", { config: cfg });
  BM.reports[cfg] = r && r.runs ? r.runs.flatMap(cdSplit) : [];
  const d = bmDesign(cfg); if (d && r && r.runs) d.runs = r.runs.length;
  return BM.reports[cfg];
}

function bmBatches(cfg) {   // a design's batches, newest first: {batch, label, time, commit, dirty, runs: {bench: run}}
  const by = new Map();
  for (const r of BM.reports[cfg] || []) {
    if (!by.has(r.batch)) by.set(r.batch, { batch: r.batch, label: r.label, time: r.time, commit: r.commit, dirty: r.dirty, runs: {} });
    const b = by.get(r.batch);
    b.runs[r.bench] = r; if (r.time > b.time) b.time = r.time; b.label = r.label || b.label;
  }
  return [...by.values()].sort((a, b) => (a.time < b.time ? 1 : -1));
}
const bmSameCond = (r) => /^(cd|sim)_/.test(r.bench) ? cdSameJob(r.job, CD.job) && cdSameRange(r) : bmIsFree(r.bench) || !BM.cond || JSON.stringify(Object.keys(BM.cond).sort().map((k) => [k, (r.conditions || {})[k]])) === JSON.stringify(Object.keys(BM.cond).sort().map((k) => [k, BM.cond[k]]));
function bmColumn(c) {   // a column: one batch of a design, or (batch null) the latest run of each test under the card's conditions
  const bs = bmBatches(c.config);
  if (c.batch) return bs.find((b) => b.batch === c.batch) || null;
  const runs = {};
  let last = null;
  for (const b of [...bs].reverse()) for (const [k, r] of Object.entries(b.runs)) if (bmSameCond(r)) { runs[k] = r; last = b; }
  return last ? { batch: null, label: "latest", time: last.time, commit: last.commit, dirty: last.dirty, runs } : null;
}

async function bmRun(list, cfg) {
  if (BM.busy || !list.length) return;
  cfg = cfg || BM.target;
  const batch = new Date().toISOString().replace(/[-:]/g, "").replace("T", "-").slice(0, 15), label = BM.label.trim();
  const t0 = performance.now();
  BM.busy = { list, i: 0, t0, cfg };
  const tick = setInterval(bmProgress, 500);
  let ok = 0;
  try {
    bmDraw();
    for (let i = 0; i < list.length; i++) {
      BM.busy.i = i; bmProgress();
      const r = await act("bench_run", { bench: list[i], config: cfg, batch, label, conditions: BM.cond, job: CD.job || undefined, sampling: CD.set || undefined });
      if (r && r.run) ok++; else break;
    }
  } finally {
    clearInterval(tick); BM.busy = null; if (ok === list.length) BM.label = "";   // (kept after a failure: the same name for the retry)
    await bmReport(cfg, true);
    if (!BM.cols.some((c) => c.config === cfg)) { BM.cols.push({ config: cfg, batch: null }); bmSaveCols(); }
    bmDraw();
    if (ok === list.length && CD.sims.includes(list.at(-1))) cdPlayTypical(cfg, list.at(-1));   // the simulated arm in the 3D view
    toast(ok === list.length ? "info" : "warn", `benchmark ${bmName(cfg)}: ${ok} of ${list.length} test${list.length > 1 ? "s" : ""} in ${((performance.now() - t0) / 1000).toFixed(0)} s, saved`);
  }
}
function bmProgress() {
  if (!BM.busy) return;
  const { list, i, t0, cfg } = BM.busy;
  const text = `${bmName(cfg)}: ${BM.benches[list[i]] || list[i]} (${i + 1} of ${list.length}) · ${((performance.now() - t0) / 1000).toFixed(0)} s`;
  document.querySelectorAll("#bm-body .bm-progress").forEach((el) => { el.textContent = text; });
}

// ---- drawing ----
// Draws the card anew without moving the page: what was clicked (or else the first part in view) stays where it is, keeps the keyboard focus, and opened details stay open.
function bmKeep(body, draw) {
  const pane = body.closest('[id^="tab-"]'), win = pane && pane.getBoundingClientRect(), seen = (e) => { const r = e.getBoundingClientRect(); return r.height > 0 && r.bottom > win.top && r.top < win.bottom; };
  const part = (e) => e.closest("[id]"), of = (e) => { const p = part(e.parentElement), same = [...p.querySelectorAll(e.tagName)]; return { id: e.id, part: p.id, tag: e.tagName, n: same.indexOf(e), text: e.textContent, like: same.filter((x) => x.textContent === e.textContent).length }; };
  const find = (k) => { if (k.id && document.getElementById(k.id)) return document.getElementById(k.id); const p = document.getElementById(k.part), all = p ? [...p.querySelectorAll(k.tag)] : [], like = all.filter((e) => e.textContent === k.text); return like.length < k.like ? null : like.includes(all[k.n]) ? all[k.n] : like[0] || null; };   // (fewer alike than before: this one is gone)
  const open = [...body.querySelectorAll("details")].map((e) => [of(e), e.open]);
  const on = body.contains(document.activeElement) ? document.activeElement : null, key = on && of(on);
  if (on) BM.last = key;                                                  // (a run or a replay disables or replaces its button: the place of the last click still counts)
  const was = on || (BM.last && find(BM.last)), home = was ? part(was) : BM.last ? document.getElementById(BM.last.part) : null;
  const marks = !pane || !pane.offsetParent ? [] : [was && seen(was) ? was : null, home && home !== body && seen(home) ? home : null, ...[...body.querySelectorAll("[id]")].filter((e) => seen(e) && e.getBoundingClientRect().top >= win.top), ...[...body.querySelectorAll("[id]")].filter(seen)].filter(Boolean).slice(0, 8).map((e) => [of(e), e.getBoundingClientRect().top]);
  const at = pane && pane.scrollTop;
  draw();
  for (const [k, shown] of open) { const p = document.getElementById(k.part), e = k.id ? document.getElementById(k.id) : p && [...p.querySelectorAll("details")][k.n]; if (e) e.open = shown; }
  if (typeof cdReserve === "function") cdReserve(body);
  if (pane && marks.length) {
    pane.scrollTop = at;
    for (const [k, top] of marks) { const e = find(k); if (e && e.getBoundingClientRect().height) { pane.scrollTop += e.getBoundingClientRect().top - top; break; } }
  }
  const e = key && find(key); if (e && e !== document.activeElement) e.focus({ preventScroll: true });
}

function bmDraw() {
  const body = $("#bm-body"); if (!body) return;
  bmKeep(body, () => body.replaceChildren(bmRunPanel(), bmComparePanel(), cdPanel(),
    h("div", { class: "hint" }, "Each test runs in a fresh MuJoCo simulator of the design's config as saved, with fixed seeds: the same config gives the same numbers. ",
      "Every design runs under the same conditions (above): what a real arm has and the simulator leaves out. ",
      "Without them a design whose drives have no friction comes back to within a nanometre. Reports: ",
      h("span", { class: "mono" }, BM.folder || "reports/benchmark/"), ".")));
  bmProgress();
}

const bmDesignPick = (id) => h("select", { id, disabled: !!BM.busy, title: "the design to run: a robot config of the workspace",
  onchange: async (e) => { BM.target = e.target.value; await bmReport(BM.target); bmDraw(); } },
  ...BM.designs.map((d) => h("option", { value: d.config, selected: d.config === BM.target }, `${d.name}${d.current ? " (shown)" : ""}${d.runs ? ` · ${d.runs} runs` : ""}`)));

function bmRunPanel() {
  const busy = !!BM.busy, names = bmTests(), tgt = BM.target;
  const last = tgt ? bmColumn({ config: tgt, batch: null }) : null;
  const design = bmDesignPick("bm-design");
  const tests = h("div", { class: "bm-list" }, ...names.map((b) => {
    const on = BM.pick.includes(b), r = last && last.runs[b];
    return h("div", { class: "bm-row" },
      h("input", { type: "checkbox", checked: on, title: "in Run selected", onchange: (e) => { BM.pick = e.target.checked ? [...new Set([...BM.pick, b])] : BM.pick.filter((x) => x !== b); localStorage.setItem("ws.bm.pick", JSON.stringify(BM.pick)); bmDraw(); } }),
      h("span", { class: "bm-name" }, BM.benches[b]),
      h("span", { class: "hint" }, r ? `last ${r.seconds.toFixed(0)} s` : "not run"),
      h("button", { class: "btn small", disabled: busy, title: `run this test on ${bmName(tgt)} now`, onclick: () => bmRun([b]) }, "▶"));
  }));
  const sel = names.filter((b) => BM.pick.includes(b));
  return h("div", { class: "bm-run" },
    h("div", { class: "bm-bar" }, h("b", {}, "1 · Run"), h("span", { class: "hint" }, "on the design"), design),
    tests, bmCondPanel(busy),
    h("div", { class: "bm-bar" },
      h("button", { id: "bm-sel", class: "btn primary", disabled: busy || !sel.length, onclick: () => bmRun(sel) }, busy ? "Running…" : `▶ Run selected (${sel.length})`),
      h("button", { id: "bm-all", class: "btn", disabled: busy, title: "every test of this list (the co-design metrics have their own buttons, part 3)", onclick: () => bmRun(names) }, "Run all"),
      h("input", { id: "bm-label", class: "bm-label", placeholder: "name this run (optional): e.g. kd 0.8", disabled: busy, value: BM.label,
        oninput: (e) => { BM.label = e.target.value; } })),
    h("div", { id: "bm-progress", class: "hint bm-progress" }));
}

// the conditions every test runs under: what a real arm has and the simulator leaves out (robotnode/benchmark.py: CONDITIONS)
const BM_COND = [
  ["payload_kg", "unknown tool mass", "kg", 0.05, "a mass on the tool the controller's model does not know: its feed-forward is off by that much"],
  ["delay", "sensor delay", "ms", 0.25, "how old the joint reading is when the controller gets it, on top of the 250 Hz state rate's own 0-4 ms: the bus (presets below)", 1e3],
  ["noise", "angle noise", "mrad", 0.05, "the joint angle's noise (one standard deviation)", 1e3],
  ["noise_dq", "speed noise", "rad/s", 0.005, "the joint speed's noise (one standard deviation)"],
  ["encoder_bits", "encoder", "bits", 1, "counts a turn, 2^bits: the angle read is rounded to 2π / 2^bits; 0: exact"]];
function bmCondPanel(busy) {
  if (!BM.cond) return null;
  const same = BM.condDefault && BM_COND.every(([k]) => BM.cond[k] === BM.condDefault[k]);
  return h("details", { class: "bm-cond", open: !same },
    h("summary", {}, "Conditions ", h("span", { class: "hint" }, bmCondText(BM.cond), same ? " (the default)" : " (changed: these runs compare only with runs under the same)")),
    h("div", { class: "bm-cond-grid" }, ...BM_COND.map(([k, label, unit, step, tip, scale = 1]) => h("label", { title: tip }, label,
      h("input", { type: "number", step, min: 0, value: +(BM.cond[k] * scale).toPrecision(6), disabled: busy,
        onchange: (e) => { const v = Number(e.target.value) / scale, [lo, hi] = BM.limits[k] || [0, Infinity];
          if (!Number.isFinite(v) || v < lo || v > hi) { toast("warn", `${label}: ${lo * scale} to ${hi * scale} ${unit}`); e.target.value = +(BM.cond[k] * scale).toPrecision(6); return; }
          BM.cond[k] = k === "encoder_bits" ? Math.round(v) : v; localStorage.setItem("ws.bm.cond", JSON.stringify(BM.cond)); bmDraw(); } }),
      h("span", { class: "hint" }, unit)))),
    h("div", { class: "bm-bar" }, h("button", { class: "btn small ghost", disabled: busy || same, onclick: () => { BM.cond = { ...BM.condDefault }; localStorage.removeItem("ws.bm.cond"); bmDraw(); } }, "the default"),
      h("button", { class: "btn small ghost", disabled: busy, title: "the ideal simulator: no unknown mass, exact readings at once (no real arm is like this)", onclick: () => { BM.cond = { payload_kg: 0, delay: 0, noise: 0, noise_dq: 0, encoder_bits: 0 }; localStorage.setItem("ws.bm.cond", JSON.stringify(BM.cond)); bmDraw(); } }, "ideal (none)"),
      h("span", { class: "hint" }, "The same for every design. The controller reads late, noisy, rounded angles; the results are measured on the true ones.")),
    h("div", { class: "bm-bar" }, h("span", { class: "hint" }, "delay of the bus:"),
      ...BM_BUS.map(([lab, ms, why]) => h("button", { class: "btn small" + (Math.abs(BM.cond.delay * 1e3 - ms) < 1e-9 ? " primary" : ""), disabled: busy, title: why,
        onclick: () => { BM.cond.delay = ms / 1e3; localStorage.setItem("ws.bm.cond", JSON.stringify(BM.cond)); bmDraw(); } }, lab))));
}
// the bus between the controller and the drives: how old a reading is when it arrives (estimates, on top of the state rate's sampling)
const BM_BUS = [
  ["EtherCAT 0.5 ms", 0.5, "a 1 kHz EtherCAT cycle: the reading taken in one cycle, used in the next (0.25-0.5 ms at 2-4 kHz)"],
  ["CAN 1 ms", 1, "six drives on one CAN bus at 1 Mbit/s with MIT frames: ~0.26 ms a drive for a command and its reply (~1.6 ms for six), the replies about half of that old on average, plus a USB-CAN adapter's 0.2-1 ms"],
  ["CAN, two buses 0.5 ms", 0.5, "the six drives split over two CAN buses (three each): half the bus time"],
  ["CAN busy 3 ms", 3, "a slow adapter or a busy bus (other traffic, retries): the upper end seen on USB-CAN adapters"]];
function bmCondText(k) {
  if (!k || !Object.keys(k).length) return "none (an older run)";
  const p = [];
  if (k.payload_kg) p.push(`${k.payload_kg} kg unknown at the tool`);
  if (k.delay) p.push(`${+(k.delay * 1e3).toPrecision(3)} ms late`);
  if (k.noise) p.push(`${+(k.noise * 1e3).toPrecision(3)} mrad noise`);
  if (k.noise_dq) p.push(`${k.noise_dq} rad/s speed noise`);
  if (k.encoder_bits) p.push(`${k.encoder_bits}-bit encoders`);
  return p.length ? p.join(", ") : "ideal (none)";
}

const bmFmt = (v) => (v == null ? "–" : Math.abs(v) >= 100 ? v.toFixed(0) : Math.abs(v) >= 10 ? v.toFixed(1) : Math.abs(v) >= 1 ? v.toFixed(2) : v.toFixed(3));
const bmNear = (a, b) => Math.abs(a - b) <= Math.max(0.02 * Math.max(Math.abs(a), Math.abs(b)), 1e-9);   // within 2 %: a tie

const bmWhat = (bench, k) => (k.startsWith("imp_") ? "impedance (compliance: hand guiding, force control)" : BM.benches[bench] ? BM.benches[bench].split(":")[0] : bench);

function bmScore(cols) {   // per metric with a better direction: the best column(s); per column the wins, the mean rank, the metrics it lacks
  const rows = [], score = cols.map(() => ({ wins: 0, ranks: [], missing: 0 }));
  for (const bench of Object.keys(BM.benches)) {
    const apart = /^(cd|sim)_/.test(bench) && cdMixedJobs(cols, bench);   // other jobs, other questions: no best
    const keys = [...new Set(cols.flatMap((c) => (c.col && c.col.runs[bench] ? Object.keys(c.col.runs[bench].metrics) : [])))];
    for (const k of keys) {
      const ms = cols.map((c) => (c.col && c.col.runs[bench] ? c.col.runs[bench].metrics[k] : null));
      const m = ms.find(Boolean), vals = ms.map((x) => (x ? x.value : null));
      const tie = (a, b) => bmNear(a, b) || Math.abs(a - b) <= Math.hypot(...ms.map((x) => (x && x.pm && (x.value === a || x.value === b) ? x.pm : 0)));
      let best = [];
      const have = vals.map((v, i) => [v, i]).filter(([v]) => v != null);
      if (m.better && have.length >= 2 && !apart) {
        const sgn = m.better === "lower" ? 1 : -1, top = [...have].sort((a, b) => sgn * (a[0] - b[0]))[0][0];
        best = have.filter(([v]) => tie(v, top)).map(([, i]) => i);
        if (best.length < have.length) best.forEach((i) => score[i].wins++);
        have.forEach(([v, i]) => score[i].ranks.push(1 + have.filter(([w]) => sgn * (w - v) < 0 && !tie(w, v)).length));
      }
      if (m.better && have.length) cols.forEach((c, i) => { if (c.col && vals[i] == null) { score[i].missing++; (score[i].lack = score[i].lack || new Set()).add(bmWhat(bench, k)); } });
      rows.push({ bench, k, m, vals, best, pms: ms.map((x) => (x && x.pm) || null) });
    }
  }
  score.forEach((s) => { s.mean = s.ranks.length ? s.ranks.reduce((a, b) => a + b, 0) / s.ranks.length : null; });
  return { rows, score };
}

function bmComparePanel() {
  const cols = BM.cols.map((c, i) => ({ ...c, col: bmColumn(c), ink: BM_PAL[i % BM_PAL.length] }));
  const adder = h("select", { id: "bm-add", title: "add a design's report (its latest runs, or one batch) as a column",
    onchange: async (e) => { const v = e.target.value; if (!v) return; const [cfg, batch] = JSON.parse(v); await bmReport(cfg); BM.cols.push({ config: cfg, batch }); bmSaveCols(); bmDraw(); } },
    h("option", { value: "" }, "+ load a design's report…"),
    ...BM.designs.map((d) => h("optgroup", { label: `${d.name}${d.runs ? "" : " (no runs yet)"}` },
      h("option", { value: JSON.stringify([d.config, null]), disabled: !d.runs }, `${d.name}: latest of each test`),
      ...bmBatches(d.config).map((b) => h("option", { value: JSON.stringify([d.config, b.batch]) }, `${d.name}: ${b.label || b.time.replace("T", " ").slice(0, 16)} (${Object.keys(b.runs).length} tests)`)))));
  adder.addEventListener("focus", async () => {   // the batches of designs not loaded yet, for the menu
    const miss = BM.designs.filter((d) => d.runs && !BM.reports[d.config]);
    if (miss.length) { await Promise.all(miss.map((d) => bmReport(d.config))); bmDraw(); }
  }, { once: true });
  const head = h("div", { class: "bm-bar" }, h("b", {}, "2 · Compare designs"), adder,
    cols.length ? h("button", { class: "btn small ghost", title: "take every column away (the reports stay)", onclick: () => { BM.cols = []; bmSaveCols(); bmDraw(); } }, "clear") : null);
  if (!cols.length) return h("div", { class: "bm-cmp" }, head, h("div", { class: "hint" }, "No reports loaded: run the tests on a design, then load the reports of the others."));
  const { rows, score } = bmScore(cols);
  const order = cols.map((c, i) => i).filter((i) => cols[i].col && score[i].mean != null).sort((a, b) => score[a].mean - score[b].mean || score[b].wins - score[a].wins);
  const head2 = (c, i) => h("th", { class: "bm-col" },
    h("div", { class: "bm-cname", style: `color:${c.ink}` }, "● ", bmName(c.config), bmWarn(c) ? h("span", { class: "bm-warn", title: bmWarn(c) }, " ⚠") : null),
    h("div", { class: c.batch ? "bm-lab" : "", title: c.batch ? "click to rename this batch" : "the latest run of each test", onclick: async () => {
      if (!c.batch) return; const v = prompt("name this run", (c.col && c.col.label) || ""); if (v === null) return;
      await act("bench_label", { config: c.config, batch: c.batch, label: v }); await bmReport(c.config, true); bmDraw(); } },
      c.col ? (c.batch ? c.col.label || c.col.time.replace("T", " ").slice(5, 16) : "latest") : "no runs under these conditions"),
    bmGeo(c) ? h("div", { class: "hint", title: "measured with the design's own geometry errors (its actuator's backlash, microstep_error)" }, bmGeo(c)) : null,
    bmMixed(c) ? h("div", { class: "bm-warn", title: `the design's settings changed between these tests (${bmMixed(c).join(", ")}): run all the tests again for one consistent column` }, "⚠ mixed settings") : null,
    h("div", { class: "hint" }, c.col ? `${c.col.commit || "?"}${c.col.dirty ? "*" : ""} ` : "",
      h("button", { class: "bm-x", title: "take this column away (the report stays)", onclick: () => { BM.cols.splice(i, 1); bmSaveCols(); bmDraw(); } }, "✕"),
      c.batch ? h("button", { class: "bm-x", title: "delete this batch from the design's report", onclick: async () => {
        if (!confirm(`delete the run ${(c.col && c.col.label) || c.batch} of ${bmName(c.config)} from its report?`)) return;
        await act("bench_delete", { config: c.config, batch: c.batch }); BM.cols.splice(i, 1); bmSaveCols();
        await bmReport(c.config, true); bmDraw(); } }, "🗑") : null));
  const rankRow = h("tr", { class: "bm-rank" }, h("td", { title: "over the metrics that say which way is better: rank 1 + how many columns beat it by more than 2 %, averaged; wins: the metrics it is best on" }, "mean rank (1 is best) · wins"),
    ...cols.map((c, i) => h("td", { class: "num" + (order[0] === i && order.length > 1 ? " best" : "") }, score[i].mean == null ? "–" : `${score[i].mean.toFixed(2)} · ${score[i].wins}`)));
  const out = [rankRow];
  let group = null;
  for (const r of rows) {
    if (r.bench !== group) { group = r.bench; out.push(h("tr", { class: "bm-group" }, h("td", { colspan: cols.length + 1 }, BM.benches[r.bench], bmRefused(cols, r.bench)))); }
    const tied = r.best.length === r.vals.filter((v) => v != null).length;
    out.push(h("tr", {}, h("td", { class: "bm-k", title: r.m.better ? `${r.m.better} is better` : "for reference: neither way is better" }, r.m.label, r.m.unit ? h("span", { class: "hint" }, ` ${r.m.unit}`) : null, r.m.better ? null : h("span", { class: "hint" }, " (ref.)")),
      ...r.vals.map((v, i) => h("td", { class: "num" + (r.best.includes(i) && !tied ? " best" : ""), title: r.pms[i] ? `± ${bmFmt(r.pms[i])}: what other sampled poses would change (one standard deviation)` : null }, bmFmt(v)))));
  }
  return h("div", { class: "bm-cmp" }, head, bmVerdict(cols, score, order, rows),
    h("div", { class: "bm-scroll" }, h("table", { class: "t bm-t" }, h("thead", {}, h("tr", {}, h("th", {}, "metric"), ...cols.map(head2))), h("tbody", {}, ...out))),
    bmFingerprint(cols),
    h("div", { class: "bm-bar" }, h("button", { class: "btn small ghost", title: "the columns shown, as CSV", onclick: () => bmCsv(cols, rows) }, "CSV"),
      h("span", { class: "hint" }, "bold: the best of the row (ties within 2 %, or within what the sampled poses leave open, share it). A column is a design's report: the latest run of each test, or one batch.")));
}

const bmFp = (c) => (c.col ? (Object.values(c.col.runs)[0] || {}).fingerprint || {} : {});
const bmWarn = (c) => (c.col ? [...new Set(Object.values(c.col.runs).flatMap((r) => r.warnings || []))].join("; ") : "");
const bmGeo = (c) => (c.col ? [...new Set(Object.values(c.col.runs).map((r) => r.geometry).filter(Boolean))].join("; ") : "");
function bmMixed(c) {   // the settings that changed between the tests of one column (an edited design, only some tests run again); null: none
  const fps = c.col ? Object.values(c.col.runs).map((r) => r.fingerprint || {}) : [];
  const keys = [...new Set(fps.flatMap((f) => Object.keys(f)))].filter((k) => new Set(fps.map((f) => JSON.stringify(f[k]))).size > 1);
  return keys.length ? keys : null;
}
// like for like: the same arm model, the same tool point, and the drives modelled alike (ideal or with friction and inertia)
const bmCond = (c) => { const r = c.col && Object.values(c.col.runs).find((x) => !bmIsFree(x.bench)); const k = r && r.conditions;
  return bmCondText(k); };
const bmKind = (c) => `${bmFp(c)["robot.urdf"] || "?"} · tool ${bmFp(c)["robot.tip"] || "?"} · ${bmWarn(c) ? "ideal drives" : "modelled drives"} · ${bmCond(c)}`;

function bmRefused(cols, bench) {   // the modes a design's drives refused (a PD drive: no impedance), as a note on the group's row
  const notes = cols.filter((c) => c.col && c.col.runs[bench] && c.col.runs[bench].refused && Object.keys(c.col.runs[bench].refused).length)
    .map((c) => `${bmName(c.config)}: no ${Object.keys(c.col.runs[bench].refused).join(", ")} (its drives refuse it)`);
  return notes.length ? h("span", { class: "hint" }, " · " + notes.join("; ")) : null;
}

function bmVerdict(cols, score, order, rows) {
  if (order.length < 2) return h("div", { class: "hint", style: "margin:4px 0" }, "Load a second design's report to compare (the menu above), or run the tests on another design.");
  // the inverse kinematics and the design tests run under no conditions and say nothing of the control: no best from them alone
  const ran = order.filter((i) => Object.keys(cols[i].col.runs).some((b) => !bmIsFree(b)));
  if (ran.length < 2) return h("div", { class: "bm-verdict warn" }, h("b", {}, "No best yet: "),
    `${ran.length ? `only ${bmName(cols[ran[0]].config)} has` : "no design here has"} a control test run under these conditions (${bmCondText(BM.cond)}). Run the tests on the designs under them, or set the conditions back to those of the saved runs.`);
  const kinds = [...new Set(order.map((i) => bmKind(cols[i])))];
  if (kinds.length > 1) {   // not like for like: a best per group, and why they are apart
    return h("div", { class: "bm-verdict warn" },
      h("div", {}, h("b", {}, "Not like for like: "), "the columns differ in the arm model, the tool point or how the drives are modelled, so one ranking over all of them would compare the models, not the designs. The best within each group:"),
      ...kinds.map((k) => {
        const g = order.filter((i) => bmKind(cols[i]) === k);
        if (g.length < 2) return h("div", { class: "bm-wins" }, h("span", { class: "hint" }, k + ": "), h("span", { style: `color:${cols[g[0]].ink}` }, "● ", bmName(cols[g[0]].config)), h("span", { class: "hint" }, " alone: nothing like it to compare with"));
        const sc = bmScore(g.map((i) => cols[i])).score, o = g.map((_, j) => j).sort((a, b) => sc[a].mean - sc[b].mean || sc[b].wins - sc[a].wins), b = g[o[0]];
        return h("div", { class: "bm-wins" }, h("span", { class: "hint" }, k + ": "),
          h("b", { style: `color:${cols[b].ink}` }, "● ", bmName(cols[b].config)), ` best of ${g.length} (mean rank ${sc[o[0]].mean.toFixed(2)} among them, best on ${sc[o[0]].wins} metrics) `,
          h("button", { class: "btn small", onclick: () => { BM.cols = g.map((i) => ({ config: cols[i].config, batch: cols[i].batch })); bmSaveCols(); bmDraw(); } }, "compare these only"));
      }));
  }
  const best = order[0], c = cols[best];
  const wins = Object.keys(BM.benches).map((bench) => {
    const rs = rows.filter((r) => r.bench === bench && r.m.better && r.best.length && r.best.length < r.vals.filter((v) => v != null).length);
    if (!rs.length) return null;
    const n = cols.map((_, i) => rs.filter((r) => r.best.includes(i)).length), top = Math.max(...n);
    return { bench, who: n.map((x, i) => (x === top ? i : -1)).filter((i) => i >= 0) };
  }).filter(Boolean);
  const lacks = score[best].missing ? ` It has no result on ${score[best].missing} metric${score[best].missing > 1 ? "s" : ""} the others have, which count neither for nor against it: ${[...score[best].lack].join(", ")}.` : "";
  const only = score[best].lack ? [...score[best].lack].map((w) => {
    const who = cols.filter((c2, i) => i !== best && c2.col && !(score[i].lack && score[i].lack.has(w)));
    return who.length ? h("div", { class: "bm-only" }, "⚠ If you need ", h("b", {}, w), ": only ", ...who.map((c2, k) => h("span", { style: `color:${c2.ink}` }, (k ? ", " : "") + bmName(c2.config))), ` can do it; ${bmName(c.config)} cannot.`) : null;
  }) : [];
  return h("div", { class: "bm-verdict" },
    h("div", {}, h("b", {}, "Best over all: "), h("span", { style: `color:${c.ink}` }, "● ", bmName(c.config), c.batch ? ` (${c.col.label || c.batch})` : ""),
      ` — mean rank ${score[best].mean.toFixed(2)}, best on ${score[best].wins} metric${score[best].wins === 1 ? "" : "s"}.${lacks}`),
    ...only,
    h("div", { class: "bm-wins" }, h("span", { class: "hint" }, "most wins per test: "), ...wins.map((w) => h("span", { class: "bm-fpk" }, h("span", { class: "hint" }, BM.benches[w.bench].split(":")[0] + " "),
      ...w.who.map((i, k) => h("span", { style: `color:${cols[i].ink}` }, (k ? ", " : "") + bmName(cols[i].config)))))));
}

function bmFingerprint(cols) {   // the settings that differ between the columns: the reason a number differs
  const live = cols.filter((c) => c.col);
  if (live.length < 2) return null;
  const fps = live.map((c) => (Object.values(c.col.runs)[0] || {}).fingerprint || {});
  const keys = [...new Set(fps.flatMap((f) => Object.keys(f)))].filter((k) => new Set(fps.map((f) => JSON.stringify(f[k]))).size > 1);
  if (!keys.length) return h("div", { class: "hint" }, "The drives and controller settings are the same in every column.");
  const short = (v) => { const s = JSON.stringify(v); return s === undefined ? "–" : s.length > 44 ? s.slice(0, 42) + "…" : s; };
  return h("details", { class: "bm-fp" }, h("summary", {}, `What differs between them: ${keys.length} setting${keys.length > 1 ? "s" : ""}`),
    h("div", { class: "bm-scroll" }, h("table", { class: "t compact" }, h("tr", {}, h("th", {}, "setting"), ...live.map((c) => h("th", { style: `color:${c.ink}` }, bmName(c.config)))),
      ...keys.map((k) => h("tr", {}, h("td", { class: "mono" }, k), ...fps.map((f) => h("td", { class: "mono", title: JSON.stringify(f[k]) }, short(f[k]))))))));
}

function bmCsv(cols, rows) {
  const lines = [["bench", "metric", "unit", "better", ...cols.map((c) => `${bmName(c.config)} ${c.batch || "latest"}`)].join(",")];
  for (const r of rows) lines.push([r.bench, r.k, r.m.unit, r.m.better || "", ...r.vals.map((v) => (v == null ? "" : v))].join(","));
  const a = h("a", { href: URL.createObjectURL(new Blob([lines.join("\n")], { type: "text/csv" })), download: "benchmark_designs.csv" });
  document.body.append(a); a.click(); a.remove();
}

document.addEventListener("DOMContentLoaded", () => {
  setInterval(() => {   // the robot chosen, the Control tab shown: the designs and reports (again when the robot changes)
    const name = typeof mnRobotName === "function" ? mnRobotName() : null;
    if (name && name !== BM.seen && S.tab === "control") { BM.seen = name; bmLoad(); }
  }, 1000);
});
