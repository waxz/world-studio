// The co-design metrics in the Benchmark card (robotnode/codesign.py): a module each for load, stop, highest speed, touch and price (the benches cd_*).
// A module has its own run button, result against a reference design, map and equations; it depends only on the values of the job it uses.
const CD = { job: JSON.parse(localStorage.getItem("ws.cd.job") || "null"), jobDefault: null, limits: {}, mods: {}, sims: [], set: JSON.parse(localStorage.getItem("ws.cd.set") || "null"), setDefault: null, setLimits: {}, colour: localStorage.getItem("ws.cd.colours") || "job", curve: "typical", feel: "force", which: "easy", push: {}, load: {}, asked: {}, live: null, plots: new Map(), gen: 0, movie: null, shut: new Set(JSON.parse(localStorage.getItem("ws.cd.shut") || "[]")), ref: localStorage.getItem("ws.cd.ref") || "" };
const CD_JOB = [
  ["zone_min", "work zone from", "m", 0.05, "the tool's distance from the base axis: the zone's inner edge"],
  ["zone_max", "work zone to", "m", 0.05, "the zone's outer edge; the load must also hold in its outer 0.1 m"],
  ["load", "workpiece", "kg", 0.5, "limit: the arm moves it in 90 % of the zone's poses; also the load of the stop"],
  ["press", "press force", "N", 5, "limit: up, out and sideways, in 90 % of the zone's poses"],
  ["reach", "reach", "m", 0.05, "limit: the arm stretched out level"],
  ["speed", "tool speed", "m/s", 0.25, "the speed of the tool when the stop signal comes"],
  ["stop_within", "stop within", "mm", 10, "for the highest speed: the way the tool may still move after the signal", 1e3]];
// the maps' colours. job: orange where the arm misses what the job needs, green to blue where it meets it; the others light to dark, the darker the more (kg, mm; m/s: the slower)
const CD_COLOURS = {
  job: ["Blue: good for the job, orange: not"],
  viridis: ["Yellow to violet, by value", ["#f7e425", "#6ccd5a", "#21918c", "#3b528b", "#440154"]],
  red: ["Red, as in the slides", ["#F3C9CC", "#DD7F87", "#B01E2D", "#6E0F19"]] };
const CD_GOOD = ["#b9e4b4", "#4dbbc9", "#2577b8", "#23307f"], CD_BAD = ["#fdc06a", "#e8630a", "#8f1d14"];   // from the job's limit outwards
const CD_LINES = ["#8b93a0", "#2577b8", "#e8630a"];   // empty, half the workpiece, the workpiece
const CD_MAPS = {   // steps: the limits between the colours in the slides
  cd_load: { keys: ["load_kg"], over: (c) => cdTryAt(c, "load"), click: (c, r, k, title, [i, j]) => cdSquare(c, r, k, "load", i, j), name: "Load it can move", unit: "kg", steps: [2, 3, 4], need: (j) => j.load, words: (v) => [`too weak for your ${v} kg:`, `strong enough for your ${v} kg:`] },
  cd_stop: { keys: ["stop_mm_0", "stop_mm_1", "stop_mm"], name: "Stop distance", unit: "mm", steps: [30, 50, 100], less: true, need: (j) => 1000 * j.stop_within, words: (v) => [`stops too late for your ${v} mm:`, `stops within your ${v} mm:`], titles: (r) => (r.stops || [{ load: r.job.load }]).map((x) => cdLoadText(x.load)) },
  cd_speed: { keys: ["top_speed_0", "top_speed"], name: "Highest speed that still stops in time", unit: "m/s", steps: [0.5, 0.75, 1], slow: true, need: (j) => j.speed, words: (v) => [`slower than your ${v} m/s:`, `your ${v} m/s or faster:`], titles: (r) => (r.job.load > 0 ? ["empty hand", cdLoadText(r.job.load)] : ["empty hand"]) } };
const cdLoadText = (m) => (m > 0 ? `${+m.toPrecision(3)} kg` : "empty hand");
const CD_RANGE = [["r_min", "r_max", "distance", "m", 0.05, "the tool's distance from the base axis"], ["z_min", "z_max", "height", "m", 0.05, "the tool's height above the base"], ["tilt_min", "tilt_max", "tool tilt", "°", 15, "the tool's direction: 0° points straight down, 90° level, 180° straight up"]];
const CD_DENSITY = [1500, 3000, 6000, 12000, 24000], CD_GRID = [0, 0.1, 0.05, 0.03, 0.02, 0.01], CD_SIMN = [12, 30, 60, 200, 500, 1000, 2000];
function cdShade(x) {   // 0 to 1 on the chosen colours
  const c = (CD_COLOURS[CD.colour] || [])[1] || CD_COLOURS.viridis[1], f = Math.max(0, Math.min(1, x)) * (c.length - 1), i = Math.min(c.length - 2, Math.floor(f));
  const rgb = (s) => [1, 3, 5].map((k) => parseInt(s.slice(k, k + 2), 16)), a = rgb(c[i]), b = rgb(c[i + 1]);
  return `rgb(${a.map((v, k) => Math.round(v + (f - i) * (b[k] - v))).join(",")})`;
}
function cdNice(values, n) {   // up to n - 1 round limits that part the values into about equal shares: every colour is used
  const v = [...values].sort((a, b) => a - b); if (v.length < 2) return [];
  const at = (p) => v[Math.round(p * (v.length - 1))], raw = (at(0.9) - at(0.1)) / (3 * n); if (!(raw > 0)) return [];
  const p = 10 ** Math.floor(Math.log10(raw)), step = [1, 2, 5, 10].map((k) => k * p).find((s) => s >= raw * 0.99);
  return [...new Set(Array.from({ length: n - 1 }, (_, i) => +(Math.round(at((i + 1) / n) / step) * step).toPrecision(6)))].filter((s) => s > v[0] && s < v.at(-1));
}
function cdEven(values, n) {   // up to n - 1 round limits with the same distance between them, over the middle 8 tenths of the values
  const v = [...values].sort((a, b) => a - b); if (v.length < 2) return [];
  const at = (p) => v[Math.round(p * (v.length - 1))], lo = at(0.1), hi = at(0.9), raw = (hi - lo) / (n - 1); if (!(raw > 0)) return [];
  const p = 10 ** Math.floor(Math.log10(raw)), step = [1, 2, 5, 10].map((k) => k * p).find((s) => s >= raw * 0.99), a = Math.ceil(lo / step - 1e-9);
  return Array.from({ length: n - 1 }, (_, i) => +((a + i) * step).toPrecision(6)).filter((s) => s > v[0] && s <= hi + step / 2 && s < v.at(-1));
}
function cdScheme(m, all, job) {   // the limits between the colours, a colour for each step (from the lowest value up), and which steps are good for the job
  const v = all.filter((x) => x != null && x >= 0), need = CD.colour === "job" && m.need ? +m.need(job).toPrecision(6) : null;
  if (!(need > 0)) { const steps = m.even ? cdEven(v, 6) : CD.colour === "red" ? m.steps : cdNice(v, 5), n = steps.length; return { steps, inks: Array.from({ length: n + 1 }, (_, i) => cdShade(n ? (m.slow ? n - i : i) / n : 0.5)), need: null }; }
  const low = cdNice(v.filter((x) => x < need), m.less ? 4 : 3).filter((s) => s < need), high = cdNice(v.filter((x) => x >= need), m.less ? 3 : 4).filter((s) => s > need);
  const [down, up] = m.less ? [CD_GOOD, CD_BAD] : [CD_BAD, CD_GOOD], pick = (c, n) => Array.from({ length: n }, (_, i) => c[n < 2 ? 1 : Math.round((i * (c.length - 1)) / (n - 1))]);
  return { steps: [...low, need, ...high], inks: [...pick(down, low.length + 1).reverse(), ...pick(up, high.length + 1)], need, below: low.length + 1 };
}
const CD_GOALS = [["cd_load", "load_kg"], ["cd_stop", "stop_load_mm"], ["cd_price", "price_usd"]];

const cdSameJob = (a, b) => !b || Object.keys(a || {}).every((k) => a[k] === b[k]);   // a: a run's job, only the values its module uses
const cdRun = (c, bench) => (c.col && c.col.runs[bench]) || null;
const cdMixedJobs = (cols, bench) => { const js = cols.map((c) => cdRun(c, bench)).filter(Boolean).map((r) => r.job); return js.some((j) => !cdSameJob(j, js[0])) || new Set(cols.map((c) => cdRun(c, bench)).filter(Boolean).map((r) => cdRangeKey(r.range))).size > 1; };
// the tool poses a run looked at: only what is narrower than all of them, in one order
const cdRangeKey = (s) => JSON.stringify(CD_RANGE.flatMap(([a, b]) => [a, b]).filter((k) => s && typeof s[k] === "number" && CD.setDefault && s[k] !== CD.setDefault[k]).map((k) => [k, s[k]]));
const cdSameRange = (r) => r.bench === "cd_price" || cdRangeKey(r.range) === cdRangeKey(CD.set);
function cdRangeText(s) {   // "" for every pose
  return CD_RANGE.map(([a, b, name, u]) => { const at = (k) => (s && typeof s[k] === "number" && s[k] !== CD.setDefault[k] ? s[k] : null), lo = at(a), hi = at(b); return lo == null && hi == null ? null : `${name} ${hi == null ? `over ${lo}` : lo == null ? `up to ${hi}` : `${lo} to ${hi}`}${u === "°" ? u : ` ${u}`}`; }).filter(Boolean).join(", ");
}
function cdSplit(r) {   // a run of all the metrics at once (before they were modules) as a run of each module
  if (r.bench !== "codesign") return [r];
  const some = (o, ks) => Object.fromEntries(Object.entries(o || {}).filter(([k]) => ks.includes(k)));
  return Object.entries(CD.mods).map(([b, m]) => ({ ...r, bench: b, metrics: some(r.metrics, m.metrics), job: some(r.job, m.job), checks: some(r.checks, m.metrics),
    notes: (r.notes || []).filter((t) => (b === "cd_price" ? /price/ : b === "cd_touch" ? /smallest force/ : /torque|inertia/).test(t)) }));
}
const cdSave = () => { localStorage.setItem("ws.cd.job", JSON.stringify(CD.job)); bmDraw(); };

function cdSetup(r) {   // bench_list's defaults; a saved job from an older version gets the new keys
  if (!CD.mods.cd_load && (r.sims || []).length) act("bench_ghost", {});   // a replay left over from before the page was loaded again
  CD.jobDefault = r.job || null; CD.limits = r.job_limits || {}; CD.mods = r.modules || {}; CD.sims = r.sims || []; CD.setDefault = r.sampling || null; CD.setLimits = r.sampling_limits || {};
  if (CD.setDefault) CD.set = Object.fromEntries(Object.entries(CD.setDefault).map(([k, v]) => { const x = CD.set && CD.set[k], [lo, hi] = CD.setLimits[k] || [-Infinity, Infinity]; return [k, typeof x === "number" && x >= lo && x <= hi ? x : v]; }));
  if (CD.jobDefault) CD.job = Object.fromEntries(Object.entries(CD.jobDefault).map(([k, v]) => [k, CD.job && typeof CD.job[k] === typeof v ? CD.job[k] : v]));
}
function cdSetPanel(busy) {   // how many poses, how fine a map, which colours
  if (!CD.set) return null;
  const opt = (k, list, say) => h("select", { id: `cd-set-${k}`, disabled: busy, onchange: (e) => { CD.set = { ...CD.set, [k]: +e.target.value }; localStorage.setItem("ws.cd.set", JSON.stringify(CD.set)); bmDraw(); } },
    ...[...new Set([...list, CD.set[k]])].sort((a, b) => a - b).map((v) => h("option", { value: v, selected: v === CD.set[k] }, say(v))));
  const put = (n) => { CD.set = n; localStorage.setItem("ws.cd.set", JSON.stringify(CD.set)); bmDraw(); };
  const end = (k, other, up, name, u, step) => h("input", { type: "number", id: `cd-set-${k}`, step, disabled: busy, placeholder: up ? "all" : "0", "aria-label": `${name} ${up ? "to" : "from"}`, value: CD.set[k] === CD.setDefault[k] ? "" : CD.set[k],
    onchange: (e) => { const v = e.target.value === "" ? CD.setDefault[k] : Number(e.target.value), [lo, hi] = CD.setLimits[k], gap = u === "°" ? 10 : 0.05;
      const bad = !Number.isFinite(v) || v < lo || v > hi ? `${name}: ${lo} to ${hi} ${u}` : (up ? v - CD.set[other] : CD.set[other] - v) < gap - 1e-9 ? `${name}: its end must be at least ${gap} ${u} beyond its start` : "";
      if (bad) { toast("warn", bad); e.target.value = CD.set[k] === CD.setDefault[k] ? "" : CD.set[k]; return; }
      put({ ...CD.set, [k]: v }); } });
  const range = CD.setDefault.r_max === undefined ? null : h("fieldset", { class: "cd-range", id: "cd-range" }, h("legend", {}, "Tool poses looked at"),
    ...CD_RANGE.map(([a, b, name, u, step, tip]) => h("div", { title: tip }, h("span", {}, name), end(a, b, false, name, u, step), "to", end(b, a, true, name, u, step), u)),
    h("button", { class: "btn small ghost", disabled: busy || cdRangeKey(CD.set) === "[]", onclick: () => put({ ...CD.set, ...Object.fromEntries(CD_RANGE.flatMap(([a, b]) => [a, b]).map((k) => [k, CD.setDefault[k]])) }) }, "all poses"));
  return h("div", {}, range, h("div", { class: "cd-set" },
    h("label", { title: "how many arm poses the equations look at: more take longer and leave less to chance (the ± gets smaller)" }, "Samples", opt("poses", CD_DENSITY, (v) => `${v.toLocaleString("en")} poses`)),
    h("label", { title: "the size of a square of the maps. Squares that would stay empty get poses of their own, so a fine map takes a little longer" }, "Map squares", opt("grid", CD_GRID, (v) => (v ? `${Math.round(v * 1000)} mm` : "automatic"))),
    CD.sims.length ? h("label", { title: "how many poses are simulated, each with a search over many simulated moves. With an NVIDIA graphics card all of them run at once, so 1000 take little longer than 60; without one the processor does 200 at most" }, "Simulated", opt("sim_poses", CD_SIMN, (v) => `${v} poses`)) : null,
    h("label", { title: "the maps' colours; changes at once" }, "Colours", h("select", { id: "cd-colour", onchange: (e) => { CD.colour = e.target.value; localStorage.setItem("ws.cd.colours", CD.colour); bmDraw(); } },
      ...Object.entries(CD_COLOURS).map(([k, [n]]) => h("option", { value: k, selected: k === CD.colour }, n))))));
}
const cdJobText = (j) => `${j.load} kg in ${j.zone_min} to ${j.zone_max} m, ${j.press} N, reach ${j.reach} m, stop from ${j.speed} m/s${j.full_peak ? ", full peak torque" : ""}`;

function cdJobPanel(busy) {
  if (!CD.job) return null;
  const same = cdSameJob(CD.jobDefault, CD.job);
  return h("details", { class: "bm-cond", id: "cd-job", open: !same },
    h("summary", {}, "Job ", h("span", { class: "hint" }, cdJobText(CD.job), same ? " (the default)" : " (changed: a module compares only runs with the same values)")),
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

// ---- the view: one module a metric group (robotnode/codesign.py: PARTS), each run, shown and explained by itself ----
const CD_VIEW = {   // what the page adds to a module: its rows' extra, map, equations
  cd_load: { how: [["Load", "P = max m, with |M q̈ + τg + Jᵀ m (a + g)| ≤ τpeak", "the largest load that no joint is too weak for, moved with 2 m/s²"],
    ["Press force", "F = max f, with |τg ± f Jᵀe| ≤ τpeak", "the push up, out or sideways that the arm can still hold"]] },
  cd_stop: { how: [["Stop", "τ = Kp (qs − q) − Kd q̇ + weight, |τ| ≤ τpeak", "the controller holds the stop position with the design's own gains; the tool's longest way, worst of 6 directions"]] },
  cd_speed: { how: [["Highest speed", "v max, with stop ≤ limit", "the stop, turned round"]] },
  cd_touch: { how: [["Smallest force", "Fs = min τfriction / |Jᵀe|", "the push that is just larger than the friction of one joint (the friction is often an estimate, and then so is this)"],
    ["First peak of a hit", "F = v √(k m)", "0.25 m/s against a hand of 75 N/mm; m: the mass felt at the tool"]] },
  cd_price: { how: [["Price", "Σ price of each joint's motor", "the lowest shop price in the actuator library"]] } };

function cdPanel() {
  const head = h("b", {}, "3 · Co-design metrics"), ids = Object.keys(CD.mods);
  if (!ids.length) return h("div", { class: "cd", id: "cd-view" }, head, h("div", { class: "hint" }, "The studio that is running is older than this page: restart it to use the co-design metrics."));
  CD.gen++;
  const busy = !!BM.busy, cols = BM.cols.map((c, i) => ({ ...c, col: bmColumn(c), ink: BM_PAL[i % BM_PAL.length] })), any = cols.filter((c) => ids.some((b) => cdRun(c, b)));
  const id = (c) => `${c.config}|${c.batch || ""}`, ref = any.find((c) => id(c) === CD.ref) || any[0];
  const pick = any.length > 1 ? h("select", { id: "cd-ref", title: "the design the others are compared with", onchange: (e) => { CD.ref = e.target.value; localStorage.setItem("ws.cd.ref", CD.ref); bmDraw(); } },
    ...any.map((c) => h("option", { value: id(c), selected: c === ref }, bmName(c.config) + (c.batch ? ` (${c.col.label || c.batch})` : "")))) : null;
  const view = h("div", { class: "cd", id: "cd-view" },
    h("div", { class: "bm-bar" }, head, h("span", { class: "hint" }, "of the design"), bmDesignPick("cd-design")),
    h("div", { class: "hint" }, "How good is the body together with its controller, for one job? Each module below is measured by itself."),
    cdJobPanel(busy), cdSetPanel(busy),
    h("div", { class: "bm-bar" }, pick ? h("span", { class: "hint" }, "compared with") : null, pick,
      h("button", { class: "btn small ghost", id: "cd-all", disabled: busy || !BM.target, title: `all ${ids.length} modules on ${bmName(BM.target)}, one after the other`, onclick: () => bmRun(ids) }, `▶ all ${ids.length}`),
      CD.sims.length ? h("button", { class: "btn small ghost", id: "cd-allsim", disabled: busy || !BM.target, title: `simulate ${bmName(BM.target)}: load, stop, highest speed and touch, against the equations`, onclick: () => bmRun(CD.sims) }, `▶ all ${CD.sims.length} simulations`) : null),
    h("div", { class: "hint bm-progress" }),
    ...ids.map((b) => cdModule(b, cols, ref, busy)),
    cdFront(cols, ref),
    h("div", { class: "hint" }, "Calculated and simulated, not measured on a real arm. The poses are the same for every run with the same number of samples. In neither method: the arm touching itself, friction while it lifts or stops, the drives' speed limits, bending."));
  cdPlotsClean();
  return view;
}

const cdValue = (k, j) => { const [, label, unit, , , scale = 1] = CD_JOB.find((x) => x[0] === k); return `${label} ${+(j[k] * scale).toPrecision(6)} ${unit}`; };
function cdUses(b, j, range = CD.set) {   // the job's values a module depends on, in words
  const ks = CD.mods[b].job, rt = b === "cd_price" ? "" : cdRangeText(range), only = rt ? [`only tool poses with ${rt}`] : [];
  if (!ks.length) return ["does not depend on the job", ...only].join(" · ");
  const zone = `zone ${j.zone_min} to ${j.zone_max} m`;
  return [zone, ...ks.filter((k) => !["zone_min", "zone_max", "full_peak"].includes(k)).map((k) => cdValue(k, j)), ...(j.full_peak ? ["full peak torque"] : []), ...only].join(" · ");
}

function cdModule(b, cols, ref, busy) {
  const m = CD.mods[b], v = CD_VIEW[b] || {}, have = cols.filter((c) => cdRun(c, b)), mixed = cdMixedJobs(cols, b), shut = CD.shut.has(b);
  const mine = BM.target ? bmColumn({ config: BM.target, batch: null }) : null, last = mine && mine.runs[b], now = busy && BM.busy.list[BM.busy.i];
  const sb = b.replace("cd_", "sim_"), sim = CD.sims.includes(sb), slast = mine && mine.runs[sb];
  const base = have.includes(ref) ? ref : have[0];
  return h("section", { class: "cd-mod", id: b },
    h("div", { class: "cd-mhead" },
      h("button", { class: "cd-fold", "aria-expanded": String(!shut), title: shut ? "show" : "hide", onclick: () => { shut ? CD.shut.delete(b) : CD.shut.add(b); localStorage.setItem("ws.cd.shut", JSON.stringify([...CD.shut])); bmDraw(); } }, shut ? "▸" : "▾", " ", h("b", {}, m.title)),
      h("span", { class: "hint" }, last ? `last ${last.seconds < 1 ? "under 1" : last.seconds.toFixed(0)} s` : "not run"),
      h("button", { class: "btn small", disabled: busy || !BM.target, title: `${last ? "again: " : ""}work this out for ${bmName(BM.target)} with the equations, over ${CD.set ? CD.set.poses : 6000} poses`, onclick: () => bmRun([b]) }, now === b ? "Running…" : "▶ equations"),
      sim ? h("button", { class: "btn small", disabled: busy || !BM.target, title: `${slast ? "again: " : ""}simulate it for ${bmName(BM.target)} at ${CD.set.sim_poses} poses, compare, and show it in the 3D view`, onclick: () => bmRun([sb]) }, now === sb ? "Running…" : "▶ simulation") : null),
    shut ? null : h("div", { class: "cd-mbody" },
      h("div", {}, m.asks), h("div", { class: "hint" }, cdUses(b, !mixed && have.length ? { ...CD.job, ...cdRun(have[0], b).job } : CD.job)),
      mixed ? h("div", { class: "bm-verdict warn" }, "Measured at different jobs, so not compared: ", have.map((c) => `${bmName(c.config)}: ${cdUses(b, { ...CD.job, ...cdRun(c, b).job }, cdRun(c, b).range)}`).join("; ")) : null,
      mixed ? null : have.map((c) => cdAnswer(b, c, have.length > 1)),
      have.length ? h("div", { class: "bm-scroll" }, cdTable(have, base, mixed, b)) : h("div", { class: "hint" }, m.job.length ? "The equations: no result yet for the job and the tool poses set above." : "The equations: no result yet."),
      have.length && b === "cd_speed" ? cdCurves(have) : null,
      have.length && CD_MAPS[b] ? cdMaps(have, CD_MAPS[b], b) : null,
      have.length && b === "cd_touch" ? cdPushMaps(have) : null,
      b === "cd_touch" ? cdFeel(cols) : null,
      cdNotes(have, b),
      sim ? cdSimPanel(cols, sb) : null,
      v.how ? h("details", { class: "cd-how" }, h("summary", {}, "How is it calculated?"), ...v.how.map(([n, eq, t]) => h("div", { class: "cd-eq" }, h("b", {}, n), h("div", { class: "mono" }, eq), h("div", { class: "hint" }, t)))) : null));
}

function cdAnswer(b, c, name) {   // the result in a sentence
  const r = cdRun(c, b), v = (k) => { const m = r.metrics[k]; return m ? m.value : null; }, f = (k, d = 1) => +Number(v(k)).toFixed(d), j = { ...CD.job, ...r.job }, C = [], within = +(1000 * j.stop_within).toPrecision(3);
  let good = null;
  if (b === "cd_load" && v("load_kg") != null) { good = v("load_kg") >= j.load; C.push(h("b", {}, `Moves ${f("load_kg")} kg`), ` in 9 of 10 poses of the work zone: ${good ? "enough" : "not enough"} for your ${j.load} kg.`); }
  if (b === "cd_stop") C.push(...(v("stop_load_mm") == null ? [h("b", {}, "Does not stop"), ` with ${j.load} kg from ${j.speed} m/s in 1 of 10 poses or more.`] : [h("b", {}, `Stops within ${f("stop_load_mm", 0)} mm`), ` with ${j.load} kg, in 9 of 10 poses; empty: ${f("stop_empty_mm", 0)} mm.`]));
  if (b === "cd_speed" && v("top_speed") != null) { good = v("top_speed") >= j.speed; C.push(h("b", {}, `Go no faster than ${f("top_speed", 2)} m/s`), ` with ${j.load} kg, to stop within ${within} mm in 9 of 10 poses${good ? "" : `: slower than your ${j.speed} m/s`}.`); }
  if (b === "cd_touch") C.push(...(v("push_easy_n") > 0 ? [h("b", {}, `Feels a push from ${f("push_easy_n")} N`), ` in its easiest direction, ${f("push_hard_n")} N in its hardest.`] : r.push && r.push.estimate ? ["This design states no friction. With a usual one (estimate) it ", h("b", {}, `feels a push from ${+r.push.easy[1].toPrecision(2)} N`), ` in its easiest direction, ${+r.push.hard[1].toPrecision(2)} N in its hardest.`] : [h("b", {}, "Feels every push"), ", but only because this design states no friction."]), v("hit_n") == null ? "" : ` A hit at 0.25 m/s on a hand: ${f("hit_n", 0)} N.`);
  if (b === "cd_price" && v("price_usd") != null) C.push(h("b", {}, `$${f("price_usd", 0)}`), " for the motors.");
  return C.length ? h("div", { class: `cd-answer${good == null ? "" : good ? " good" : " bad"}` }, h("span", { style: `color:${c.ink}`, title: bmName(c.config) }, "●"), h("div", {}, name ? `${bmName(c.config)}: ` : "", ...C)) : null;
}

function cdTable(have, ref, mixed, b) {
  const m0 = cdRun(ref, b).metrics, keys = CD.mods[b].metrics;
  const cell = (c, k) => {
    const r = cdRun(c, b), m = r.metrics[k], v = m && m.value;
    if (v == null && r.push && r.push.estimate && /^push_/.test(k)) return h("td", { class: "num", title: "the design states no friction: 5 % of the rated torque assumed" }, `≈ ${+r.push[k === "push_easy_n" ? "easy" : "hard"][1].toPrecision(2)}`, h("div", { class: "hint" }, "estimate"));
    if (v == null) return h("td", { class: "num" }, b === "cd_stop" && m ? "does not stop" : "–");
    const ok = (r.checks || {})[k], out = [bmFmt(v), m.pm ? h("span", { class: "hint" }, ` ± ${bmFmt(m.pm)}`) : null];
    if (ok !== undefined) out.push(h("div", { class: ok ? "cd-ok" : "cd-no" }, ok ? "✓ enough" : "✗ too little"));
    const v0 = m0[k] && m0[k].value;
    if (c !== ref && !mixed && v0) {
      const p = 100 * (v / v0 - 1), sure = Math.abs(v - v0) > 2 * Math.hypot(m.pm || 0, m0[k].pm || 0) && Math.abs(p) >= 0.5;
      const good = m.better && sure ? ((p > 0) === (m.better === "higher") ? " cd-ok" : " cd-no") : "";
      out.push(h("div", { class: "cd-d" + good, title: sure ? "" : "within what the sampled poses leave open: not a real difference" }, sure ? `${p > 0 ? "+" : "−"}${Math.abs(p).toFixed(0)} %${good === " cd-ok" ? " better" : good ? " worse" : ""}` : "about the same"));
    }
    return h("td", { class: "num" }, ...out);
  };
  return h("table", { class: "t bm-t cd-t" }, h("thead", {}, h("tr", {}, h("th", {}, "metric"), ...have.map((c) => h("th", { class: "bm-col", style: `color:${c.ink}` }, "● ", bmName(c.config), c === ref && have.length > 1 ? h("div", { class: "hint" }, "reference") : null)))),
    h("tbody", {}, ...keys.map((k) => { const m = have.map((c) => cdRun(c, b).metrics[k]).find(Boolean); if (!m) return null;
      return h("tr", { class: CD_GOALS.some(([, g]) => g === k) ? "cd-goal" : "" }, h("td", {}, m.label, h("span", { class: "hint" }, ` ${m.unit}`)), ...have.map((c) => cell(c, k))); })));
}

function cdFront(cols) {   // which designs no other beats in all three goals (load, stop, price): the modules taken together
  const have = cols.filter((c) => CD_GOALS.some(([b]) => cdRun(c, b)));
  if (have.length < 2) return null;
  const box = (...x) => h("section", { class: "cd-mod", id: "cd-front" }, h("div", { class: "cd-mhead" }, h("b", {}, "Together: load, stop and price")), h("div", { class: "cd-mbody" }, ...x));
  if (CD_GOALS.some(([b]) => cdMixedJobs(have, b))) return box(h("div", { class: "hint" }, "Not judged: the designs were measured at different jobs."));
  const G = have.map((c) => CD_GOALS.map(([b, k]) => { const r = cdRun(c, b), m = r && r.metrics[k]; return !m || (m.value == null && k !== "stop_load_mm") ? null : { v: m.value == null ? Infinity : (m.better === "higher" ? -1 : 1) * m.value, pm: m.pm || 0 }; }));   // (no stop: the worst)
  const full = G.map((g) => g.every(Boolean));
  if (full.filter(Boolean).length < 2) return box(h("div", { class: "hint" }, "Which design is beaten? This needs Load, Stop and Price measured on two designs."));
  const less = (a, b) => b.v - a.v > 2 * Math.hypot(a.pm, b.pm) + 1e-9;
  const beats = (a, b) => a.every((x, i) => !less(b[i], x)) && a.some((x, i) => less(x, b[i]));
  return box(...have.map((c, i) => {
    const by = full[i] ? have.filter((_, j) => j !== i && full[j] && beats(G[j], G[i])).map((d) => bmName(d.config)) : null;
    return h("div", {}, h("b", { style: `color:${c.ink}` }, "● ", bmName(c.config)), !by ? ": not judged, a goal is missing" : by.length ? `: beaten by ${by.join(", ")} (not worse in load, stop and price, better in one)` : ": not beaten, a good choice for some job and budget");
  }));
}

// ---- charts: Plotly (web.py serves it from the Python package), a chart redrawn only when what it shows has changed ----
new MutationObserver(() => { if (CD.plots.size) bmDraw(); }).observe(document.documentElement, { attributeFilter: ["data-theme"] });   // the charts follow light and dark
let cdLib = null;
const cdPlotly = () => cdLib || (cdLib = new Promise((ok, no) => {
  if (window.Plotly) return ok(window.Plotly);
  const s = document.createElement("script"); s.src = "/static/vendor/plotly.min.js"; s.onload = () => (window.Plotly ? ok(window.Plotly) : no()); s.onerror = no; document.head.append(s);
}));
const cdInk = () => { const c = getComputedStyle(document.documentElement), v = (k, d) => c.getPropertyValue(k).trim() || d; return { text: v("--text", "#1a1a1a"), muted: v("--muted", "#5f6368"), line: v("--line", "#d9dce1"), panel: v("--panel", "#fff") }; };
const cdSize = new ResizeObserver((es) => { for (const e of es) { const w = Math.floor(e.contentRect.width); if (w > 40 && w !== e.target.cdW) { e.target.cdW = w; e.target.style.minHeight = `${e.target.cdSpec.layout(w, cdInk()).height}px`; cdPaint(e.target); } } });
function cdReserve(body) {   // a new chart takes its full height at once, not when it is drawn: nothing below it moves
  for (const d of body.querySelectorAll(".cd-plot")) { const w = Math.floor(d.clientWidth); if (!d.cdW && w > 40) d.style.minHeight = `${d.cdSpec.layout(w, cdInk()).height}px`; }
}
async function cdPaint(d) {   // drawn once it has a width (a closed card has none), and again when the width changes
  let P; try { P = await cdPlotly(); } catch { d.replaceChildren(h("div", { class: "hint" }, "No chart: the studio's Python has no plotly package. Install it: pip install plotly")); return; }
  if (!d.isConnected) { d.cdW = 0; return; }
  const c = cdInk(), { traces, layout, click } = d.cdSpec, L = layout(d.cdW, c), ax = (a) => ({ color: c.muted, linecolor: c.muted, showline: true, ticks: "outside", ticklen: 3, showgrid: false, zeroline: false, ...a, title: { standoff: 6, ...a.title } });
  await P.react(d, traces(c), { width: d.cdW, paper_bgcolor: "rgba(0,0,0,0)", plot_bgcolor: "rgba(0,0,0,0)", font: { size: 11, color: c.text, family: getComputedStyle(document.body).fontFamily }, showlegend: false, hoverlabel: { font: { size: 12 } }, ...L, xaxis: ax(L.xaxis), yaxis: ax(L.yaxis) },
    { displaylogo: false, displayModeBar: "hover", modeBarButtonsToRemove: ["select2d", "lasso2d", "autoScale2d", "zoomIn2d", "zoomOut2d"], toImageButtonOptions: { format: "png", scale: 3, filename: d.cdName } });
  if (click && !d.cdClick) { d.cdClick = true; d.on("plotly_click", (e) => d.cdSpec.click(e.points[0])); }
}
function cdPlot(id, what, spec) {   // id: which chart; what: all it depends on
  const key = `${id}|${document.documentElement.dataset.theme}|${JSON.stringify(what)}`, was = CD.plots.get(id);
  if (was) { was.gen = CD.gen; was.div.cdSpec = spec; if (was.key !== key) { was.key = key; if (was.div.cdW) cdPaint(was.div); } return was.div; }
  const div = h("div", { class: "cd-plot", role: "img", "aria-label": spec.name }); div.cdSpec = spec; div.cdName = id.replace(/[^\w]+/g, "_").slice(-60);
  CD.plots.set(id, { key, div, gen: CD.gen }); cdSize.observe(div);
  return div;
}
function cdPlotsClean() { for (const [k, x] of CD.plots) if (x.gen !== CD.gen) { cdSize.unobserve(x.div); if (window.Plotly) window.Plotly.purge(x.div); CD.plots.delete(k); } }

const cdCell = (M, k) => (typeof M.cell === "number" ? M.cell : M.cell[k]);
function cdMaps(have, m, b) {   // the side view, a square a place: every design's maps with the same axes and colours
  const runs = have.map((c) => cdRun(c, b)).filter((r) => r.maps && m.keys.some((k) => r.maps[k]));
  if (!runs.length) return h("div", { class: "hint" }, "No map in this saved run: run the equations again.");
  const all = runs.flatMap((r) => m.keys.flatMap((k) => (r.maps[k] || []).flat())), S = cdScheme(m, all, { ...CD.job, ...runs[0].job }), steps = S.steps, n = steps.length;
  const shade = (i) => S.inks[i], band = (v) => steps.filter((s) => v >= s).length;
  const full = (n) => Math.max(...runs.flatMap((r) => m.keys.filter((k) => r.maps[k]).map((k) => cdCell(r.maps, k) * n(r.maps[k])))), W = full((z) => z[0].length), H = full((z) => z.length);   // to the end of the last square
  const none = all.includes(-1), old = have.filter((c) => { const M = (cdRun(c, b) || {}).maps; return M && !M.filled; });
  const one = (c, k, title) => {
    const r = cdRun(c, b), M = r.maps, cell = cdCell(M, k), Z = M[k];
    const over = m.over ? m.over(c, r) : null, x0 = over ? Math.min(0, ...over.arm.map((p) => p[0] - 0.02)) : 0, A = over ? cdArrow(over, W, H) : null;   // the arm at the pose looked at, and the force on its tool
    const gap = Z[0].length > 20 ? 0 : 0.7;   // (many small squares: no gaps, as in the slides)
    const say = (v, i, j) => (v == null ? "" : `${(j * cell).toFixed(2)}–${((j + 1) * cell).toFixed(2)} m out, ${(i * cell).toFixed(2)}–${((i + 1) * cell).toFixed(2)} m high<br><b>${v < 0 ? m.none || "does not stop" : `${bmFmt(v)} ${m.unit}`}</b>${S.need == null ? "" : v >= 0 && (v >= S.need) !== !!m.less ? "<br>good for the job" : "<br>not good for the job"}`);
    const cs = ["#1b1b1f", ...Array.from({ length: n + 1 }, (_, i) => shade(i))], scale = cs.flatMap((x, i) => [[i / cs.length, x], [(i + 1) / cs.length, x]]);
    return cdPlot(`map|${b}|${k}|${c.config}|${c.batch || ""}`, [r.time, W, H, S, title, over ? [over.q, over.u] : null], { click: m.click ? (p) => m.click(c, r, k, title, p.pointIndex) : null, name: `${m.name}, ${title}, ${bmName(c.config)}, side view`,
      traces: (ink) => [{ type: "heatmap", x: Z[0].map((_, j) => (j + 0.5) * cell), y: Z.map((_, i) => (i + 0.5) * cell), z: Z.map((row) => row.map((v) => (v == null ? null : v < 0 ? 0 : 1 + band(v)))), zmin: -0.5, zmax: n + 1.5, colorscale: scale, showscale: false, xgap: gap, ygap: gap,
        text: Z.map((row, i) => row.map((v, j) => say(v, i, j))), hovertemplate: "%{text}<extra></extra>", hoverongaps: false },
        ...(over ? [["#ffffff", 8], ["#14181f", 4]].map(([color, width]) => ({ type: "scatter", mode: "lines+markers", x: over.arm.map((p) => p[0]), y: over.arm.map((p) => p[1]), line: { color, width }, marker: { color, size: width + 5 }, hoverinfo: "skip" })) : []),
        ...(A && !A.tail ? [{ type: "scatter", mode: "markers", x: [A.x], y: [A.y], marker: { symbol: A.away ? "x-thin" : "circle-dot", size: 17, color: "rgba(0,0,0,0)", line: { color: "#e8130a", width: 4 } }, hoverinfo: "skip" }] : [])],
      layout: (w, ink) => { const l = 42, t = title === m.name ? 18 : 34, bot = 36, rr = 6, X = W * 1.02, Y = H * 1.02, z = r.job, cellOf = over ? [Math.floor(over.z / cell), Math.floor(over.r / cell)] : null, arrow = A ? [{ x: A.x, y: A.y, ax: A.tail ? A.tail[0] : A.x, ay: A.tail ? A.tail[1] : A.y, xref: "x", yref: "y", axref: "x", ayref: "y", text: "", showarrow: !!A.tail, arrowhead: 2, arrowsize: 1.1, arrowwidth: 4, arrowcolor: "#e8130a", standoff: 5 }] : [];
        return { margin: { l, r: rr, t, b: bot }, height: Math.round(((w - l - rr) * Y) / (X - x0) + t + bot), title: { text: title === m.name ? "" : `<b>${title}</b>`, font: { size: 12 }, x: 0.5, xanchor: "center", y: 1, yanchor: "top", yref: "container", pad: { t: 5 } },
          xaxis: { range: [x0, X], title: { text: "distance from the base (m)" }, dtick: X > 1.3 ? 0.5 : 0.2 }, yaxis: { range: [0, Y], title: { text: "height (m)" }, dtick: Y > 1.3 ? 0.5 : 0.2 },
          shapes: [...(cellOf ? [{ type: "rect", x0: cellOf[1] * cell, x1: (cellOf[1] + 1) * cell, y0: cellOf[0] * cell, y1: (cellOf[0] + 1) * cell, line: { color: "#e8130a", width: 3 } }] : []), ...(z.zone_min == null ? [] : [z.zone_min, z.zone_max].filter((x) => x <= X).map((x) => ({ type: "line", x0: x, x1: x, y0: 0, y1: Y, line: { color: ink.text, width: 1.5, dash: "dash" } })))],
          annotations: z.zone_min == null || z.zone_max > X ? arrow : [...arrow, { x: (z.zone_min + z.zone_max) / 2, y: Y, yanchor: "bottom", text: "work zone", showarrow: false, font: { size: 10, color: ink.muted } }] }; } });
  };
  const lab = n ? [`under ${steps[0]}`, ...steps.slice(1).map((s, i) => `${steps[i]}–${s}`), `over ${steps.at(-1)}`] : ["all alike"];
  return h("div", { class: "cd-maps" },
    h("div", { class: "bm-bar" }, h("b", {}, m.name), m.seg || null, h("span", { class: "hint" }, m.note || "The arm from the side, its base at the lower left. The colour: the typical value with the tool in that square. Empty: the tool does not get there")),
    h("div", { class: "cd-legend" }, m.ends && n ? h("b", { class: "cd-lab" }, m.ends[0]) : null, ...lab.flatMap((t, i) => [S.need != null && (i === 0 || i === S.below) ? h("b", { class: "cd-lab" }, m.words(S.need)[(i === 0) === !m.less ? 0 : 1]) : null, h("span", {}, h("i", { style: `background:${shade(i)}` }), n ? `${t} ${m.unit}` : t)]), m.ends && n ? h("b", { class: "cd-lab" }, m.ends[1]) : null, none ? h("span", {}, h("i", { style: "background:#1b1b1f" }), m.none || "does not stop") : null),
    ...have.map((c) => { const r = cdRun(c, b), M = r.maps || {}, ks = m.keys.filter((k) => M[k]), names = m.titles ? m.titles(r) : [];
      return h("div", {}, h("div", { class: "cd-who", style: `color:${c.ink}` }, "● ", bmName(c.config)), h("div", { class: m.over ? "cd-try2" : `cd-figs${ks.length === 1 ? " one" : ""}` }, ...ks.map((k, i) => one(c, k, names[names.length - ks.length + i] || m.name)), m.over && M.pose ? cdTry(c, b === "cd_load" ? "load" : "push") : m.over ? h("div", { class: "hint" }, "Run the equations again to try a pose of this map on the robot (this saved run is from before that).") : null, b === "cd_stop" && r.stops ? h("div", {}, cdLoads(r.stops.map((x) => [x.load, x.typical, x.p90]), "mm"), h("div", { class: "hint" }, `from ${r.job.speed} m/s, in the work zone. How it grows with the speed: Highest speed, below`)) : null)); }),
    h("div", { class: "hint" }, have.map((c) => { const r = cdRun(c, b), p = r.params || {}, k = m.keys.at(-1); return `${bmName(c.config)}: ${(p.poses || 6000).toLocaleString("en")} poses${b === "cd_speed" ? ` (the curves: every ${p.poses >= 5000 ? "4th" : "2nd"})` : ""}${r.maps.poses && r.maps.poses[k] ? `, ${r.maps.poses[k].toLocaleString("en")} in a map` : ""}, squares of ${Math.round(1000 * cdCell(r.maps, k))} mm`; }).join("; "), have.some((c) => cdOtherSet(cdRun(c, b))) ? ". The settings above are different: run the equations again to use them" : ""),
    old.length ? h("div", { class: "bm-verdict warn" }, `Empty squares inside the arm's reach are gaps of an older run (${old.map((c) => bmName(c.config)).join(", ")}). Run the equations again: they now get poses of their own.`) : null);
}
const cdOtherSet = (r) => !!CD.set && ((r.params || {}).poses !== CD.set.poses || Math.abs(((r.params || {}).grid || 0) - CD.set.grid) > 1e-6);
const cdLoads = (rows, unit) => h("table", { class: "t cd-loads" }, h("thead", {}, h("tr", {}, ...["load", "typical", "90 % of poses"].map((t) => h("th", {}, t)))),
  h("tbody", {}, ...rows.map(([m, a, b]) => h("tr", {}, h("td", {}, cdLoadText(m)), ...[a, b].map((v) => h("td", { class: "num" }, v == null ? (unit === "mm" ? "does not stop" : "–") : `${bmFmt(v)} ${unit}`))))));
const cdSeg = (now, list, set, tip) => h("span", { class: "seg small", title: tip }, ...list.map(([k, t]) => h("button", { class: now === k ? "active" : "", "aria-pressed": String(now === k), onclick: () => { set(k); bmDraw(); } }, t)));

function cdCurves(have) {   // the stop distance over the speed, a line a load
  const some = have.filter((c) => cdRun(c, "cd_speed").curve);
  if (!some.length) return h("div", { class: "hint" }, "Speed against stop distance: run the equations again (this saved run is from before the chart).");
  const top = Math.max(...some.flatMap((c) => { const r = cdRun(c, "cd_speed").curve; return [r.within_mm * 1.2, ...r.loads.flatMap((l) => l[CD.curve].map((v) => (v == null ? 0 : v)))]; }));
  return h("div", { class: "cd-maps" }, h("div", { class: "bm-bar" }, h("b", {}, "Speed and stop distance"), cdSeg(CD.curve, [["typical", "typical pose"], ["p90", "90 % of poses"]], (k) => { CD.curve = k; }, "typical: half of the poses stop within the line; 90 %: nine of ten do")),
    h("div", { class: "hint" }, "Read it so: go up from a speed to the line of your load, then left to the distance. In the green band the tool stops in time."),
    h("div", { class: "cd-figs wide" }, ...some.map((c) => { const r = cdRun(c, "cd_speed"), C = r.curve, X = C.speeds.at(-1);
      return h("div", {}, h("div", { class: "cd-who", style: `color:${c.ink}` }, "● ", bmName(c.config)),
        cdPlot(`curve|${c.config}|${c.batch || ""}`, [r.time, CD.curve, top], { name: `stop distance over tool speed, ${bmName(c.config)}`,
          traces: (ink) => C.loads.map((l, i) => { const last = i === C.loads.length - 1, col = CD_LINES[last && i ? 2 : i ? 1 : 0];
            return { type: "scatter", mode: "lines+markers", name: cdLoadText(l.load), x: [0, ...C.speeds], y: [0, ...l[CD.curve]], line: { color: col, width: 2.5 }, marker: { size: 5, color: col }, hovertemplate: `${cdLoadText(l.load)}: %{y:.0f} mm<extra></extra>` }; }),
          layout: (w, ink) => ({ height: 250, margin: { l: 48, r: 70, t: 10, b: 40 }, hovermode: "x unified", xaxis: { range: [0, X * 1.01], dtick: 0.25, title: { text: "speed of the tool (m/s)" }, hoverformat: ".2f", unifiedhovertitle: { text: "%{x} m/s" } }, yaxis: { range: [0, top * 1.05], title: { text: "distance to stop (mm)" } },
            shapes: [{ type: "line", x0: 0, x1: X, y0: C.within_mm, y1: C.within_mm, line: { color: "#1a9850", width: 1.5, dash: "dash" } }, { type: "rect", layer: "below", x0: 0, x1: X, y0: 0, y1: C.within_mm, line: { width: 0 }, fillcolor: "rgba(26,152,80,.12)" }],
            annotations: [{ x: 0.01, y: C.within_mm, text: `your ${+C.within_mm.toPrecision(3)} mm`, showarrow: false, xanchor: "left", yanchor: "bottom", font: { size: 11 } },
              ...C.loads.map((l) => { const y = l[CD.curve], i = y.findLastIndex((v) => v != null); return i < 0 ? null : { x: C.speeds[i], y: y[i], text: `<b>${l.load > 0 ? cdLoadText(l.load) : "empty"}</b>`, showarrow: false, xanchor: "left", xshift: 7, font: { size: 11 } }; }).filter(Boolean)] }) }),
        cdLoads(C.loads.map((l) => [l.load, l.top_typical, l.top_p90]), "m/s"), h("div", { class: "hint" }, `The table: the highest speed that stops within ${+C.within_mm.toPrecision(3)} mm. ${X} m/s is the highest speed tested.`)); })));
}

const CD_JOINTS = ["#2577b8", "#e8630a", "#1a9850", "#a63d97", "#b8860b", "#6b7280", "#17a2b8", "#8c564b"];   // a joint keeps its colour
const cdWhich = (w) => (w === "easy" ? "its easiest direction" : w === "hard" ? "its hardest direction" : `the direction joint ${w.slice(1)} feels best`);
function cdPushMaps(have) {   // the smallest push that turns a joint, over the arm's poses: one map a design, for the direction picked
  const some = have.filter((c) => (cdRun(c, "cd_touch").maps || {}).push_easy);
  if (!some.length) return have.some((c) => cdRun(c, "cd_touch").push === undefined && !cdRun(c, "cd_touch").feel?.joints) ? h("div", { class: "hint" }, "The smallest push at each pose: run the equations again (this saved run is from before the maps).") : h("div", { class: "hint" }, "No push maps: the drives state neither a friction nor a rated torque.");
  const nj = Math.max(...some.map((c) => cdRun(c, "cd_touch").push.joints.length)), guess = some.filter((c) => cdRun(c, "cd_touch").push.estimate);
  if (CD.which[0] === "j" && +CD.which.slice(1) > nj) CD.which = "easy";
  const w = CD.which, joint = w[0] === "j" ? w.slice(1) : null;
  const pick = h("select", { id: "cd-which", "aria-label": "push direction", onchange: (e) => { CD.which = e.target.value; bmDraw(); } }, ...[["easy", "in the easiest direction"], ["hard", "in the hardest direction"], ...Array.from({ length: nj }, (_, j) => [`j${j + 1}`, `to turn joint ${j + 1}`])].map(([k, t]) => h("option", { value: k, selected: k === w }, t)));
  const m = { keys: [`push_${w}`], name: "Smallest push that moves the arm", unit: "N", steps: [1, 2, 5], even: true, none: "never moves it", ends: ["a light push is enough:", "it takes a stronger push"], seg: pick,
    note: "Friction holds the arm's joints. Push the tool harder than this and a joint starts to turn. " + (joint ? `Here only joint ${joint} counts: near its axis the push has little leverage, so it takes more. ` : w === "easy" ? "Each place shows the direction in which it takes the least. " : "Each place shows the direction in which it takes the most. ") + "The arm is seen from the side, base at the lower left; empty: out of reach",
    over: (c) => cdTryAt(c, "push"), click: (c, r, k, title, [i, j]) => cdSquare(c, r, k, "push", i, j) };
  return h("div", { class: "cd-pushmaps" }, cdMaps(some, m, "cd_touch"),
    guess.length ? h("div", { class: "hint" }, `${guess.map((c) => bmName(c.config)).join(", ")}: the design states no friction, so 5 % of the rated torque is assumed (an estimate).`) : null,
    h("details", { class: "cd-how" }, h("summary", {}, "Every joint in a table"), ...some.map((c) => { const P = cdRun(c, "cd_touch").push; return h("table", { class: "t cd-loads" }, h("thead", {}, h("tr", {}, ...[some.length > 1 ? bmName(c.config) : "joint", `friction${P.estimate ? " (estimate)" : ""}`, "typical smallest push", "8 of 10 poses"].map((t) => h("th", {}, t)))),
      h("tbody", {}, ...P.joints.map((x, j) => h("tr", {}, h("td", {}, h("span", { style: `color:${CD_JOINTS[j % CD_JOINTS.length]}` }, "● "), `joint ${j + 1}`), h("td", { class: "num" }, `${bmFmt(x.friction_nm)} N m`), h("td", { class: "num" }, x.push_n[1] == null ? "never felt" : `${bmFmt(x.push_n[1])} N`),
        h("td", { class: "num" }, x.push_n[0] == null ? "–" : `${bmFmt(x.push_n[0])} to ${x.push_n[2] == null ? "never" : `${bmFmt(x.push_n[2])} N`}`))))); })));
}

// ---- one pose of a map: the arm and the force drawn in it, the numbers in words, and the same on the robot itself (worldstudio/pushlive.py) ----
const cdStore = (kind) => (kind === "load" ? CD.load : CD.push), CD_TRY = { push: "cd_touch", load: "cd_load" }, cdG = 9.81;
const cdMid = (r, k) => {   // a square with the middle value, in the middle of the work zone (close to the base the arm is folded, its parts may touch)
  const c = cdCell(r.maps, k), j = r.job, a = j.zone_min == null ? 0.45 * r.maps.rmax : j.zone_min, b = j.zone_max == null ? 0.8 * r.maps.rmax : j.zone_max, far = (x) => x > a + 0.2 * (b - a) && x < b - 0.2 * (b - a); const L = (r.maps[k] || []).flatMap((row, i) => row.map((v, n) => ({ v, q: v > 0 && far((n + 0.5) * c) && (i + 0.5) * c > 0.15 && r.maps.pose[i] && r.maps.pose[i][n] }))).filter((x) => x.q).sort((a, b) => a.v - b.v); return L.length ? L[L.length >> 1].q : null; };
function cdTryAt(c, kind) {   // the pose looked at (codesign.feel_at, or pushlive's load), asked for once: the clicked square's, or a typical one
  const r = cdRun(c, CD_TRY[kind]), which = kind === "load" ? "" : CD.which, p = cdStore(kind)[c.config], mine = p && p.time === r.time ? p : null;
  if (mine && mine.which === which) return mine.feel;
  if (!r.maps || !r.maps.pose) return null;
  const q = mine ? mine.feel.q : kind === "load" ? cdMid(r, "load_kg") : (r.feel || {}).q || cdMid(r, "push_easy"), key = `${kind}|${c.config}|${r.time}|${which}|${q}`;
  if (q && CD.asked[kind + c.config] !== key) { CD.asked[kind + c.config] = key; cdAsk(c, kind, q, which, r.time, !!(mine && mine.clicked)); }
  return mine ? mine.feel : null;
}
async function cdAsk(c, kind, q, which, time, clicked) {
  const x = await act("bench_pose", { config: c.config, q, kind, which });
  if (!x || !x.feel) return;
  cdStore(kind)[c.config] = { time, which, clicked, metric: `push_${which}`, feel: x.feel };
  if (kind === "push" && CD.movie && CD.movie.k === -1 && CD.movie.config === c.config) { cdStop(); CD.movie = null; act("bench_ghost", {}); }   // (the replay was of the pose before)
  bmDraw();
}
function cdSquare(c, r, k, kind, i, j) {
  const q = r.maps.pose && r.maps.pose[i] && r.maps.pose[i][j]; if (!q || r.maps[k][i][j] == null) return;
  if (r.maps[k][i][j] < 0) { toast("warn", "a push on the tool does not turn this joint here"); return; }
  BM.last = { id: "", part: CD_TRY[kind], tag: "X", n: -1, text: "", like: 1 };   // (the page stays where it is)
  cdAsk(c, kind, q, kind === "load" ? "" : CD.which, r.time, true);
}
function cdArrow(f, W, H) {   // the force on the tool in the side view: its head at the tool; mostly sideways: a mark (a dot: towards you, a cross: away)
  const [a, b, side] = f.aim, n = Math.hypot(a, b), L = 0.24 * Math.min(W, H), [x, y] = f.arm.at(-1);
  return n < 0.35 ? { x, y, away: side > 0 } : { x, y, tail: [x - a * L, y - b * L] };
}
function cdAimText(f) {
  const [a, b, s] = f.aim, W = [[a, "outward", "back to the base"], [b, "up", "down"], [s, "to the robot's left", "to the robot's right"]].filter(([v]) => Math.abs(v) > 0.38).sort((x, y) => Math.abs(y[0]) - Math.abs(x[0]));
  return W.map(([v, p, m]) => (v > 0 ? p : m)).join(" and ");
}
const cdSame = (L, c, kind, f) => L && L.config && f && bmSamePath(L.config, c.config) && L.kind === kind && L.q.every((v, i) => Math.abs(v - f.q[i]) < 1e-6) && (kind === "load" || L.which === CD.which);
const bmSamePath = (a, b) => a === b || a.replace(/\\/g, "/").split("/").slice(-2).join("/") === b.replace(/\\/g, "/").split("/").slice(-2).join("/");
function cdTry(c, kind) {   // beside the map
  const f = cdTryAt(c, kind), load = kind === "load"; if (!f) return h("div", { class: "hint" }, "Working out a typical pose…");
  const u = load ? "kg" : "N", k = load ? 1 / cdG : 1, need = f.need_n * k, p = cdStore(kind)[c.config], places = need < 2 ? 2 : need < 20 ? 1 : 0, n2 = (v) => (v * k).toFixed(places), side = !cdArrow(f, 1, 1).tail, id = `${kind}|${c.config}`;
  const go = (then, force) => { if (CD.movie) { cdStop(); CD.movie = null; clearTimeout(CD.flush); CD.flush = CD.next = null; act("bench_ghost", {}); bmDraw(); } return act("push_live_go", { config: c.config, q: f.q, kind, which: load ? "" : CD.which, then, ...(force == null ? {} : { force }) }); };   // (a replay's see-through arm would stand in the way)
  const slide = h("input", { type: "range", min: 0, max: 200, step: 1, value: 0, "aria-label": load ? "load on the tool" : "push on the tool", oninput: (e) => { const F = (e.target.value / 100) * f.need_n; out.textContent = `${n2(F)} ${u}`; clearTimeout(CD.slide); CD.slide = setTimeout(() => go("hold", F), 120); } }), out = h("span", { class: "mono" }, `0 ${u}`);
  const at = (share) => { slide.value = 100 * share; out.textContent = `${n2(share * f.need_n)} ${u}`; go("hold", share * f.need_n); };
  const box = h("div", { class: "cd-try", "data-cdtry": id },
    h("div", { class: "cd-say" }, load ? [h("b", {}, `Holds up to ${n2(f.need_n)} kg here`), `. With more, joint ${f.joint}'s motor is at its torque limit and the arm sinks.`]
      : [h("b", {}, `Push ${n2(f.need_n)} N or harder`), ` ${cdAimText(f)} (red ${!side ? "arrow" : f.aim[2] > 0 ? "cross: away from you" : "dot: towards you"}) and joint ${f.joint} starts to turn. With less, friction holds the arm still.`]),
    h("div", { class: "hint" }, `${p.clicked ? "The square you clicked" : "A typical pose"}: ${f.r.toFixed(2)} m out, ${f.z.toFixed(2)} m high. Click another square to change it.`, load ? " Held still; the map also counts moving it with 2 m/s²." : f.estimate ? " Friction: an estimate." : ""),
    h("b", { class: "cd-lab" }, "Try it on the simulated robot"),
    h("div", { class: "bm-bar" }, h("button", { class: "btn small", title: "the running robot goes to this pose, along its joints", onclick: () => go("") }, "Move the robot here"),
      h("button", { class: "btn small primary", title: load ? "the load grows from 0 until the arm sinks" : "the push grows from 0 until a joint turns", onclick: () => go("grow") }, load ? "Load it until it sinks" : "Push until it moves"),
      h("button", { class: "btn small ghost", title: "no force; the robot holds where it is", onclick: () => act("push_live_stop", {}) }, "■ Stop")),
    h("label", { class: "cd-slide" }, load ? "or set the load" : "or set the push", slide, out),
    h("div", { class: "bm-bar" }, h("button", { class: "btn small", onclick: () => at(0.9) }, `${n2(0.9 * f.need_n)} ${u}: holds`), h("button", { class: "btn small", onclick: () => at(1.1) }, `${n2(1.1 * f.need_n)} ${u}: ${load ? "sinks" : "moves"}`)),
    h("div", { class: "cd-meter", title: "the force now; the mark: the smallest one that moves the arm, by the equation" }, h("i", {}), h("u", {})),
    h("div", { class: "cd-livesay", "aria-live": "polite" }));
  box.cdLive = (L) => {
    const on = cdSame(L, c, kind, f), F = on ? L.force_n || 0 : 0, j = on && L.turn ? L.turn.reduce((a, v, i) => (Math.abs(v) > Math.abs(L.turn[a]) ? i : a), 0) : 0, deg = on && L.turn ? Math.abs(L.turn[j]) * 57.2958 : 0;
    const bar = box.querySelector(".cd-meter i"), say = box.querySelector(".cd-livesay"), gone = on && L.moved_n != null;
    bar.style.width = `${Math.min(100, (50 * F) / f.need_n)}%`; bar.className = gone ? "gone" : "";
    const t = !on ? "" : L.phase === "moving" ? "The robot moves to the pose…" : L.phase === "ready" ? "The robot is at the pose. No force yet." : L.phase === "failed" ? L.message
      : L.phase === "released" ? (gone ? `Joint ${L.moved_joint} gave way at ${n2(L.moved_n)} ${u}; the equation says ${n2(f.need_n)} ${u}. ${L.moved_n > 1.02 * f.need_n ? `The ${load ? "load" : "push"} was still growing while the joint got going. ` : ""}The robot is held again.` : "No force. The robot holds where it is.")
      : `${n2(F)} ${u} on the tool: ${gone ? `joint ${j + 1} turned ${deg.toFixed(1)}°, the tool moved ${L.tool_mm} mm` : "the arm stands still"}`;
    if (say.textContent !== t) { say.textContent = t; say.className = `cd-livesay${on && L.phase === "failed" ? " bad" : gone ? " gone" : ""}`; }
  };
  box.cdLive(CD.live);
  return box;
}
function cdLive(L) {   // the live event: only the numbers and the bar change, nothing is drawn again
  CD.live = L || null; document.querySelectorAll("[data-cdtry]").forEach((d) => d.cdLive && d.cdLive(CD.live));
}

function cdFeel(cols) {   // a push that grows from zero, and what each joint's motor feels of it
  const all = cols.map((c) => { const s = cdRun(c, "sim_touch"), e = cdRun(c, "cd_touch"), p = CD.push[c.config], pick = p && e && p.time === e.time ? p : null, f = pick ? pick.feel : (s && s.feel) || (e && e.feel); return { c, f, pick, sim: !!(f && f.push_n), time: `${(s || {}).time}${(e || {}).time}` }; }).filter((x) => x.f), have = all.filter((x) => x.f.joints);
  if (!have.length) return cols.some((c) => cdRun(c, "cd_touch")) ? h("div", { class: "hint" }, "The push from zero: run the equations or the simulation again (these saved runs are from before the chart).") : null;
  const N = CD.feel === "force";
  return h("div", { class: "cd-maps" }, h("div", { class: "bm-bar" }, h("b", {}, "A push that grows from zero"), cdSeg(CD.feel, [["force", "detected force (N)"], ["torque", "motor torque (N m)"]], (k) => { CD.feel = k; }, "the torque that reaches a joint's motor, or that torque divided by its lever arm: the force this joint alone would report")),
    h("div", { class: "hint" }, "A line for each joint: it stays at zero while the joint's friction holds the push, then rises. In the grey part no joint feels anything."),
    h("div", { class: "cd-figs wide" }, ...have.map(({ c, f, pick, sim, time }) => {
      const need = f.need_n, order = f.joints.map((x) => x.need_n).filter((v) => v != null).sort((a, b) => a - b), X = sim ? f.push_n.at(-1) : need > 0 ? Math.max(2.6 * need, Math.min(1.25 * order[Math.min(2, order.length - 1)], 6 * need)) : 10;   // (as far as codesign_sim.push_top)
      const J = f.joints.map((x, j) => ({ ...x, j })).filter((x) => x.need_n != null && x.need_n < X), late = f.joints.map((x, j) => ({ ...x, j })).filter((x) => !(x.need_n != null && x.need_n < X)), first = f.joint - 1, div1 = (x) => (N ? x.lever_m : 1), y = (F, x) => Math.max(0, x.lever_m * F - x.friction_nm) / div1(x);
      const shown = (F) => { const x = f.joints[first]; if (!sim) return y(F, x); const T = f.joint_nm[first], i = f.push_n.findIndex((v) => v >= F); if (i <= 0) return i ? T.at(-1) / div1(x) : 0; const a = (F - f.push_n[i - 1]) / (f.push_n[i] - f.push_n[i - 1]); return (T[i - 1] + a * (T[i] - T[i - 1])) / div1(x); };
      const M = CD.movie && CD.movie.k === -1 && CD.movie.config === c.config ? CD.movie : null, unit = N ? "N" : "N m", ink1 = (j) => CD_JOINTS[j % CD_JOINTS.length];
      const div = cdPlot(`feel|${c.config}|${c.batch || ""}`, [time, CD.feel, sim, f.q, f.u], { name: `what each joint's motor feels of a growing push, ${bmName(c.config)}`,
        traces: (ink) => [...J.map((x) => ({ type: "scatter", mode: "lines", name: `joint ${x.j + 1}: from ${bmFmt(x.need_n)} N`, x: sim ? f.push_n : [0, x.need_n, X], y: sim ? f.joint_nm[x.j].map((t) => t / div1(x)) : [0, 0, y(X, x)], line: { color: ink1(x.j), width: x.j === first ? 3.5 : 1.8 }, hovertemplate: `joint ${x.j + 1}: %{y:.2f} ${unit}<extra></extra>` })),
          ...(sim ? J.map((x) => ({ type: "scatter", mode: "lines", showlegend: false, x: [0, x.need_n, X], y: [0, 0, y(X, x)], line: { color: ink.text, width: 1, dash: "dot" }, hoverinfo: "skip" })) : []),
          { type: "scatter", mode: "markers", name: "now", showlegend: false, x: [null], y: [null], cliponaxis: false, marker: { size: 13, color: ink1(first), line: { color: ink.panel, width: 1.5 } }, hoverinfo: "skip" }],
        layout: (w, ink) => ({ height: 290 + 18 * Math.max(0, Math.ceil(J.length / 3) - 1), margin: { l: 48, r: 10, t: 10, b: 66 + 18 * Math.max(0, Math.ceil(J.length / 3) - 1) }, showlegend: true, legend: { orientation: "h", x: 0, y: -0.24, font: { size: 11 } }, hovermode: "x unified", xaxis: { range: [0, X], title: { text: "push at the tool (N)" }, hoverformat: ".2f" }, yaxis: { rangemode: "tozero", title: { text: N ? "force this joint detects (N)" : "torque this motor feels (N m)" } },
          shapes: need > 0 ? [{ type: "line", x0: need, x1: need, y0: 0, y1: 1, yref: "paper", line: { color: ink.text, width: 1.3, dash: "dash" } }, { type: "rect", layer: "below", x0: 0, x1: need, y0: 0, y1: 1, yref: "paper", line: { width: 0 }, fillcolor: "rgba(120,130,145,.18)" }] : [],
          annotations: need > 0 ? [{ x: need, y: 0.96, yref: "paper", yanchor: "top", xanchor: "left", xshift: 5, align: "left", showarrow: false, text: `felt from ${bmFmt(need)} N<br>(joint ${f.joint} first)` }] : [] }) });
      div.cdNow = (F) => { if (window.Plotly && div.data) window.Plotly.restyle(div, { x: [[F]], y: [[F == null ? null : shown(F)]] }, [div.data.length - 1]); };
      div.dataset.feel = c.config;
      const dir = !pick ? "pushed outward" : pick.metric === "push_easy" ? "pushed in its easiest direction" : pick.metric === "push_hard" ? "pushed in its hardest direction" : `pushed the way joint ${pick.metric.slice(6)} feels best`;
      return h("div", {}, h("div", { class: "cd-who", style: `color:${c.ink}` }, "● ", bmName(c.config)), div,
        h("div", { class: "hint" }, `${pick && pick.clicked ? "The pose of the square you clicked" : "A typical pose"}, ${f.r.toFixed(2)} m out and ${f.z.toFixed(2)} m high, ${dir}.`, late.length ? ` Not reached here: ${late.map((x) => `joint ${x.j + 1} (${x.need_n == null ? "this push does not turn it" : `${bmFmt(x.need_n)} N`})`).join(", ")}.` : "", sim ? " Lines: simulation; dotted: equations." : "",
          f.estimate || (cdRun(c, "cd_touch") || {}).push?.estimate ? " Friction: an estimate, 5 % of the rated torque." : ""),
        M ? cdMovieBar(M) : h("button", { class: "btn small ghost", title: "for a design that is not running: a see-through simulated arm, pushed from zero, with the moment marked in the chart", onclick: () => cdPlay(c.config, "sim_touch", { k: -1, q: f.q, v: {} }, pick ? pick.metric : "push_n", pick) }, "▶ replay as a see-through arm"),
        null);
    })));
}

// ---- the equations against the simulation (robotnode/codesign_sim.py), and the simulated arm in the 3D view ----
const CD_SAY = { load_kg: ["Load", "kg"], press_n: ["Press force", "N"], reach_m: ["Reach", "m"], stop_load_mm: ["Stop with the load", "mm"], stop_empty_mm: ["Stop, empty hand", "mm"],
  top_speed: ["Highest speed", "m/s"], push_n: ["Smallest force it feels", "N"], hit_n: ["First peak of a hit", "N"] };
const CD_SIMHOW = { sim_load: "The simulated arm lifts a mass 13 mm and lowers it with 2 m/s² and with the drives' torque limits; the mass grows until the tool leaves its path by 0.1 mm. The press force grows in the same way against the still arm.",
  sim_stop: "The simulated tool moves at the job's speed, then the design's own gains stop it, in six directions; the longest way counts.",
  sim_speed: "The simulated stop at higher and higher speed, until the way is longer than the job allows.",
  sim_touch: "A push that grows until a joint turns against its friction; and the tool meeting a spring of 75 N/mm at 0.25 m/s. One direction for each pose." };

function cdSimPanel(cols, b) {
  const have = cols.filter((c) => cdRun(c, b));
  if (!have.length) return h("div", { class: "cd-sim hint" }, "The simulation: no result yet for these settings. It checks the equations and shows the arm in the 3D view.");
  return h("div", { class: "cd-sim" }, h("b", {}, "Equations against simulation"), ...have.map((c) => {
    const r = cdRun(c, b), M = CD.movie && CD.movie.k >= 0 && CD.movie.bench === b && CD.movie.config === c.config ? CD.movie : null;
    return h("div", {}, h("div", { style: `color:${c.ink};font-weight:600;font-size:12px` }, "● ", bmName(c.config), h("span", { class: "hint" }, ` ${r.poses.length} poses, ${r.seconds.toFixed(0)} s${!r.how ? "" : r.how.arms ? `; ${r.how.arms.toLocaleString("en")} arms side by side on the ${r.how.device}` : `, one by one on the processor (${r.how.why})`}`)),
      h("div", { class: "bm-scroll" }, h("table", { class: "t bm-t cd-t cd-cmp" }, h("thead", {}, h("tr", {}, ...["", "equations", "simulation", "difference", "poses alike"].map((t) => h("th", {}, t)))),
        h("tbody", {}, ...Object.entries(r.check).map(([k, x]) => { const [name, unit] = CD_SAY[k] || [k, ""], show = (v) => (v == null ? (k.startsWith("stop") ? "does not stop" : "–") : bmFmt(v));
          return h("tr", {}, h("td", {}, name, h("span", { class: "hint" }, ` ${unit}`)), h("td", { class: "num" }, show(x.equation)), h("td", { class: "num" }, show(x.simulation)),
            h("td", { class: "num" }, x.equation && x.simulation != null ? `${(100 * (x.simulation / x.equation - 1)).toFixed(1).replace("-0.0", "0.0")} %` : "–", h("div", { class: x.agree ? "cd-ok" : "cd-no" }, x.agree ? "✓ agree" : "✗ differ")),
            h("td", { class: "num", title: `a pose agrees within ${x.tol_pct} % or ${x.tol_abs} ${unit}` }, `${x.within} of ${x.poses}`, x.worst_off_pct != null && x.poses > 1 ? h("div", { class: "hint" }, `worst ${x.worst_off_pct > 0 ? "+" : ""}${x.worst_off_pct.toFixed(0)} %`) : null)); })))),
      Object.entries(r.check).some(([k, x]) => !x.agree) ? h("div", { class: "bm-verdict warn" }, b === "sim_stop" || b === "sim_speed"
        ? "They differ: the equations keep the arm's inertia and weight as they are at the stop pose, and over a long stop both change. Trust the simulation here."
        : "They differ at some poses. For a load near a singular pose this is expected: the equations want the full torque at every instant, while the simulated arm gets through a shortfall of some hundredths of a second. The equations are then on the safe side.") : null,
      h("div", { class: "hint" }, "A dot is one pose. In the grey band both methods agree; a red cross: they differ. Click a dot to see that pose in the 3D view."),
      h("div", { class: "cd-figs" }, ...Object.keys(r.check).filter((k) => r.poses[0].v[k]).map((k) => cdScatter(c, b, r, k, M))),
      M ? cdMovieBar(M) : h("div", { class: "bm-bar" }, h("button", { class: "btn small", onclick: () => cdPlayTypical(c.config, b) }, "▶ replay a typical pose"), h("span", { class: "hint" }, "the simulated arm in the 3D view, with the force on its tool")),
      cdNotes([c], b)); }),
    h("div", { class: "hint" }, `The values are ${b === "sim_touch" ? "the middle of these poses" : "what 90 % of these poses reach"}: fewer poses than the table above, so a little different from it. `, CD_SIMHOW[b]));
}

function cdScatter(c, b, r, k, M) {   // a dot a pose: across, the equations; up, the simulation; on the line they agree
  const [name, unit] = CD_SAY[k], P = r.poses.filter((p) => p.v[k] && p.v[k].every((v) => v != null)), top = Math.max(1e-9, ...P.flatMap((p) => p.v[k])) * 1.05, tol = r.check[k].tol_pct / 100, ab = r.check[k].tol_abs, on = M && M.metric === k ? M.k : null;
  const bad = (p) => Math.abs(p.v[k][1] - p.v[k][0]) > Math.max(tol * p.v[k][0], ab);
  return cdPlot(`dots|${b}|${k}|${c.config}|${c.batch || ""}`, [r.time, on], { name: `${name}: equations against simulation, ${bmName(c.config)}`,
    traces: (ink) => [{ type: "scatter", mode: "lines", x: [0, top, top, 0], y: [0, top * (1 + tol), top * (1 - tol), 0], fill: "toself", fillcolor: "rgba(120,130,145,.18)", line: { width: 0 }, hoverinfo: "skip" },
      { type: "scatter", mode: "lines", x: [0, top], y: [0, top], line: { color: ink.text, width: 1, dash: "dash" }, hoverinfo: "skip" },
      { type: "scatter", mode: "markers", x: P.map((p) => p.v[k][0]), y: P.map((p) => p.v[k][1]), customdata: P.map((p) => p.k), marker: { size: P.map((p) => (p.k === on ? 14 : 9)), symbol: P.map((p) => (bad(p) ? "x" : "circle")), color: P.map((p) => (bad(p) ? "#c4161c" : c.ink)), opacity: P.map((p) => (p.k === on ? 1 : 0.7)), line: { color: P.map((p) => (p.k === on ? ink.text : ink.panel)), width: P.map((p) => (p.k === on ? 2.5 : 1)) } },
        text: P.map((p) => `${p.r.toFixed(2)} m out, ${p.z.toFixed(2)} m high`), hovertemplate: `%{text}<br>equations %{x:.3~g} ${unit}<br>simulation %{y:.3~g} ${unit}<br>click: replay in 3D<extra></extra>` }],
    layout: (w) => ({ height: Math.min(w, 260) + 10, margin: { l: 46, r: 8, t: 24, b: 38 }, title: { text: `<b>${name}</b>`, font: { size: 12 }, x: 0.5, xanchor: "center", y: 1, yanchor: "top", yref: "container", pad: { t: 5 } }, xaxis: { range: [0, top], title: { text: `equations (${unit})` } }, yaxis: { range: [0, top], title: { text: `simulation (${unit})` } }, hovermode: "closest" }),
    click: (x) => { const p = P.find((q) => q.k === x.customdata); if (p) cdPlay(c.config, b, p, k); } });
}

function cdPlayTypical(config, b) {   // after a simulation: the pose whose result is nearest to the design's value
  const col = bmColumn({ config, batch: null }), r = col && col.runs[b]; if (!r) return;
  const k = Object.keys(r.check)[0], want = r.check[k].simulation, P = r.poses.filter((p) => p.v[k] && p.v[k][1] != null);
  if (want != null && P.length) cdPlay(config, b, P.reduce((a, p) => (Math.abs(p.v[k][1] - want) < Math.abs(a.v[k][1] - want) ? p : a)), k);
}
const CD_PACE = { load_kg: 0.1, press_n: 0.1, stop_load_mm: 0.25, stop_empty_mm: 0.25, top_speed: 0.25, push_n: 0.5, hit_n: 0.05 };   // a move of a third of a second is over before it is seen
const cdPace = (metric) => (/^push_/.test(metric || "") ? CD_PACE.push_n : CD_PACE[metric] || 0.25);
async function cdPlay(config, b, p, metric, pick) {   // pick: the square of a push map that was clicked
  cdStop();
  const job = cdRun({ col: bmColumn({ config, batch: null }) }, b), main = { sim_load: "load_kg", sim_speed: "top_speed" }[b];
  const M = CD.movie = { config, bench: b, k: p.k, metric, i: 0, speed: cdPace(metric), mag: b === "sim_load" ? 5 : 1, busy: true }; bmDraw();
  const r = await act("bench_movie", { config, bench: b, job: { ...CD.job, ...(job ? job.job : {}) }, q: p.q, k: p.k, value: main ? p.v[main][1] : null, metric });
  if (CD.movie !== M) return;
  if (!r || !r.movie) { CD.movie = null; bmDraw(); return; }
  Object.assign(M, r.movie, { busy: false });
  if (r.movie.feel) { if (pick) CD.push[config] = { ...pick, metric, feel: r.movie.feel }; else delete CD.push[config]; }
  bmDraw(); cdRoll();
}
function cdMovieBar(M) {
  if (M.busy) return h("div", { class: "hint" }, "Simulating this pose for the 3D view…");
  const seg = (key, list, say, tip) => h("span", { class: "seg small", title: tip }, ...list.map((v) => h("button", { class: M[key] === v ? "active" : "", onclick: () => { const on = !!M.timer; cdStop(); M[key] = v; bmDraw(); if (on) cdRoll(); else cdFrame(M.i); } }, say(v))));
  return h("div", { class: "cd-movie" }, h("div", {}, h("b", {}, "In the 3D view: "), `the blue see-through arm ${M.what}`),
    h("div", { class: "bm-bar" }, h("button", { class: "btn small primary", id: "cd-play", onclick: () => (M.timer ? cdStop() : cdRoll()) }, M.timer ? "■ Stop" : "▶ Play"),
      seg("speed", [...new Set([1, 0.25, 0.05, cdPace(M.metric)])].sort((x, y) => y - x), (v) => (v === 1 ? "real time" : `${v}×`), "how fast it is shown"), seg("mag", [1, 5], (v) => (v === 1 ? "true size" : "×5 motion"), "the motion made larger, from the pose where the test begins"),
      h("input", { type: "range", id: "cd-scrub", "aria-label": "moment", min: 0, max: M.t.length - 1, value: M.i, oninput: (e) => { cdStop(); cdFrame(+e.target.value); } }),
      ...cdOther(M),
      h("button", { class: "btn small ghost", title: "take the see-through arm out of the 3D view", onclick: () => { cdStop(); CD.movie = null; clearTimeout(CD.flush); CD.flush = null; CD.next = null; act("bench_ghost", {}); bmDraw(); } }, "Hide")),
    h("div", { class: "hint mono", id: "cd-now" }, cdNow(M)));
}
function cdOther(M) {   // the pose before and after, for hands without a mouse
  const r = M.k >= 0 && cdRun({ col: bmColumn({ config: M.config, batch: null }) }, M.bench), P = r ? r.poses.filter((p) => p.v[M.metric] && p.v[M.metric][1] != null) : [], i = P.findIndex((p) => p.k === M.k);
  return i < 0 ? [] : [[-1, "◀ pose"], [1, "pose ▶"]].map(([d, t]) => h("button", { class: "btn small ghost", title: `replay the ${d < 0 ? "previous" : "next"} simulated pose`, onclick: () => cdPlay(M.config, M.bench, P[(i + d + P.length) % P.length], M.metric) }, t));
}
function cdNow(M) {
  const F = Math.hypot(...M.force[M.i]), use = M.use[M.i], j = use.reduce((a, v, i) => (v != null && (a < 0 || v > use[a]) ? i : a), -1);
  return `${(1000 * M.t[M.i]).toFixed(0)} ms${M.t[M.i] < 0 ? " (before the test)" : ""} · force on the tool ${F.toFixed(F < 20 ? 1 : 0)} N${j >= 0 ? ` · joint ${j + 1} at ${(100 * use[j]).toFixed(0)} % of its peak torque` : ""}`;
}
function cdFrame(i) {
  const M = CD.movie; if (!M || M.busy) return;
  M.i = Math.max(0, Math.min(M.t.length - 1, i | 0));
  const s = $("#cd-scrub"), n = $("#cd-now"); if (s) s.value = M.i; if (n) n.textContent = cdNow(M);
  const z = Math.max(0, M.t.findIndex((t) => t >= 0)), grow = (x) => x[M.i].map((v, k) => x[z][k] + (M.i > z ? M.mag : 1) * (v - x[z][k])), F = Math.hypot(...M.force[M.i]);
  CD.next = { config: M.config, q: grow(M.q), tool: grow(M.tool), force: M.force[M.i], label: F > 0.5 ? `${M.mass ? `${bmFmt(M.mass)} kg: ` : ""}${F.toFixed(F < 20 ? 1 : 0)} N` : "", scale: /^push_/.test(M.metric || "") ? 0.04 : undefined };
  if (M.k === -1) document.querySelectorAll("[data-feel]").forEach((d) => { if (d.dataset.feel === M.config && d.cdNow) d.cdNow(F); });
  if (CD.flush) return;
  const send = () => { const d = CD.next; CD.next = null; CD.flush = null; if (d) { CD.flush = setTimeout(send, 60); act("bench_ghost", d); } };
  send();
}
function cdRoll() {   // again and again until Stop (two minutes at most)
  const M = CD.movie; if (!M || M.busy || M.timer) return;
  const T0 = M.t[0], T = M.t.at(-1) - T0, wait = 0.6; let from = performance.now() - (M.i >= M.t.length - 1 ? 0 : ((M.t[M.i] - T0) / M.speed) * 1000);
  M.timer = setInterval(() => {
    const s = (performance.now() - from) / 1000, one = T / M.speed + wait, t = T0 + Math.min(T, (s % one) * M.speed);
    if (s >= 120 && s % one >= one - wait) { cdFrame(M.t.length - 1); cdStop(); return; }
    let i = M.t.findIndex((x) => x >= t - 1e-9); cdFrame(i < 0 ? M.t.length - 1 : i);
  }, 40);
  const b = $("#cd-play"); if (b) b.textContent = "■ Stop";
}
function cdStop() { const M = CD.movie; if (M && M.timer) { clearInterval(M.timer); M.timer = null; } const b = $("#cd-play"); if (b) b.textContent = "▶ Play"; }

function cdNotes(have, b) {
  const N = have.flatMap((c) => (cdRun(c, b).notes || []).map((t) => [c, t]));
  return N.length ? h("div", { class: "cd-notes" }, ...N.map(([c, t]) => h("div", { class: "hint" }, h("span", { style: `color:${c.ink}` }, "● "), `${bmName(c.config)}: ${t}`))) : null;
}
