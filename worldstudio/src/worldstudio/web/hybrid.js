// The Control tab's Drive study card: the tip disturbance over sampled poses and directions (like the Load test's scan), and the runs kept in the
// workspace's report folder (reports/drive_study/<name>.json + .md) to load back and compare: all-QDD against QDD + stepper wrist, say.
// The sweep is the server's drive_sweep (robotnode/drive_arch.py: sweep) with the Drives card's values (armature, kp, friction, limits, drive masses)
// as what-ifs; the page keeps the summary and the hold curves, not the poses.
const HS = { dirs: { x: true, y: true, z: true, force: false }, samples: +(localStorage.getItem("ws.hs.samples") || 300), seed: 0, even: true, fmin: +(localStorage.getItem("ws.hs.fmin") || 10), fmax: +(localStorage.getItem("ws.hs.fmax") || 100), steps: +(localStorage.getItem("ws.hs.steps") || 10),
  cur: null, bd: null, accel: +(localStorage.getItem("ws.hs.accel") || 2), det: { noise: +(localStorage.getItem("ws.hs.dnoise") || 0.01), sigma: 3, unc: 0.3, speed: 0.5 }, rs: null, rsRatios: localStorage.getItem("ws.hs.rsr") || "5, 8, 15, 30, 50, 100", arch: { equal: false, T: 25, qdd: "cubemars_ak80_8_kv60", hi: "pololu_nema17_42x38_2267", ratio: 50, split: 3, prefix: "arch", msg: "" }, bd0: null, adv: false, bdPlane: "xz", bdWhat: "force", bdDrag: +(localStorage.getItem("ws.hs.bdDrag") || 0.02), bdSamples: +(localStorage.getItem("ws.hs.bdn") || 200), busy: false, runs: [], folder: "", pick: {}, loaded: {}, cmpDir: "z", name: "", note: "" };
const HS_INK = ["#2563eb", "#dc2626", "#16a34a", "#d97706", "#7c3aed", "#0891b2"];
const hsNum = (x, d = 3) => (x === null || x === undefined || !Number.isFinite(+x) ? "–" : String(Number(Number(x).toPrecision(d))));

function hsRobot() { return typeof mnRobotName === "function" ? mnRobotName() : null; }

// the Drives card's values per joint as the study sees them: the unsaved change over the file
function hsConfig(name) {
  const R = typeof robotCard === "function" ? robotCard(name) : null, A = R && R.actuator, ad = (typeof ACT !== "undefined" && ACT.draft[name]) || {};
  if (!A || !A.joints) return null;
  const per = (typeof ACTLIB !== "undefined" && ACTLIB.per[name]) || {}, lib = typeof ACTLIB !== "undefined" ? ACTLIB.lib : null;
  const eff = (k, i) => (ad[k] && ad[k][i] !== undefined ? Number(ad[k][i]) : (k === "drive_mass" || k === "urdf_drive_mass") ? (A[k] ? A[k][i] : null) : A.joints[i][k]);
  const lim = typeof sfLimits === "function" ? sfLimits(name, A.joints.length) : [];
  return A.joints.map((j, i) => {
    const p = per[i], m = p && lib ? lib.motors.find((x) => x.id === p.motor) : null;
    return { name: j.name, motor: m ? m.name : "", ratio: p ? p.n : (typeof driveParams === "function" ? driveParams(name, i).ratio : null), drive_mass: eff("drive_mass", i), urdf_drive_mass: eff("urdf_drive_mass", i),
      armature: eff("armature", i), friction: eff("friction", i), damping: eff("damping", i), kp: eff("kp", i), kd: eff("kd", i), peak: (lim[i] || {}).effort, rated: (lim[i] || {}).rated };
  });
}

async function hsRun() {
  const name = hsRobot(); if (!name || HS.busy) return;
  const R = typeof ltRobotCard === "function" ? ltRobotCard(name) : null, cfg = hsConfig(name);
  if (!R || !cfg) { toast("warn", "no actuator state for this robot yet"); return; }
  if (!DA.last) await daRun(true);
  HS.busy = true; hsDraw();
  try {
    const body = daBody(name); delete body.u;
    const push = daPush(), dirs = ["x", "y", "z"].filter((k) => HS.dirs[k]); if (HS.dirs.force && push.set) dirs.push(push.u.map((v) => Number(v.toFixed(4))));
    if (!dirs.length) { toast("warn", "pick a direction"); return; }
    const fs = Array.from({ length: Math.max(2, HS.steps) }, (_, k) => HS.fmin + (HS.fmax - HS.fmin) * k / (Math.max(2, HS.steps) - 1));
    const lim = (k) => cfg.map((c) => (c[k] > 0 ? c[k] : null));
    const r = await act("drive_sweep", { ...body, dirs, forces: fs, samples: HS.samples, seed: HS.seed, even: HS.even, ranges: typeof ltRanges === "function" ? ltRanges(R, name) : undefined,
      friction: cfg.map((c) => c.friction || 0), rated: lim("rated"), peak: lim("peak"), accels: HS.accel > 0 ? [HS.accel] : [] });
    if (!r || r.ok === false || !r.summary) return;
    const rr = DA.last, drv = cfg.reduce((a, c) => a + (c.drive_mass || 0), 0), dd = cfg.reduce((a, c) => a + ((c.drive_mass || 0) - (c.urdf_drive_mass || 0)), 0);
    HS.cur = { robot: name, joints: cfg, sweep: { dirs: r.dirs, poses: r.poses, summary: r.summary, levels: r.levels, ranges: r.ranges, colliding: r.colliding, samples: HS.samples, even: HS.even },
      head: { tip_mass: rr.mass.total, links_mass: rr.mass.links, rotor_share: rr.mass.rotor_share, give_mm_per_n: rr.compliance.give_mm_per_n, drive_mass_total: drv, drive_mass_change: dd, masses_applied: !!body.drive_mass },
      push: { dir: push.u, force: push.f, set: push.set }, q: rr.q, forces: fs };
  } finally { HS.busy = false; hsDraw(); }
}

function hsMarkdown(run) {
  const s = run.sweep, L = [`# Drive study: ${run.name || ""}`, "", run.note ? run.note + "\n" : "", `Robot ${run.robot}, ${s.poses} sampled poses${s.even ? " (even over reach and height)" : ""}.`, "",
    "## Drives", "", "| joint | motor | ratio | drive kg | URDF kg | armature | friction | kp | kd | rated | peak |", "|---|---|---|---|---|---|---|---|---|---|---|",
    ...run.joints.map((c) => `| ${c.name} | ${c.motor || ""} | ${hsNum(c.ratio)} | ${hsNum(c.drive_mass)} | ${hsNum(c.urdf_drive_mass)} | ${hsNum(c.armature)} | ${hsNum(c.friction)} | ${hsNum(c.kp)} | ${hsNum(c.kd)} | ${hsNum(c.rated)} | ${hsNum(c.peak)} |`),
    "", `Drive mass ${hsNum(run.head.drive_mass_total)} kg (${run.head.drive_mass_change >= 0 ? "+" : ""}${hsNum(run.head.drive_mass_change)} kg against the URDF). At the arm's pose: tip mass ${hsNum(run.head.tip_mass)} kg (links ${hsNum(run.head.links_mass)}, rotors ${hsNum(100 * (run.head.rotor_share || 0), 3)} %), give ${hsNum(run.head.give_mm_per_n)} mm/N.`,
    "", "## Over the poses (median, 10-90 %)", "", "| direction | tip mass kg | rotor share | give mm/N | breakaway N | holds N (rated) | holds N (peak) |", "|---|---|---|---|---|---|---|"];
  const q = (p, f = (v) => v) => (p && p.n ? `${hsNum(f(p.median))} (${hsNum(f(p.p10))}-${hsNum(f(p.p90))})` : "–");
  s.summary.forEach((d) => L.push(`| ${d.dir} | ${q(d.mass)} | ${q(d.rotor_share, (v) => 100 * v)} % | ${q(d.give_mm_per_n)} | ${q(d.f_break)} | ${q(d.cap_rated)} | ${q(d.cap_peak)} |`));
  if (run.backdrive && run.backdrive.force && run.backdrive.force.easiest) {
    const b = run.backdrive, v = (x) => `${hsNum(x.value)} (${x.dir.map((d) => hsNum(d, 2)).join(", ")}, ${x.joint})`;
    L.push("", "## Back-drive by direction (drives unpowered or zero-torque: output friction + motor drag × ratio, over the efficiency)", "", "| | easiest | hardest | median | hardest / easiest |", "|---|---|---|---|---|",
      `| push, N | ${v(b.force.easiest)} | ${v(b.force.hardest)} | ${hsNum(b.force.median)} | ${hsNum(b.force.anisotropy)} |`, `| moment, N m | ${v(b.moment.easiest)} | ${v(b.moment.hardest)} | ${hsNum(b.moment.median)} | ${hsNum(b.moment.anisotropy)} |`);
    if (b.detect) L.push(`| push the torque monitor sees, N | ${v(b.detect.force.easiest)} | ${v(b.detect.force.hardest)} | ${hsNum(b.detect.force.median)} | ${hsNum(b.detect.force.anisotropy)} |`, `| moment the monitor sees, N m | ${v(b.detect.moment.easiest)} | ${v(b.detect.moment.hardest)} | ${hsNum(b.detect.moment.median)} | ${hsNum(b.detect.moment.anisotropy)} |`, "", "The monitor's threshold per joint (N m at the output): " + b.detect.threshold.map((t, i) => `${b.joints[i]} ${hsNum(t)}`).join(", ") + ".");
    if (b.impact) L.push("", `Contact at ${hsNum(b.impact.speed)} m/s before any stop can act: ${hsNum(b.impact.min)}–${hsNum(b.impact.max)} N (median ${hsNum(b.impact.median)}).`);
  }
  return L.join("\n");
}

function hsCurve(runs, dir, width = 440) {   // the share of poses that hold a push of F: rated (solid) and peak (dashed), the worse sense of the push
  const W = width, H = 130, x0 = 30, x1 = W - 6, y0 = 8, y1 = H - 18, ns = "http://www.w3.org/2000/svg";
  const mk = (tag, a, text) => { const e = document.createElementNS(ns, tag); for (const k in a) e.setAttribute(k, a[k]); if (text) e.textContent = text; return e; };
  const all = runs.flatMap((r) => r.sweep.levels.map((l) => l.F)), fa = Math.min(...all), fb = Math.max(...all), X = (f) => x0 + (f - fa) / Math.max(fb - fa, 1e-9) * (x1 - x0), Y = (v) => y1 - v * (y1 - y0);
  const svg = mk("svg", { viewBox: `0 0 ${W} ${H}`, width: "100%", style: "display:block" });
  [0, 0.5, 1].forEach((f) => svg.append(mk("line", { x1: x0, x2: x1, y1: Y(f), y2: Y(f), stroke: "currentColor", opacity: ".15" }), mk("text", { x: x0 - 3, y: Y(f) + 3, "text-anchor": "end", "font-size": 9, fill: "currentColor" }, Math.round(f * 100) + "%")));
  [0, 0.5, 1].forEach((f) => svg.append(mk("text", { x: x0 + f * (x1 - x0), y: H - 4, "text-anchor": f === 0 ? "start" : f === 1 ? "end" : "middle", "font-size": 9, fill: "currentColor" }, hsNum(fa + f * (fb - fa), 3) + (f === 1 ? " N" : ""))));
  runs.forEach((r, k) => {
    const ink = HS_INK[k % HS_INK.length];
    for (const [key, dash] of [["ok_rated", ""], ["ok_peak", "4 3"]]) {
      const byF = new Map(); r.sweep.levels.filter((l) => l.dir === dir).forEach((l) => byF.set(l.F, Math.min(byF.has(l.F) ? byF.get(l.F) : 1, l[key])));
      const pts = [...byF.entries()].sort((a, b) => a[0] - b[0]).map(([f, v]) => `${X(f).toFixed(1)},${Y(v).toFixed(1)}`);
      if (pts.length > 1) svg.append(mk("polyline", { points: pts.join(" "), fill: "none", stroke: ink, "stroke-width": 1.6, "stroke-dasharray": dash }));
    }
  });
  return svg;
}

function hsSummaryTable(run) {
  const q = (p, f = (v) => v) => (p && p.n ? `${hsNum(f(p.median))}  (${hsNum(f(p.p10))}–${hsNum(f(p.p90))})` : "–");
  return h("table", { class: "t compact" },
    h("tr", {}, ...[["direction", ""], ["tip mass kg", "apparent mass along the push, links and rotors: median (10–90 %) over the poses"], ["rotor share %", "the part of it the rotors add"], ["give mm/N", "how far the tip gives per newton"],
      ["breakaway N", "the push that moves the arm through the gearing: min over joints of friction / torque per N"], ["holds N (rated)", "the push the arm holds within the rated torques, against its own weight (the worse sense)"], ["holds N (peak)", "the same within the peak torques"], ...(run.sweep.summary[0] && run.sweep.summary[0].dyn ? [[`payload kg @ ${Object.keys(run.sweep.summary[0].dyn)[0]} m/s² (rated)`, "the heaviest tip payload the rated torques carry while the tip accelerates this hard along the direction (the worse sense), with the arm's own weight, its inertia and the rotors' reflected inertia"], ["(peak)", "the same within the peak torques"]] : [])].map(([x, tip]) => h("th", { title: tip }, x))),
    ...run.sweep.summary.map((d) => h("tr", {}, h("td", {}, d.dir), h("td", { class: "mono" }, q(d.mass)), h("td", { class: "mono" }, q(d.rotor_share, (v) => 100 * v)), h("td", { class: "mono" }, q(d.give_mm_per_n)), h("td", { class: "mono" }, q(d.f_break)),
      h("td", { class: "mono" }, q(d.cap_rated)), h("td", { class: "mono" }, q(d.cap_peak)),
      ...(d.dyn ? (([a, v]) => [h("td", { class: "mono" }, q(v.rated)), h("td", { class: "mono" }, q(v.peak))])(Object.entries(d.dyn)[0]) : []))));
}

const hsMetrics = (run) => {   // the compare table's rows: name -> value
  const m = { "drive mass kg": run.head.drive_mass_total, "mass vs URDF kg": run.head.drive_mass_change, "tip mass kg (pose)": run.head.tip_mass, "rotor share % (pose)": 100 * (run.head.rotor_share || 0), "give mm/N (pose)": run.head.give_mm_per_n };
  run.sweep.summary.forEach((d) => { m[`${d.dir}: tip mass kg`] = d.mass.median; m[`${d.dir}: rotor share %`] = d.rotor_share.n ? 100 * d.rotor_share.median : null; m[`${d.dir}: give mm/N`] = d.give_mm_per_n.median; m[`${d.dir}: breakaway N`] = d.f_break.median;
    m[`${d.dir}: holds N rated`] = d.cap_rated.median; m[`${d.dir}: holds N peak`] = d.cap_peak.median; m[`${d.dir}: holds N rated, worst pose`] = d.cap_rated.min;
    if (d.dyn) for (const [a, v] of Object.entries(d.dyn)) { m[`${d.dir}: payload kg @${a} m/s² rated`] = v.rated.median; m[`${d.dir}: payload kg @${a} m/s² peak`] = v.peak.median; m[`${d.dir}: payload kg @${a} m/s² peak, 90 %`] = v.peak.p10; m[`${d.dir}: payload kg @${a} m/s² rated, worst pose`] = v.rated.min; } });
  const b = run.backdrive;
  if (b) {
    for (const [side, unit] of [["force", "N"], ["moment", "N m"]]) { const x = b[side]; if (!x || !x.easiest) continue;
      m[`back-drive ${side}: easiest ${unit}`] = x.easiest.value; m[`back-drive ${side}: hardest ${unit}`] = x.hardest.value; m[`back-drive ${side}: median ${unit}`] = x.median; m[`back-drive ${side}: hardest / easiest`] = x.anisotropy; }
    if (b.detect) for (const [side, unit] of [["force", "N"], ["moment", "N m"]]) { const x = b.detect[side]; if (x && x.easiest) { m[`monitor sees ${side}: easiest ${unit}`] = x.easiest.value; m[`monitor sees ${side}: hardest ${unit}`] = x.hardest.value; } }
    if (b.impact) { m[`contact force N at ${b.impact.speed} m/s (median over directions)`] = b.impact.median; m[`contact force N at ${b.impact.speed} m/s (worst direction)`] = b.impact.max; }
    if (b.mass && b.mass.min !== undefined) { m["tip mass min kg (all directions)"] = b.mass.min; m["tip mass max kg (all directions)"] = b.mass.max; }
    const P = b.poses, med = (x) => (x && x.n ? x.median : null);      // over the sampled poses: what the study report uses
    if (P && P.force) { m["poses: easiest push N"] = med(P.force.easiest); m["poses: hardest push N"] = med(P.force.hardest); m["poses: hardest twist N m"] = med(P.moment && P.moment.hardest);
      if (P.detect) { m["poses: monitor push N"] = med(P.detect.force && P.detect.force.hardest); m["poses: monitor twist N m"] = med(P.detect.moment && P.detect.moment.hardest); } }
  }
  return m;
};

function hsApply(run) {   // a kept run's drives back into the Drives card as changes
  const name = hsRobot(), d = (ACT.draft[name] = ACT.draft[name] || {});
  run.joints.forEach((c, i) => { for (const k of ["armature", "friction", "damping", "kp", "kd", "drive_mass", "urdf_drive_mass"]) if (c[k] !== null && c[k] !== undefined) (d[k] = d[k] || {})[i] = c[k]; });
  if (typeof actRedraw === "function") actRedraw();
  if (typeof daRun === "function") daRun(true);
  toast("info", `${run.name}: the drives are in the Drives card as changes: review, then Save`);
}

async function hsList() { const r = await act("study_list"); if (r && r.runs) { HS.runs = r.runs; HS.folder = r.folder; } hsDraw(); }
async function hsLoad(id) { if (HS.loaded[id]) return HS.loaded[id]; const r = await act("study_load", { id }); if (r && r.run) HS.loaded[id] = r.run; return HS.loaded[id]; }

function hsDraw() {
  const body = $("#hs-body"); if (!body) return;
  const name = hsRobot();
  const num = (key, label, props = {}) => h("span", {}, h("span", { class: "hint" }, label + " "), h("input", { class: "num tiny", type: "number", step: "any", value: String(HS[key]), ...props, onchange: (ev) => { HS[key] = Number(ev.target.value); if (key !== "seed") localStorage.setItem("ws.hs." + (key === "bdSamples" ? "bdn" : key === "bdDrag" ? "bdDrag" : key), HS[key]); } }));
  const numD = (key, label) => h("span", {}, h("span", { class: "hint" }, label + " "), h("input", { class: "num tiny", type: "number", step: "any", min: "0", value: String(HS.det[key]), onchange: (ev) => { HS.det[key] = Number(ev.target.value); if (key === "noise") localStorage.setItem("ws.hs.dnoise", HS.det[key]); } }));
  const dir = (k, t) => h("label", { class: "inline" }, h("input", { type: "checkbox", checked: HS.dirs[k], onchange: (ev) => { HS.dirs[k] = ev.target.checked; } }), " " + t + " ");
  const parts = [h("div", { class: "hint" }, "the tip disturbance over poses sampled like the Load test's (the joint ranges are the Load test's), with the Drives card's values and drive masses as they stand (saved or not)."),
    h("div", { class: "row-actions" }, num("samples", "poses", { min: "100", max: "2000", step: "50" }), num("seed", "seed", { step: "1" }),
      h("label", { class: "inline" }, h("input", { type: "checkbox", checked: HS.even, onchange: (ev) => { HS.even = ev.target.checked; } }), " even over reach and height"),
      h("span", { class: "hint" }, "push along "), dir("x", "x"), dir("y", "y"), dir("z", "z"), dir("force", "the Disturb card's force")),
    h("div", { class: "row-actions" }, num("fmin", "push from", { min: "0" }), num("fmax", "to", { min: "0" }), h("span", { class: "hint" }, "N in"), num("steps", "", { min: "2", max: "40", step: "1" }), h("span", { class: "hint" }, "levels"), num("accel", "dynamic payload at m/s² (0: off)", { min: "0", step: "0.5" }),
      h("button", { class: "btn small primary", disabled: HS.busy || !name, onclick: hsRun }, HS.busy ? "Running…" : "Run sweep"))];
  const c = HS.cur;
  if (c) {
    const dirs = c.sweep.dirs;
    parts.push(h("div", { class: "hint" }, `${c.sweep.poses} poses${c.sweep.colliding ? `, ${c.sweep.colliding} in collision left out` : ""} · drive mass ${hsNum(c.head.drive_mass_total)} kg (${c.head.drive_mass_change >= 0 ? "+" : ""}${hsNum(c.head.drive_mass_change)} kg against the URDF)`), hsSummaryTable(c));
    const sel = h("select", { class: "text", onchange: (ev) => { HS.cmpDir = ev.target.value; hsDraw(); } }, ...dirs.map((d) => h("option", { value: d, ...(d === HS.cmpDir ? { selected: "" } : {}) }, d)));
    if (!dirs.includes(HS.cmpDir)) HS.cmpDir = dirs[0];
    parts.push(h("div", { class: "hint" }, "share of the poses that hold a push of this size along ", sel, " (solid: within rated torques, dashed: within peak)"), hsCurve([c], HS.cmpDir));
    parts.push(h("div", { class: "row-actions" }, h("input", { class: "text", placeholder: "name of the run", value: HS.name, style: "max-width:14em", oninput: (ev) => { HS.name = ev.target.value; } }),
      h("input", { class: "text", placeholder: "note", value: HS.note, style: "max-width:18em", oninput: (ev) => { HS.note = ev.target.value; } }),
      h("button", { class: "btn small", title: "keep this run's drives, summary and curves in the workspace's report folder", onclick: async () => {
        if (!HS.name.trim()) { toast("warn", "name the run"); return; }
        const run = { ...c, backdrive: HS.bd && HS.bd.robot === c.robot ? HS.bd : undefined, note: HS.note, name: HS.name.trim() }, r = await act("study_save", { name: run.name, run, markdown: hsMarkdown(run) });
        if (r && r.id) { toast("ok", `kept as ${r.id} in ${r.folder}`); delete HS.loaded[r.id]; hsList(); } } }, "Keep run")));
  }
  parts.splice(1, 0, hsRatioPanel(name));
  parts.push(h("div", { class: "card-title", style: "margin-top:8px" }, "Back-drive by direction ", h("span", { class: "hint" }, "what moves the tip, and from which way, with the drives unpowered or at zero torque (output friction + the motor drag × ratio, over the efficiency)")),
    h("div", { class: "row-actions" }, h("span", { class: "hint", title: "safety stop while moving: a push shows as extra torque (current); the monitor sees it when it exceeds sigma x the motor-side current noise seen through the ratio, plus the share of the joint's back-drive torque its friction model does not know" }, "torque monitor:"), numD("noise", "noise N m at the rotor"), numD("sigma", "σ"), numD("unc", "friction unknown"), numD("speed", "tip speed m/s")),
    h("div", { class: "row-actions" }, num("bdDrag", "motor drag N m (cogging, bearings; an estimate)", { min: "0", step: "0.005" }), num("bdSamples", "poses for the spread", { min: "0", max: "1000", step: "50" }), h("button", { class: "btn small primary", disabled: HS.busy || !name, onclick: hsBackdrive, title: "at the arm's pose now (the map), and over sampled poses (the spread)" }, HS.busy ? "Working…" : "Map the back-drive")),
    HS.bd ? hsBackdriveDraw() : h("div", { class: "hint" }, "the push, and the moment, that first moves the arm through its drives, along each direction: an all-QDD arm gives at every direction; a geared wrist shows where it does not."));
  // the kept runs
  const picked = HS.runs.filter((r) => HS.pick[r.id]);
  parts.push(h("div", { class: "card-title", style: "margin-top:8px" }, "Kept runs ", h("span", { class: "hint" }, HS.folder ? `folder: ${HS.folder}` : ""), h("span", { class: "quick" }, h("button", { class: "btn small", onclick: hsList }, "Refresh"))));
  if (!HS.runs.length) parts.push(h("div", { class: "hint" }, "none yet: run a sweep and keep it; change the drives and run again, then compare."));
  else parts.push(h("table", { class: "t compact" }, h("tr", {}, ...["", "run", "robot", "when", "note", ""].map((x) => h("th", {}, x))),
    ...HS.runs.map((r) => h("tr", {}, h("td", {}, h("input", { type: "checkbox", checked: !!HS.pick[r.id], onchange: (ev) => { HS.pick[r.id] = ev.target.checked; hsDraw(); } })), h("td", { title: r.id }, r.name), h("td", {}, r.robot || ""), h("td", { class: "mono" }, r.time || ""), h("td", {}, r.note || ""),
      h("td", {}, h("button", { class: "btn small ghost", title: "put this run's drives into the Drives card", onclick: async () => { const run = await hsLoad(r.id); if (run) hsApply(run); } }, "Use drives"), " ",
        h("button", { class: "btn small ghost", onclick: async () => { if (!confirm(`delete the run ${r.name}?`)) return; await act("study_delete", { id: r.id }); delete HS.pick[r.id]; delete HS.loaded[r.id]; hsList(); } }, "Delete"))))));
  if (picked.length) {
    Promise.all(picked.map((r) => hsLoad(r.id))).then((runs) => {
      runs = runs.filter(Boolean); const host = $("#hs-cmp"); if (!host || !runs.length) return;
      const ms = runs.map(hsMetrics), keys = [...new Set(ms.flatMap((m) => Object.keys(m)))];
      const dirs = runs[0].sweep.dirs; if (!dirs.includes(HS.cmpDir)) HS.cmpDir = dirs[0];
      host.replaceChildren(h("table", { class: "t compact" }, h("tr", {}, h("th", {}, "metric"), ...runs.map((r, k) => h("th", { style: `color:${HS_INK[k % HS_INK.length]}` }, "● " + r.name))),
        ...keys.map((k) => h("tr", {}, h("td", {}, k), ...ms.map((m, i) => { const v = m[k], b = ms[0][k], dv = i && !k.includes("vs URDF") && Number.isFinite(v) && Number.isFinite(b) && Math.abs(b) > 1e-12 ? (v - b) / Math.abs(b) * 100 : null;
          return h("td", { class: "mono", title: dv === null ? "" : `${dv >= 0 ? "+" : ""}${dv.toFixed(1)} % against the first` }, hsNum(v), dv === null ? "" : h("span", { class: "hint" }, `  ${dv >= 0 ? "+" : ""}${dv.toFixed(0)} %`)); })))),
        h("div", { class: "hint" }, "share of the poses holding a push along ", h("b", {}, HS.cmpDir), " (solid rated, dashed peak; one colour a run)"), hsCurve(runs, HS.cmpDir));
    });
    parts.push(h("div", { id: "hs-cmp" }, h("div", { class: "hint" }, "loading the runs…")));
  }
  const top = [h("div", { class: "hs-intro" }, h("b", {}, "Do this robot's drives suit the work? "), "Payload over the reach, push-back by hand, and the force before its torque monitor stops it, for the robot and for drive swaps you try."),
    hsRobotPanel(name), h("div", { id: "hs-score" })];
  body.replaceChildren(...top, h("details", { class: "hs-more", ...(HS.adv ? { open: "" } : {}), ontoggle: (ev) => { HS.adv = ev.target.open; } }, h("summary", {}, "More tools ", h("span", { class: "hint" }, "one arm's payload sweep · back-drive by direction · gear-ratio sweep · kept runs")), ...parts));
  if (picked.length) hsScoreFill(picked);
}

document.addEventListener("DOMContentLoaded", () => { hsDraw(); hsList();
  // the card is drawn before the studio's state names a robot, and the robot can change: redraw when the robot or its drives arrive
  let sig = "";
  setInterval(() => { const n = hsRobot(), s2 = `${n}|${n && hsConfig(n) ? "cfg" : ""}|${typeof ACTLIB !== "undefined" && ACTLIB.lib ? "lib" : ""}`;
    if (s2 !== sig && !HS.busy && !(document.activeElement && document.activeElement.closest && document.activeElement.closest("#hs-body"))) { sig = s2; hsDraw(); } }, 1000); });

// ---- back-drive by direction: what moves the tip, and from which direction, with the drives unpowered (or powered at zero torque) ----
async function hsBackdrive() {
  const name = hsRobot(), cfg = name && hsConfig(name); if (!cfg || HS.busy) return;
  const R = typeof ltRobotCard === "function" ? ltRobotCard(name) : null;
  if (!DA.last) await daRun(true);
  HS.busy = true; hsDraw();
  try {
    const body = daBody(name); delete body.u; delete body.stiffness;
    const r = await act("drive_backdrive", { ...body, friction: cfg.map((c) => c.friction || 0), ratio: cfg.map((c) => (c.ratio > 0 ? c.ratio : 1)), efficiency: cfg.map((c, i) => { const p = typeof driveParams === "function" ? driveParams(name, i) : {}; return p.efficiency > 0 ? p.efficiency : 1; }), rotor_drag: HS.bdDrag, detect: { noise: HS.det.noise, sigma: HS.det.sigma, unc: HS.det.unc }, speed: HS.det.speed, samples: HS.bdSamples > 1 ? HS.bdSamples : 0, ranges: R && typeof ltRanges === "function" ? ltRanges(R, name) : undefined, even: HS.even, n: 600 });
    HS.bdChk = cfg.map((c, i) => { const p = ACTLIB && ACTLIB.per[name] && ACTLIB.per[name][i], m = p && ACTLIB.lib ? ACTLIB.lib.motors.find((x) => x.id === p.motor) : null, jm = m && m.rotor_inertia, n = c.ratio > 0 ? c.ratio : null;
      if (!(jm > 0 && n && c.armature > 0)) return null; const want = jm * n * n, f = c.armature / want; return f > 1.5 || f < 0.67 ? `${c.name}: armature ${hsNum(c.armature)} vs Jm·N² = ${hsNum(want)} (${hsNum(f, 2)}×)` : null; });
    if (r && r.force) HS.bd = { ...r, robot: name };
  } finally { HS.busy = false; hsDraw(); }
}

function hsPolar(curves, plane, what, size = 230) {   // radius: the push (N), moment (N m) or apparent mass (kg) along each direction of a plane; dots coloured by the joint that gives first
  const W = size, H = size, cx = W / 2, cy = H / 2, R = size / 2 - 22, ns = "http://www.w3.org/2000/svg";
  const mk = (tag, a, text) => { const e = document.createElementNS(ns, tag); for (const k in a) e.setAttribute(k, a[k]); if (text) e.textContent = text; return e; };
  const val = (c, i) => { const v = c.planes[plane][what][i]; return v === null || v === undefined ? Infinity : v; };
  const all = curves.flatMap((c) => c.planes[plane][what].map((_, i) => val(c, i))).filter(Number.isFinite).sort((a, b) => a - b);
  const cap = all.length ? Math.max(all[Math.floor(all.length * 0.5)] * 3, all[0] * 1.5, 1e-9) : 1;
  const svg = mk("svg", { viewBox: `0 0 ${W} ${H}`, width: String(size), style: "display:block" });
  const unit = what === "force" ? "N" : what === "moment" ? "N m" : "kg";
  [0.25, 0.5, 0.75, 1].forEach((f) => svg.append(mk("circle", { cx, cy, r: R * f, fill: "none", stroke: "currentColor", opacity: ".15" }), mk("text", { x: cx + 2, y: cy - R * f - 1, "font-size": 8, fill: "currentColor" }, hsNum(cap * f, 2) + (f === 1 ? " " + unit : ""))));
  svg.append(mk("line", { x1: cx - R, x2: cx + R, y1: cy, y2: cy, stroke: "currentColor", opacity: ".2" }), mk("line", { x1: cx, x2: cx, y1: cy - R, y2: cy + R, stroke: "currentColor", opacity: ".2" }),
    mk("text", { x: cx + R + 2, y: cy + 3, "font-size": 10, fill: "currentColor" }, plane[0]), mk("text", { x: cx - 3, y: cy - R - 6, "font-size": 10, fill: "currentColor" }, plane[1]));
  curves.forEach((c, k) => {
    const P = c.planes[plane], ink = curves.length > 1 ? HS_INK[k % HS_INK.length] : "#2563eb", pts = P.angle.map((a, i) => { const v = Math.min(val(c, i), cap), r = R * v / cap; return [cx + r * Math.cos(a), cy - r * Math.sin(a), val(c, i) > cap]; });
    svg.append(mk("polygon", { points: pts.map((p) => p[0].toFixed(1) + "," + p[1].toFixed(1)).join(" "), fill: ink, "fill-opacity": ".08", stroke: ink, "stroke-width": 1.4 }));
    if (curves.length === 1 && what !== "mass") pts.forEach((p, i) => svg.append(mk("circle", { cx: p[0], cy: p[1], r: 2.6, fill: p[2] ? "none" : JM_INK[(P[what === "force" ? "joint" : "mjoint"][i]) % JM_INK.length], stroke: JM_INK[(P[what === "force" ? "joint" : "mjoint"][i]) % JM_INK.length], "stroke-width": 1 })));
  });
  return svg;
}

function hsBackdriveDraw() {
  const b = HS.bd;
  if (!b) return h("div", { class: "hint" }, "no map yet");
  const side = (key, unit, label, src = b) => { const x = src[key]; if (!x || !x.easiest) return null; const v = (e) => `${hsNum(e.value)} ${unit} along [${e.dir.map((d) => hsNum(d, 2)).join(", ")}], ${e.joint} gives`;
    return h("tr", {}, h("td", {}, label), h("td", { class: "mono" }, v(x.easiest)), h("td", { class: "mono" }, v(x.hardest)), h("td", { class: "mono" }, hsNum(x.median)), h("td", { class: "mono" }, x.anisotropy === null ? "–" : hsNum(x.anisotropy, 3) + " ×"),
      h("td", { class: "mono", title: "the share of directions in which each joint is the one that gives first" }, Object.entries(x.by_joint).map(([j, f]) => `${j} ${Math.round(f * 100)} %`).join(", "))); };
  const jt = h("div", { class: "hint", title: "friction at the output, then what the joint takes to turn from outside: (friction + ratio × motor drag) / efficiency" }, "turns from outside at: ", b.joints.map((j, i) => `${j} ${hsNum(b.breakaway_torque[i])} N m (friction ${hsNum(b.output_friction[i])})`).join(" · "));
  const ms = b.mass && b.mass.min !== undefined ? h("div", { class: "hint", title: "the tip's apparent mass along a direction, with the rotors (armature = Jm N²) and without: what the armature adds to the feel of an impact" },
    `tip mass ${hsNum(b.mass.links_min)}–${hsNum(b.mass.links_max)} kg from the links alone, ${hsNum(b.mass.min)}–${hsNum(b.mass.max)} kg with the rotors; the rotors are ${Math.round(b.mass.rotor_share_median * 100)} % of it (up to ${Math.round(b.mass.rotor_share_max * 100)} %)`) : null;
  const ar = (HS.bdChk || []).filter(Boolean);
  const chk = ar.length ? h("div", { class: "hint warn" }, "armature vs the motor: ", ar.join("; ")) : null;
  const im = b.impact ? h("div", { class: "hint", title: "a transient contact with a hand at this tip speed, before anything can react (ISO/TS 15066 Annex A): F = v √(k μ), μ = (1/m_robot + 1/m_hand)⁻¹, m_robot the tip's apparent mass with the rotors along the motion, a hand 75 N/mm and 0.6 kg" },
    `contact at ${hsNum(b.impact.speed)} m/s: ${hsNum(b.impact.min)}–${hsNum(b.impact.max)} N (median ${hsNum(b.impact.median)}) before any stop can act`) : null;
  const th = (k) => Object.entries(b[k].above || {}).map(([t, f]) => `> ${t}: ${Math.round(f * 100)} %`).join("   ");
  const kept = HS.runs.filter((r) => HS.pick[r.id]).map((r) => HS.loaded[r.id]).filter((r) => r && r.backdrive);
  const curves = [b, ...kept.map((r) => r.backdrive)];
  const tabs = h("span", { class: "seg small" }, ...["xz", "xy", "yz"].map((p) => h("button", { class: HS.bdPlane === p ? "active" : "", onclick: () => { HS.bdPlane = p; hsDraw(); } }, p)));
  const what = h("span", { class: "seg small" }, ...[["force", "push N"], ["moment", "moment N m"], ["mass", "tip mass kg"]].map(([k, t]) => h("button", { class: HS.bdWhat === k ? "active" : "", onclick: () => { HS.bdWhat = k; hsDraw(); } }, t)));
  const parts = [jt, ms, chk, im, h("table", { class: "t compact" }, h("tr", {}, ...["", "easiest direction", "hardest direction", "median", "hardest / easiest", "gives first"].map((x) => h("th", {}, x))), side("force", "N", "push"), side("moment", "N m", "moment"),
      b.detect ? side("force", "N", "push the monitor sees", b.detect) : null, b.detect ? side("moment", "N m", "moment the monitor sees", b.detect) : null),
    h("div", { class: "hint" }, "directions needing more than: push ", th("force"), " · moment ", th("moment")),
    h("div", { class: "row-actions" }, h("span", { class: "hint" }, "directions in the plane"), tabs, what, h("span", { class: "hint" }, curves.length > 1 ? "blue: now; other colours: the ticked runs" : "dots: the joint that gives first (open: past the plot's edge)")),
    h("div", { style: "display:flex;gap:10px;align-items:flex-start;flex-wrap:wrap" }, hsPolar(curves, HS.bdPlane, HS.bdWhat),
      curves.length > 1 || HS.bdWhat === "mass" ? null : h("div", { class: "hint" }, ...b.joints.map((j, i) => h("div", { style: `color:${JM_INK[i % JM_INK.length]}` }, "● " + j))))];
  if (b.poses) {
    const q = (p) => (p && p.n ? `${hsNum(p.median)} (${hsNum(p.p10)}–${hsNum(p.p90)})` : "–");
    parts.push(h("div", { class: "hint" }, `over ${b.poses.n} poses (median, 10–90 %):`), h("table", { class: "t compact" }, h("tr", {}, ...["", "easiest", "hardest", "hardest / easiest"].map((x) => h("th", {}, x))),
      h("tr", {}, h("td", {}, "push N"), h("td", { class: "mono" }, q(b.poses.force.easiest)), h("td", { class: "mono" }, q(b.poses.force.hardest)), h("td", { class: "mono" }, q(b.poses.force.anisotropy))),
      h("tr", {}, h("td", {}, "moment N m"), h("td", { class: "mono" }, q(b.poses.moment.easiest)), h("td", { class: "mono" }, q(b.poses.moment.hardest)), h("td", { class: "mono" }, q(b.poses.moment.anisotropy)))));
  }
  return h("div", {}, ...parts);
}


// ---- three architectures side by side: all QDD, all high-ratio motors, hybrid (the first joints QDD, the rest high-ratio) ----
const HS_ARCHS = [["all_qdd", "All QDD"], ["hybrid", "Hybrid"], ["all_high_ratio", "All high-ratio"]];
const HS_ARCH_INK = { all_qdd: "#0072B2", hybrid: "#E69F00", all_high_ratio: "#009E73" };   // the study report's colours (colour-blind safe)
const hsKind = (r) => { const n = String((r && r.name) || ""); return n.startsWith("all_qdd") ? "all_qdd" : n.startsWith("all_high_ratio") ? "all_high_ratio" : n.startsWith("hybrid") ? "hybrid" : null; };
const hsInk = (r, k) => HS_ARCH_INK[hsKind(r)] || HS_INK[k % HS_INK.length];

function hsRatioPanel(name) {
  const L = typeof ACTLIB !== "undefined" ? ACTLIB.lib : null;
  if (!L) return h("div", {});
  const a = HS.arch, r = HS.rs;
  const fm = (p) => (p && p.n ? `${hsNum(p.median)}` : "–");
  const rowOf = (x) => h("tr", {}, h("td", { class: "mono" }, hsNum(x.ratio)), h("td", { class: "mono" }, hsNum(x.armature)), h("td", { class: "mono" }, hsNum(x.friction)), h("td", { class: "mono" }, hsNum(x.breakaway_torque)),
    h("td", { class: "mono" }, fm(x.push_easiest)), h("td", { class: "mono" }, fm(x.moment_hardest)), h("td", { class: "mono" }, fm(x.detect_push)), h("td", { class: "mono" }, fm(x.detect_moment)),
    h("td", { class: "mono" }, `${Math.round(100 * (x.rotor_share.median || 0))} %`), h("td", { class: "mono" }, fm(x.dyn_rated)), h("td", { class: "mono" }, fm(x.dyn_peak)), h("td", { class: "mono" }, fm(x.hold_rated)));
  return h("div", { class: "hs-ratio" }, h("div", { class: "card-title", style: "margin-top:8px" }, "Gear ratio sweep ", h("span", { class: "hint" }, "one motor behind several ratios on some joints, the output ratings held: reflected inertia Jm N², friction, back-drive, the torque monitor, dynamic payload")),
    h("div", { class: "row-actions" }, h("span", { class: "hint" }, "motor"), h("select", { class: "text", style: "max-width:13em", onchange: (ev) => { a.hi = ev.target.value; } }, ...L.motors.map((m) => h("option", { value: m.id, ...(m.id === a.hi ? { selected: "" } : {}) }, m.name))),
      h("span", { class: "hint" }, "ratios"), h("input", { class: "text", style: "max-width:12em", value: HS.rsRatios, onchange: (ev) => { HS.rsRatios = ev.target.value; localStorage.setItem("ws.hs.rsr", HS.rsRatios); } }),
      h("span", { class: "hint" }, "on the last"), h("input", { class: "num tiny", type: "number", min: "1", step: "1", value: String(HS.rsJoints || 6), onchange: (ev) => { HS.rsJoints = Number(ev.target.value); } }), h("span", { class: "hint" }, "joints"),
      h("button", { class: "btn small primary", disabled: HS.busy || !name, onclick: hsRatioRun, title: "the library's rule at each ratio (armature Jm N², friction, efficiency); the joints' output rated and peak torque are kept as the Drives card has them" }, HS.busy ? "Working…" : "Sweep the ratio")),
    r ? h("div", {}, h("div", { class: "hint" }, `${r.motor} on ${r.joints.join(", ")} · ${r.poses} poses · dynamic payload at ${hsNum(r.accel)} m/s² along z (kg, median) · motor-side current noise ${hsNum(r.detect.noise)} N m, ${hsNum(r.detect.sigma)} σ`),
      h("table", { class: "t compact" }, h("tr", {}, ...[["ratio", ""], ["armature kg m²", "reflected rotor inertia Jm N²"], ["friction N m", "at the output"], ["turns from outside N m", "(friction + ratio × motor drag) / efficiency"], ["easiest push N", "back-drive"], ["hardest moment N m", "back-drive"],
        ["monitor sees push N", "the least push a torque (current) monitor can tell from the drive's own torque"], ["monitor sees moment N m", ""], ["rotor share", "of the tip mass along z"], ["payload kg (rated)", "dynamic, at the acceleration above"], ["payload kg (peak)", ""], ["holds N (rated)", "static push along z"]].map(([x, tip]) => h("th", { title: tip }, x))),
        ...r.rows.map(rowOf)))
      : h("div", { class: "hint" }, "a high ratio gives torque per ampere and lightness, and costs friction, reflected inertia (N² of the rotor's) and a weaker current signal for what pushes the joint."));
}

async function hsRatioRun() {
  const name = hsRobot(), cfg = name && hsConfig(name); if (!cfg || HS.busy) return;
  const R = typeof ltRobotCard === "function" ? ltRobotCard(name) : null, n = cfg.length, k = Math.min(n, Math.max(1, Math.round(HS.rsJoints || n)));
  const ratios = String(HS.rsRatios).split(/[ ,;]+/).map(Number).filter((x) => x > 0);
  if (!ratios.length) { toast("warn", "give some ratios, like 5, 15, 50"); return; }
  if (!DA.last) await daRun(true);
  HS.busy = true; hsDraw();
  try {
    const body = daBody(name); delete body.u; delete body.stiffness;
    const lim = (key) => cfg.map((c) => (c[key] > 0 ? c[key] : null));
    const r = await act("drive_ratio_sweep", { ...body, motor: HS.arch.hi, ratios, joints: [...Array(k).keys()].map((i) => n - k + i), accel: HS.accel > 0 ? HS.accel : 2, rotor_drag: HS.bdDrag, noise: HS.det.noise, sigma: HS.det.sigma, unc: HS.det.unc,
      jref: cfg.map((c) => c.armature || 0), friction: cfg.map((c) => c.friction || 0), ratio: cfg.map((c) => (c.ratio > 0 ? c.ratio : 1)),
      efficiency: cfg.map((c, i) => { const p = typeof driveParams === "function" ? driveParams(name, i) : {}; return p.efficiency > 0 ? p.efficiency : 1; }), rated: lim("rated"), peak: lim("peak"),
      samples: 80, seed: HS.seed, even: HS.even, ranges: R && typeof ltRanges === "function" ? ltRanges(R, name) : undefined });
    if (r && r.rows) HS.rs = r;
  } finally { HS.busy = false; hsDraw(); }
}

// ---- the scorecard: the ticked runs side by side in plain words, the best of each row marked, what each run gains and costs against the first ----
const hsLabel = (r) => ({ all_qdd: "All QDD", hybrid: "Hybrid", all_high_ratio: "All high-ratio" })[hsKind(r)] || String(r.name || "").replace(/_\d{6,}$/, "").replace(/_/g, " ");

const HS_ORDER = { all_qdd: 0, hybrid: 1, all_high_ratio: 2 };
function hsScoreFill(picked) {
  Promise.all(picked.map((r) => hsLoad(r.id))).then((runs) => {
    runs = runs.filter(Boolean).sort((x, y) => (HS_ORDER[hsKind(x)] ?? 9) - (HS_ORDER[hsKind(y)] ?? 9)); const host = $("#hs-score"); if (!host || !runs.length) return;
    host.replaceChildren(hsAnswer(runs) || h("span"), hsScorecard(runs));
  });
}

// ---- the answer: three tiles (payload, back-drivability, safe stop), each design's value and its change from all QDD ----
const HS_GLOSS = [
  ["Payload", "Rated payload", "kg", "The heaviest load at the tool while it speeds up (at the sweep's acceleration, up or down) within the drives' peak torque, carried at 90 % of the sampled poses: how arm makers rate payload (the reBot B601-RS so gives its published 2.5 kg)."],
  ["Back-drivability", "Effort to twist the tool by hand", "N·m", "The twist a person must put on the tool before the arm gives way, in the stiffest direction, drives unpowered or at zero torque. Gearbox friction, motor drag and the ratio set it."],
  ["Safe stop", "Force the monitor needs", "N", "The force on the tool whose extra joint torque stands out of the motor-current noise, in the direction the monitor is least sensitive: a contact can come from any side."]];

function hsAnswer(runs) {
  const by = {}; runs.forEach((r) => { const k = hsKind(r); if (k) by[k] = r; });
  if (!by.all_qdd || !by.hybrid || !by.all_high_ratio) return null;
  const M = { q: hsMetrics(by.all_qdd), h: hsMetrics(by.hybrid), hi: hsMetrics(by.all_high_ratio) }, keys = Object.keys(M.q);
  const pk = keys.find((k) => /^z: payload kg @[\d.]+ m\/s² peak, 90 %$/.test(k)) || "z: holds N rated", A = (pk.match(/@([\d.]+)/) || [])[1];
  const pick = (a, b) => ([M.q, M.h, M.hi].every((m) => Number.isFinite(m[a])) ? a : b), overPoses = Number.isFinite(M.q["poses: hardest twist N m"]);
  const T = [["Payload", pk, A ? "kg" : "N", true, A ? `rated payload, accelerating ${A} m/s²` : "push held, rated torque"],
    ["Back-drivability", pick("poses: hardest twist N m", "back-drive moment: hardest N m"), "N·m", false, "twist to move the tool by hand"],
    ["Safe stop", pick("poses: monitor push N", "monitor sees force: hardest N"), "N", false, "force the monitor needs, least sensitive direction"]];
  const rel = (v, b) => (Number.isFinite(v) && Number.isFinite(b) && Math.abs(b) > 1e-9 ? (v - b) / Math.abs(b) : null);
  const fr = (x) => (x === null ? "" : Math.abs(x) < 0.005 ? "±0 %" : x >= 1 ? `×${hsNum(1 + x, 2)}` : `${x > 0 ? "+" : "−"}${Math.round(Math.abs(100 * x))} %`);
  const lines = [];
  const tile = ([title, key, unit, up, sub]) => {
    if (!keys.includes(key)) return null;
    const vals = [["All QDD", M.q[key], "all_qdd"], ["Hybrid", M.h[key], "hybrid"], ["All high-ratio", M.hi[key], "all_high_ratio"]], mx = Math.max(...vals.map((v) => Math.abs(v[1]) || 0), 1e-9);
    const best = up ? Math.max(...vals.map((v) => v[1])) : Math.min(...vals.map((v) => v[1])), lo = Math.min(...vals.map((v) => v[1])), hi = Math.max(...vals.map((v) => v[1]));
    const same = hi - lo <= 0.05 * Math.max(Math.abs(hi), Math.abs(lo), 1e-9), win = vals.filter((v) => Math.abs(v[1] - best) <= 0.01 * Math.max(Math.abs(best), 1e-9)).map((v) => v[0]);
    lines.push(`${title}: ${same ? "no design differs by more than 5 %" : `best ${win.join(" and ")}`}`);
    return h("div", { class: "hs-tile" }, h("div", { class: "hs-tile-h" }, title, h("span", { class: "hint" }, `${up ? "more" : "less"} is better`)), h("div", { class: "hint" }, `${sub} (${unit})`),
      ...vals.map(([lab, v, k], i) => h("div", { class: "hs-tv" + (!same && win.includes(lab) ? " best" : "") }, h("span", { class: "hs-tl" }, lab), h("span", { class: "hs-tb" }, h("span", { style: `width:${Math.max(2, 100 * Math.abs(v) / mx)}%;background:${HS_ARCH_INK[k]}` })),
        h("span", { class: "mono" }, hsNum(v), i ? h("span", { class: "hint" }, "  " + fr(rel(v, M.q[key]))) : ""))));
  };
  const tiles = T.map(tile).filter(Boolean);
  return h("div", { class: "hs-answer" }, h("div", { class: "card-title" }, "Answer ", h("span", { class: "hint" }, "each design's median; beside it the change from all QDD")),
    h("div", { class: "hs-verdict" }, h("div", {}, lines.join(".  ") + ".")),
    h("div", { class: "hs-tiles" }, ...tiles),
    h("details", { class: "hs-gloss" }, h("summary", {}, "What do these numbers mean?"), h("table", { class: "t compact" }, h("tr", {}, ...["", "metric", "meaning"].map((x) => h("th", {}, x))),
      ...HS_GLOSS.map(([g, m, u, t]) => h("tr", {}, h("td", {}, h("b", {}, g)), h("td", {}, `${m} (${u})`), h("td", {}, t)))),
      h("div", { class: "hint" }, `${overPoses ? "Back-drivability and safe stop are medians over the sampled poses (the poses-for-the-spread setting under More tools)." : "Back-drivability and safe stop are at the arm's current pose (set poses for the spread under More tools for medians)."} Every value is a model estimate from the Drives card and the actuator library: friction, rotor inertia and motor drag are estimates until measured on the bench. "Compare any designs" below adds the trapped-hand stop and checks every number against a MuJoCo simulation.`)));
}

function hsScorecard(runs) {
  const ms = runs.map(hsMetrics), keys = Object.keys(ms[0]), find = (re) => keys.find((k) => re.test(k));
  const pk = (a, b) => (ms.every((m) => Number.isFinite(m[a])) ? a : b);     // over the sampled poses when every run has them (as the answer and the study report), else at the arm's pose
  const acc = (find(/^z: payload kg @([\d.]+) m\/s² rated$/) || "").match(/@([\d.]+)/);
  const A = acc ? acc[1] : "2";
  const G = [
    ["Payload", "what the arm can carry", [
      [`Rated payload, ${A} m/s²`, "kg", "up", `z: payload kg @${A} m/s² peak, 90 %`, "the heaviest tip payload the peak torques carry while the tip accelerates, at 90 % of the poses: how arm makers rate payload"],
      ["Maximum payload (median pose)", "kg", "up", `z: payload kg @${A} m/s² peak`, "the same at the median pose: the most the arm lifts in a good pose"],
      ["Payload at the continuous torque", "kg", "up", `z: payload kg @${A} m/s² rated`, "within the rated (continuous, thermal) torque, median pose: what it carries all day"],
      ["Static push held (continuous torque)", "N", "up", "z: holds N rated", "the push along z every joint holds within its rated torque, against the arm's own weight (median pose)"],
      ["Static push held, weakest pose", "N", "up", "z: holds N rated, worst pose", "the weakest of the sampled poses: 0 means the arm cannot hold itself there at rated torque"]]],
    ["Back-drivability", "how easily a person can push it by hand, drives unpowered or at zero torque (lower is easier)", [
      ["Easiest push that moves the arm", "N", "down", pk("poses: easiest push N", "back-drive force: easiest N"), "the push that first moves some joint, over all directions; the arm gives to this wherever a light joint can"],
      ["Hardest push that moves the arm", "N", "down", pk("poses: hardest push N", "back-drive force: hardest N"), "the stiffest direction"],
      ["Effort to twist the tool by hand", "N·m", "down", pk("poses: hardest twist N m", "back-drive moment: hardest N m"), "the moment about the tip that first moves some joint, in the worst direction: where a geared wrist shows"]]],
    ["Safe stop", "how small a contact the torque (current) monitor can see (lower is better)", [
      ["Force the monitor needs", "N", "down", pk("poses: monitor push N", "monitor sees force: hardest N"), "the force on the tool whose extra joint torque passes the monitor's threshold, in the direction the monitor is least sensitive"],
      ["Tool twist the monitor sees", "N·m", "down", pk("poses: monitor twist N m", "monitor sees moment: hardest N m"), "the same for a moment about the tip, worst direction"],
      ["Transient contact force", "N", "down", keys.find((k) => /^contact force N.*median over directions/.test(k)), "a free hand hit at the chosen tip speed (ISO/TS 15066): set by the masses, over before a stop can act"]]],
    ["Weight and feel", "", [
      ["Drive mass", "kg", "down", "drive mass kg", "the drives' total mass"],
      ["Tip mass felt, vertical", "kg", "down", "z: tip mass kg", "what the tip feels like to push, with the rotors' reflected inertia"],
      ["Tip give, vertical", "mm/N", "down", "z: give mm/N", "how far the tip gives per newton: lower is stiffer"]]]];
  const pctOf = (v, b) => (Number.isFinite(v) && Number.isFinite(b) && Math.abs(b) > 1e-9 ? (v - b) / Math.abs(b) * 100 : null);
  const rows = [], notes = [], best = {};
  const short = (r) => ({ all_qdd: "QDD", hybrid: "Hybrid", all_high_ratio: "High-ratio" })[hsKind(r)] || hsLabel(r);
  const th = h("tr", {}, h("th", {}, "metric"), ...runs.map((r, k) => h("th", { style: `color:${hsInk(r, k)}`, title: hsLabel(r) }, "● " + short(r))));
  for (const [title, sub, items] of G) {
    rows.push(h("tr", { class: "hs-group" }, h("td", { colspan: String(runs.length + 1) }, h("b", {}, title), sub ? h("span", { class: "hint" }, "  " + sub) : null)));
    for (const [label, unit, dir, key, tip] of items) {
      if (!key || !keys.includes(key)) continue;
      const v = ms.map((m) => m[key]), ok = v.filter(Number.isFinite); if (!ok.length) continue;
      if (/continuous torque$/.test(label) && ms.every((m) => Math.abs(m[key] - m[`z: payload kg @${A} m/s² peak`]) < 1e-6)) continue;   // peak = rated: the same row twice
      const hi = Math.max(...ok), lo = Math.min(...ok), win = dir === "up" ? hi : lo, lose = dir === "up" ? lo : hi, spread = hi > 0 ? (hi - lo) / hi : 0;
      v.forEach((x, i) => { if (spread > 0.05 && x === win) (best[title] = best[title] || {})[runs[i].name] = ((best[title] || {})[runs[i].name] || 0) + 1; });
      rows.push(h("tr", {}, h("td", { title: tip }, label, h("span", { class: "hint" }, ` ${unit}  ${dir === "up" ? "↑ more is better" : "↓ less is better"}`)),
        ...v.map((x, i) => { const w = Number.isFinite(x) && hi > 0 ? Math.max(2, 100 * Math.abs(x) / Math.max(Math.abs(hi), Math.abs(lo))) : 0, isBest = spread > 0.05 && x === win, isWorst = spread > 0.05 && x === lose;
          const d = i ? pctOf(x, v[0]) : null;
          return h("td", { class: "mono hs-cell" + (isBest ? " best" : isWorst ? " worst" : ""), title: d === null ? "" : `${d >= 0 ? "+" : ""}${d.toFixed(1)} % against ${hsLabel(runs[0])}` }, hsNum(x), d === null || Math.abs(d) < 0.5 ? "" : h("span", { class: "hint" }, `  ${d >= 0 ? "+" : ""}${d.toFixed(0)} %`),
            h("div", { class: "hs-bar", style: `width:${w}%;background:${hsInk(runs[i], i)}` })); })));
    }
  }
  // the reading: what each run gains and costs against the first
  const KEY = [["sustained payload", "z: holds N rated", "up"], ["rated payload", `z: payload kg @${A} m/s² peak, 90 %`, "up"], ["maximum payload", `z: payload kg @${A} m/s² peak`, "up"], ["easiest push that moves the arm", pk("poses: easiest push N", "back-drive force: easiest N"), "down"],
    ["effort to twist the tool", pk("poses: hardest twist N m", "back-drive moment: hardest N m"), "down"], ["push the monitor sees", pk("poses: monitor push N", "monitor sees force: hardest N"), "down"], ["tool twist the monitor sees", pk("poses: monitor twist N m", "monitor sees moment: hardest N m"), "down"], ["drive mass", "drive mass kg", "down"]];
  const reading = runs.slice(1).map((r, i) => {
    const gains = [], costs = [], same = [];
    for (const [t, key, dir] of KEY) { const d = pctOf(ms[i + 1][key], ms[0][key]); if (d === null) continue; const good = dir === "up" ? d : -d;
      if (Math.abs(d) < 3) same.push(t); else (good > 0 ? gains : costs).push(`${t} ${d >= 0 ? "+" : ""}${d.toFixed(0)} %`); }
    return h("li", {}, h("b", { style: `color:${hsInk(r, i + 1)}` }, hsLabel(r)), ` against ${hsLabel(runs[0])}: `, gains.length ? h("span", { class: "ok" }, "better: " + gains.join(", ") + ". ") : null, costs.length ? h("span", { class: "bad" }, "worse: " + costs.join(", ") + ". ") : null, same.length ? h("span", { class: "hint" }, "about the same: " + same.join(", ") + ".") : null);
  });
  const winner = (g) => { const b = best[g]; if (!b) return null; const mx = Math.max(...Object.values(b)); return Object.entries(b).filter(([, c]) => c === mx).map(([n]) => hsLabel({ name: n })).join(" / "); };
  const line = ["Payload", "Back-drivability", "Safe stop", "Weight and feel"].map((g) => (winner(g) ? `${g}: ${winner(g)}` : null)).filter(Boolean).join("  ·  ");
  const nomass = runs.filter((r) => r.head && r.head.masses_applied === false);
  return h("div", { class: "hs-score" }, nomass.length ? h("div", { class: "hint warn" }, `The drive masses are not in ${nomass.map(hsLabel).join(", ")}: the URDF kg is blank on some joints, so the model was used as loaded. Fill the URDF kg column in the Drives card (what the URDF's own drive weighs), or use Run the three, which assumes it.`) : null,
    h("div", { class: "card-title", style: "margin-top:10px" }, "All metrics ", h("span", { class: "hint" }, "green: best of the row, red: worst (when they differ by more than 5 %); hover a metric for what it means")),
    line ? h("div", { class: "hs-win" }, "Best in…  " + line) : null,
    h("table", { class: "t compact" }, th, ...rows), reading.length ? h("ul", { class: "hs-read" }, ...reading) : null,
    h("div", { class: "hint" }, "Back-drivability and the safety stop are the cost of a high ratio; payload is the gain, and it comes from lower drive mass (and a higher rated torque, if the ratings differ). Use \"same rated torque\" above to see the gearing alone."));
}

function L_ref(id) { const L = typeof ACTLIB !== "undefined" ? ACTLIB.lib : null, m = L && L.motors.find((x) => x.id === id); return m && m.mass > 0 ? m.mass : 0.5; }


// ---- any designs side by side: each a list of joint ranges with a motor and the values over the library's; run on the server as a study runs them
// (worldstudio/study.py: drive_compare), compared against a reference design, with the physics checks against MuJoCo if asked ----

HS.des = (() => { const d = { need: { kg: "", reach: "" }, verify: true, vars: [] }; let x = {}; try { x = JSON.parse(localStorage.getItem("ws.hs.one") || "{}"); } catch { x = {}; }
  const o = { ...d, ...x, res: null, msg: "" }; o.vars = (o.vars || []).filter((v) => Array.isArray(v.rows)); return o; })();
const hsDesSave = () => { const { res, msg, ...keep } = HS.des; localStorage.setItem("ws.hs.one", JSON.stringify(keep)); };
const HS_PAL = ["#0072B2", "#E69F00", "#009E73", "#D55E00", "#56B4E9", "#CC79A7", "#8c564b", "#555555"];     // Okabe-Ito, fixed order: the robot first
const HS_VAR_MAX = 7;
HS.pre = HS.pre || {};      // the library's joint values for a motor at a ratio (actuator_preset), by "id@ratio"

// ---- variants of the robot: on chosen joints, another drive from the actuator library at a chosen ratio. The motor and the ratio set the rest
// together, as the library's preset does (robotnode/actuator_library.py): output torque = the motor's x ratio x efficiency (0.9 a planetary stage),
// reflected rotor inertia x ratio², friction with the ratio, and the mass: the motor's plus an added stage's (STAGE_KG_PER_NM x peak). A smaller motor
// at a higher ratio can give the same torque for less mass, and pays in back-drivability. A ratio field may list values (20, 30, 40): one variant each ----
function hsJointSet(txt, n) {   // "4-6", "2,3", "4" -> joint indices
  const t = String(txt || "").trim().toLowerCase(); if (!t) return null; if (t === "all") return [...Array(n).keys()];
  const out = new Set();
  for (const part of t.split(/[,\s]+/).filter(Boolean)) { const m = part.match(/^(\d+)(?:-(\d+))?$/); if (!m) return null;
    const a = +m[1], b = m[2] ? +m[2] : a; if (a < 1 || b > n || b < a) return null; for (let k = a; k <= b; k++) out.add(k - 1); }
  return [...out].sort((x, y) => x - y);
}
const hsVals = (txt) => String(txt || "").split(/[,;\s]+/).filter(Boolean).map(Number);
function hsRanges(ns) { const r = []; for (const x of ns) { const l = r[r.length - 1]; if (l && x === l[1] + 1) l[1] = x; else r.push([x, x]); } return r.map(([a, b]) => (a === b ? `${a}` : `${a}-${b}`)).join(","); }
const hsLibM = (id) => { const L = typeof ACTLIB !== "undefined" ? ACTLIB.lib : null; return L && id ? L.motors.find((x) => x.id === id) : null; };
const hsShort = (id) => { const m = hsLibM(id); return m ? m.name.replace(/^(CubeMars|RobStride|DAMIAO|MyActuator|Pololu|Applied Motion)\s+/i, "").replace(/\s*\(.*\)$/, "") : id; };
function hsPre(id, ratio) {   // the library's values for motor `id` at `ratio` (null: the motor's own); fetched once, then hsDraw
  const k = `${id}@${ratio || ""}`; if (k in HS.pre) return HS.pre[k];
  HS.pre[k] = null; act("actuator_preset", { motor: id, ratio: ratio || null }).then((r) => { HS.pre[k] = r && r.peak_torque ? r : { error: (r && r.error) || "no values" }; hsDraw(); });
  return null;
}
function hsSameRatio(id, peak) {   // the ratio at which motor `id` gives `peak` N m: through its own torque per unit ratio and the stages' efficiency
  const m = hsLibM(id); if (!m || !(m.peak_torque > 0) || m.kind !== "qdd") return null;
  const st = (n) => Math.max(1, Math.ceil(Math.log10(Math.max(n, 1)) - 1e-9)), r0 = m.ratio || 1, per = m.peak_torque / r0;
  let n = peak / per; for (let k = 0; k < 3; k++) n = peak / (per * Math.pow(0.9, st(n) - st(r0)));
  return Math.round(n * 10) / 10;
}

function hsDrives(name) {   // this robot's drives, joint by joint, with the library motor each one is (the Drives card's pick, or matched by its ratio and peak)
  const cfg = hsConfig(name); if (!cfg) return null;
  const L = typeof ACTLIB !== "undefined" ? ACTLIB.lib : null, per = (typeof ACTLIB !== "undefined" && ACTLIB.per[name]) || {};
  return cfg.map((c, i) => { const dp = typeof driveParams === "function" ? driveParams(name, i) : {}, N = c.ratio > 0 ? c.ratio : 1, p = per[i];
    const peak = c.peak > 0 ? c.peak : null, rated = c.rated > 0 ? c.rated : peak;
    let lib = p && L ? L.motors.find((x) => x.id === p.motor) : null;
    if (!lib && L && peak) lib = L.motors.find((x) => x.kind === "qdd" && Math.abs((x.ratio || 1) - N) <= 0.01 * N && Math.abs(x.peak_torque - peak) <= 0.05 * peak) || null;
    const urdfKg = c.urdf_drive_mass > 0 ? c.urdf_drive_mass : c.drive_mass > 0 ? c.drive_mass : lib && lib.mass > 0 ? lib.mass : null;
    return { joint: c.name, lib: lib ? lib.id : null, what: lib ? lib.name : c.motor || "actuator file", ratio: N, rated, peak, mass: c.drive_mass > 0 ? c.drive_mass : urdfKg || 0, base: urdfKg,
      rotor_inertia: (c.armature || 0) / (N * N), friction: c.friction > 0 ? c.friction : 0, efficiency: dp.efficiency > 0 ? dp.efficiency : 0.9 }; });
}

function hsVariants(J) {   // the variants -> [{label, joints: per joint {lib, ratio} (changed) or null}] or {error}
  const out = [];
  for (const [k, v] of HS.des.vars.entries()) {
    const rows = [];
    for (const [q, r] of v.rows.entries()) {
      const idx = hsJointSet(r.joints, J.length), at = `variant ${k + 1}, row ${q + 1}`;
      if (!String(r.joints || "").trim() && !r.motor && !r.ratio) continue;
      if (!idx || !idx.length) return { error: `${at}: joints “${r.joints || ""}” (write 4-6, 2,3 or 4)` };
      const rs = hsVals(r.ratio); if (rs.some((x) => !(x > 0))) return { error: `${at}: the ratio must be positive numbers` };
      for (const i of idx) { if (!r.motor && !J[i].lib) return { error: `${at}: ${J[i].joint}'s drive is not in the actuator library: pick a motor` };
        if (!(J[i].base >= 0) || J[i].base === null) return { error: `${at}: ${J[i].joint}'s drive mass is not known (set its motor in the Drives card)` }; }
      if (!r.motor && !rs.length) continue;
      rows.push({ idx, motor: r.motor || null, ratios: rs.length ? rs : [null] });
    }
    if (!rows.length) continue;
    let combos = [[]];
    for (const r of rows) combos = combos.flatMap((c) => r.ratios.map((n) => [...c, { ...r, ratio: n }]));
    for (const c of combos) {
      const joints = J.map(() => null);
      for (const r of c) for (const i of r.idx) joints[i] = { lib: r.motor || J[i].lib, ratio: r.ratio || (r.motor ? null : J[i].ratio) };
      const label = (v.name ? v.name + ": " : "") + c.map((r) => `J${hsRanges(r.idx.map((i) => i + 1))} ${r.motor ? hsShort(r.motor) : "same motor"}${r.ratio ? ` ${hsNum(r.ratio)}:1` : ""}`).join(", ");
      out.push({ label, joints });
    }
  }
  return out.length > HS_VAR_MAX ? { error: `${out.length} variants: at most ${HS_VAR_MAX} (fewer ratios per list)` } : out;
}

function hsRobotPanel(name) {
  if (typeof ACTLIB !== "undefined" && !ACTLIB.lib && typeof actLoadLib === "function" && !HS.libWait) { HS.libWait = true; actLoadLib().then(() => { HS.libWait = false; hsDraw(); }); }
  const D = HS.des, J = name ? hsDrives(name) : null, nd = D.need;
  if (!name) return h("div", { class: "hs-empty" }, "Waiting for the robot: choose one in the Robot card at the top of this tab.");
  if (!J) return h("div", { class: "hs-empty" }, "No drive values for this robot yet: they come from its actuator file and the Drives card.");
  const missing = J.filter((j) => !(j.peak > 0)).map((j) => j.joint), vs = missing.length ? [] : hsVariants(J);
  const P = J.map((j) => (j.lib ? hsPre(j.lib, j.ratio) : null));     // the as-built drive from the library, where it is one
  const drives = h("table", { class: "t compact" }, h("tr", {}, ...["joint", "drive", "ratio", "rated / peak N·m", "mass kg", "J_m N² kg·m²", "friction N·m", "η", "values from"].map((x) => h("th", {}, x))),
    ...J.map((j, i) => { const p = P[i] && P[i].peak_torque ? P[i] : null;
      const v = p ? { rated: p.rated_torque, peak: p.peak_torque, mass: p.mass, arm: p.armature, fr: p.friction, eta: p.efficiency } : { rated: j.rated, peak: j.peak, mass: j.base, arm: j.rotor_inertia * j.ratio * j.ratio, fr: j.friction, eta: j.efficiency };
      return h("tr", {}, h("td", {}, j.joint), h("td", {}, j.what), h("td", { class: "mono" }, hsNum(j.ratio)), h("td", { class: "mono" }, `${hsNum(v.rated)} / ${hsNum(v.peak)}`),
        h("td", { class: "mono" }, v.mass > 0 ? hsNum(v.mass) : "unknown"), h("td", { class: "mono" }, hsNum(v.arm)), h("td", { class: "mono" }, hsNum(v.fr)), h("td", { class: "mono" }, hsNum(v.eta)),
        h("td", { class: "hint" }, p ? "the library (datasheet)" : j.lib ? "…" : "the actuator file")); }));
  return h("div", { class: "hs-des" },
    h("div", { class: "hs-form" },
      h("div", { class: "hs-step" }, h("span", { class: "hs-num" }, "1"), "The robot as built"),
      h("div", {}, h("div", { class: "hs-des-res-wrap" }, drives), h("div", { class: "hint" }, "Each joint's drive as the Drives card has it, matched to the actuator library by its ratio and peak torque; a matched drive's values are the datasheet's (as the variants' are, so the comparison is like for like), the URDF's links already holding its mass."),
        missing.length ? h("div", { class: "hint warn" }, `no peak torque for ${missing.join(", ")}: set it in the Drives card`) : null),
      h("div", { class: "hs-step" }, h("span", { class: "hs-num" }, "2"), "Variants"),
      h("div", { class: "hs-wide" }, hsVarCards(J, P), h("div", { class: "hint" }, "Each variant swaps the drive on some joints for a library motor at a ratio; every joint may differ. The motor and the ratio set the rest together: output torque (the motor's × ratio × 0.9 a planetary stage), reflected rotor inertia (× ratio²), friction (with the ratio) and mass (the motor's, plus about 2.3 g per N·m for each added gear stage). A smaller motor at a higher ratio can give the same torque for less mass, and pays in back-drivability. List ratios to sweep: 20, 30, 40.")),
      h("div", { class: "hs-step" }, h("span", { class: "hs-num" }, "3"), "Working condition"),
      h("div", {}, h("div", { class: "row-actions" }, h("span", { class: "hint" }, "carry "), h("input", { class: "num tiny", type: "number", min: "0", step: "any", value: nd.kg, placeholder: "kg", onchange: (ev) => { nd.kg = ev.target.value; hsDesSave(); hsDraw(); } }),
        h("span", { class: "hint" }, " kg out to a reach of "), h("input", { class: "num tiny", type: "number", min: "0", step: "any", value: nd.reach, placeholder: "m", onchange: (ev) => { nd.reach = ev.target.value; hsDesSave(); hsDraw(); } }),
        h("span", { class: "hint" }, ` m, the tool accelerating ${hsNum(HS.accel > 0 ? HS.accel : 2)} m/s²`)),
        h("div", { class: "hint" }, "Met when, at every reach up to that one, 90 % of the poses carry the payload at the peak torque. Leave empty to analyse without one.")),
      h("div", { class: "hs-step" }, h("span", { class: "hs-num" }, "4"), "Analyse"),
      h("div", {}, h("div", { class: "row-actions" }, h("button", { class: "btn primary", disabled: HS.busy || !!missing.length || !!vs.error, onclick: hsRobotRun }, HS.busy && D.msg ? "Running…" : vs.length ? `Analyse ${name} and ${vs.length} variant${vs.length > 1 ? "s" : ""}` : `Analyse ${name}`),
        h("label", { class: "inline", title: "every metric computed a second time in MuJoCo (simulated hold, payload, back-drive, impulse, the trapped hand) and the two compared: about a minute a design" },
          h("input", { type: "checkbox", checked: D.verify, onchange: (ev) => { D.verify = ev.target.checked; hsDesSave(); } }), " check against simulation")),
        vs.error ? h("div", { class: "hint warn" }, vs.error) : null,
        h("div", { class: "hint" }, `${HS.samples} poses, the monitor and motor drag as set under More tools.${D.verify ? " The simulation check takes about a minute a design." : ""}`))),
    D.msg ? h("div", { class: "hs-msg" + (HS.busy ? " busy" : "") }, D.msg) : null,
    HS.busy ? h("div", { id: "hs-prog", class: "hs-prog" }, h("div", { class: "hs-prog-track" }, h("div", { class: "hs-prog-bar ind" })), h("span", { class: "hint hs-prog-t" }, "starting…")) : null,
    D.res ? hsRobotResult(D.res) : null);
}

function hsVarCards(J, P) {   // per variant: its joint rows (joints, motor, ratio) and what they give against the robot as built
  const V = HS.des.vars, L = typeof ACTLIB !== "undefined" ? ACTLIB.lib : null, save = () => { hsDesSave(); hsDraw(); };
  const opts = (sel) => [h("option", { value: "" }, "same motor"), ...["qdd", "stepper"].map((kd) => h("optgroup", { label: kd === "qdd" ? "QDD actuators (ratio built in)" : "steppers (bare: give the ratio)" },
    ...((L && L.motors) || []).filter((m) => m.kind === kd).map((m) => h("option", { value: m.id, selected: m.id === sel }, `${m.name} · ${hsNum(m.ratio || 1)}:1, ${hsNum(m.peak_torque)} N·m, ${hsNum(m.mass)} kg`))))];
  const preview = (r) => {   // the first joint of the row: as built -> the swap (the first ratio listed)
    const td = (cls, ...x) => h("tr", { class: "hs-var-pre" }, h("td", {}), h("td", { colspan: "4", class: cls }, ...x));
    const idx = hsJointSet(r.joints, J.length); if (!idx || !idx.length) return null;
    const i = idx[0], id = r.motor || J[i].lib, n = hsVals(r.ratio)[0] || (r.motor ? null : J[i].ratio); if (!id) return td("hint warn", "not a library drive: pick a motor");
    const a = P[i] && P[i].peak_torque ? P[i] : null, b = hsPre(id, n); if (!a || !b) return td("hint", "…");
    if (b.error) return td("hint warn", b.error);
    const d = (x, y, u, dp) => `${hsNum(x, dp)}→${hsNum(y, dp)}${u}`;
    const tr = h("tr", { class: "hs-var-pre", title: `${J[i].joint}${idx.length > 1 ? " (the first of the row)" : ""}: as built → this drive. Estimated: ${(b.estimated || []).join(", ") || "none"}` }, h("td", {}),
      h("td", { colspan: "4", class: "hint mono" }, `${J[i].joint}: ${hsNum(b.ratio)}:1 · peak ${d(a.peak_torque, b.peak_torque, " N·m")} · mass ${d(a.mass, b.mass, " kg", 3)} · J_m N² ${d(a.armature, b.armature, " kg·m²", 3)} · friction ${d(a.friction, b.friction, " N·m")}`));
    return tr;
  };
  return h("div", {},
    ...V.map((v, k) => h("div", { class: "hs-var" },
      h("div", { class: "row-actions" }, h("span", { class: "hs-sw", style: `background:${HS_PAL[(k + 1) % HS_PAL.length]}` }), h("input", { class: "text", style: "width:14em", value: v.name || "", placeholder: `variant ${k + 1} (a name, optional)`, onchange: (ev) => { v.name = ev.target.value; save(); } }),
        h("button", { class: "btn small ghost", onclick: () => { V.splice(k + 1, 0, JSON.parse(JSON.stringify({ ...v, name: v.name ? v.name + " (copy)" : "" }))); save(); } }, "Copy"),
        h("button", { class: "btn small ghost", onclick: () => { V.splice(k, 1); save(); } }, "Remove")),
      h("table", { class: "t compact" }, h("tr", {}, ...["joints", "motor", "ratio :1", "", ""].map((x) => h("th", {}, x))),
        ...v.rows.flatMap((r, q) => { const idx = hsJointSet(r.joints, J.length), i = idx && idx.length ? idx[0] : null, same = r.motor && i !== null ? hsSameRatio(r.motor, J[i].peak) : null;
          return [h("tr", {}, h("td", {}, h("input", { class: "text", style: "width:4.5em", value: r.joints || "", placeholder: "4-6", onchange: (ev) => { r.joints = ev.target.value; save(); } })),
            h("td", {}, h("select", { class: "text", style: "max-width:15em", onchange: (ev) => { r.motor = ev.target.value; save(); } }, ...opts(r.motor))),
            h("td", {}, h("input", { class: "text", style: "width:6em", value: r.ratio || "", placeholder: r.motor ? "its own" : "e.g. 20", onchange: (ev) => { r.ratio = ev.target.value; save(); } })),
            h("td", {}, same ? h("button", { class: "btn small ghost", title: `the ratio at which this motor gives ${J[i].joint}'s as-built peak torque (${hsNum(J[i].peak)} N·m)`, onclick: () => { r.ratio = String(same); save(); } }, "same torque") : null),
            h("td", {}, h("button", { class: "btn small ghost", title: "remove this row", onclick: () => { v.rows.splice(q, 1); save(); } }, "×"))), preview(r)].filter(Boolean); })),
      h("div", { class: "row-actions" }, h("button", { class: "btn small ghost", onclick: () => { const l = v.rows[v.rows.length - 1]; v.rows.push({ joints: "", motor: l ? l.motor : "", ratio: "" }); save(); } }, "+ joints")))),
    h("div", { class: "row-actions" }, h("button", { class: "btn small", onclick: () => { V.push({ name: "", rows: [{ joints: "", motor: "", ratio: "" }] }); save(); } }, "+ a variant"),
      V.length ? h("button", { class: "btn small ghost", onclick: () => { V.length = 0; save(); } }, "Clear") : null));
}

async function hsRobotRun() {
  const name = hsRobot(), D = HS.des, J = name && hsDrives(name); if (HS.busy || !J) return;
  const vs = hsVariants(J); if (vs.error) return;
  const R = typeof ltRobotCard === "function" ? ltRobotCard(name) : null;
  // a library drive goes as {motor, ratio} (the server's preset, the same as the variants'); one that is not, as the actuator file's values
  const asBuilt = (j) => (j.lib ? { motor: j.lib, ratio: j.ratio } : { name: j.what, ratio: j.ratio, rated: j.rated, peak: j.peak, mass: j.base || 0, rotor_inertia: j.rotor_inertia || 1e-9, friction: j.friction, efficiency: j.efficiency });
  const js = (ch) => Object.fromEntries(J.map((j, i) => [String(i + 1), ch && ch[i] ? (ch[i].ratio ? { motor: ch[i].lib, ratio: ch[i].ratio } : { motor: ch[i].lib }) : asBuilt(j)]));
  const body = { designs: [{ name: "robot", label: name, joints: js(null) }, ...vs.map((x, k) => ({ name: `v${k + 1}`, label: x.label, joints: js(x.joints) }))], reference: "robot", condition: { name: "own" },
    urdf_baseline: J.map((j) => j.base || 0),
    poses: { samples: HS.samples, seed: HS.seed, even: HS.even, ranges: R && typeof ltRanges === "function" ? ltRanges(R, name) : undefined }, dynamic: { accel: HS.accel > 0 ? HS.accel : 2 },
    monitor: { noise: HS.det.noise, sigma: HS.det.sigma, unc: HS.det.unc, speed: HS.det.speed }, motor_drag: HS.bdDrag, verify: { poses: D.verify ? 2 : 0 }, clamp: { speed: 0.1, reaction: 0.01, dir: "-z" } };
  // a progress bar: one call to the server, so no steps to count; the time against how long the last run of this size took
  const key = `${vs.length}|${D.verify ? 1 : 0}|${HS.samples}`, took = JSON.parse(localStorage.getItem("ws.hs.took") || "{}");
  HS.t0 = performance.now(); HS.expect = took[key] || null;
  clearInterval(HS.tick); HS.tick = setInterval(hsProgress, 250);
  HS.busy = true; D.msg = `Analysing ${name}${vs.length ? ` and ${vs.length} variant${vs.length > 1 ? "s" : ""}` : ""}${D.verify ? ` and checking ${vs.length ? "them" : "it"} in MuJoCo` : ""}…`; hsDraw();
  try { const r = await act("drive_compare", body); D.res = r && r.compare ? { ...r, robot: name, labels: { ...(r.labels || {}), robot: name } } : null; D.msg = r && r.compare ? "" : "no result (see the message above)"; }
  finally {
    clearInterval(HS.tick);
    if (D.res) { took[key] = (performance.now() - HS.t0) / 1000; localStorage.setItem("ws.hs.took", JSON.stringify(took)); }
    HS.busy = false; hsDraw();
  }
}

function hsProgress() {
  const el = document.querySelector("#hs-prog");
  if (!el || !HS.busy) return;
  const t = (performance.now() - HS.t0) / 1000, e = HS.expect, bar = el.querySelector(".hs-prog-bar"), txt = el.querySelector(".hs-prog-t");
  if (e) { bar.classList.remove("ind"); bar.style.width = `${Math.min(97, (100 * t) / e).toFixed(1)}%`; }
  else bar.classList.add("ind");
  txt.textContent = e ? `${t.toFixed(0)} s of about ${e.toFixed(0)} s${t > e * 1.2 ? " (longer than last time)" : ""}` : `${t.toFixed(0)} s (the first run of this size: no estimate yet)`;
}

function hsRobotResult(r) {   // the robot (and its variants): key numbers against the robot, the payload over the reach against the working condition, every metric, the check against simulation
  const c = r.compare, ds = r.designs.filter((d) => d.metrics), names = ds.map((d) => d.name), lab = (a) => (r.labels || {})[a] || a, ink = (a) => HS_PAL[Math.max(0, names.indexOf(a)) % HS_PAL.length];
  const v = r.verification, sumc = v && v.checks ? v.checks : {}, check_of = r.check_of || {}, one = ds.length === 1, d0 = ds[0];
  const need = hsNeed(ds);
  const rel = (x) => (x === null || x === undefined || Math.abs(x) < 0.005 ? "" : `${x > 0 ? "+" : "−"}${Math.round(Math.abs(100 * x))} %`);
  const lim = hsLim(), LW = lim === "rated" ? "rated (continuous) torque" : "peak torque";
  const key = [...(lim === "rated" ? [["payload_rated_p10", "Rated payload", `carried at 90 % of the workspace · ${LW}`], ["payload_rated", "Maximum payload", `at the median pose · ${LW}`]]
    : [["payload_rating", "Rated payload", `carried at 90 % of the workspace · ${LW}`], ["payload_peak", "Maximum payload", `at the median pose · ${LW}`]]), ["moment_hardest", "Twist to move the tool by hand", "back-drivability"],
    ["monitor_push", "Force the torque monitor needs", "its least sensitive direction"], ["clamp_peak", "Peak force on a trapped hand", "the monitored stop"], ["clamp_left", "Force left on the hand", "after the stop"], ["drive_mass", "Drive mass", "added to the URDF's links"]].filter(([k]) => c.rows[k]);
  const sw = (a) => h("span", { class: "hs-sw", style: `background:${ink(a)}` });
  const head = h("tr", {}, h("th", {}, ""), ...names.map((a) => h("th", { style: `border-bottom:3px solid ${ink(a)}` }, lab(a))));
  const better = (row, a) => { const x = row.vs_ref[a]; if (x === null || x === undefined || Math.abs(x) < 0.005) return ""; return (x > 0) === !!row.better_is_up ? "ok" : "bad"; };
  const tiles = one ? h("div", { class: "hs-kv" }, ...key.filter(([k]) => k !== "drive_mass").map(([k, t, sub]) => h("div", { class: "hs-kv-i" }, h("div", { class: "hint" }, t), h("div", { class: "hs-kv-v" }, hsNum(d0.metrics[k]), h("span", { class: "hint" }, " " + c.rows[k].unit)), h("div", { class: "hint" }, sub))))
    : h("div", { class: "hs-des-res-wrap" }, h("table", { class: "t compact hs-des-res" }, head,
      ...key.map(([k, t, sub]) => { const row = c.rows[k];
        return h("tr", {}, h("td", { title: sub }, t, h("span", { class: "hint" }, ` ${row.unit} ${row.better_is_up ? "↑" : "↓"}`)),
          ...names.map((a) => h("td", { class: "mono" }, hsNum(row.values[a]), a !== "robot" && rel(row.vs_ref[a]) ? h("span", { class: "hs-d " + better(row, a) }, ` ${rel(row.vs_ref[a])}`) : ""))); })));
  const verdict = need ? h("div", { class: "hs-tags" }, ...names.filter((a) => need.by[a] !== undefined).map((a) => { const x = need.by[a];
    return h("span", { class: "hs-tag " + (x && x.ok ? "ok" : "bad") }, one ? "" : sw(a), x ? `${x.ok ? "✓" : "✗"} ${one ? (x.ok ? "meets" : "does not meet") + ` ${hsNum(need.kg)} kg to ${hsNum(need.R, 2)} m:` : lab(a) + ":"} ${hsNum(x.worst)} kg at worst (at ${hsNum(x.at, 2)} m)` : `${lab(a)}: no poses within that reach`); })) : null;
  const reach = hsReachSvg(ds, ink, lab, (r.spec.dynamic || {}).accel || 2, need);
  let grp = null; const rows = [];
  for (const [k, row] of Object.entries(c.rows)) {
    if (row.group !== grp) { grp = row.group; rows.push(h("tr", { class: "hs-grp" }, h("td", { colspan: String(names.length + 2) }, grp))); }
    const ck = sumc[check_of[k]];
    rows.push(h("tr", {}, h("td", {}, row.label, h("span", { class: "hint" }, ` ${row.unit} ${row.better_is_up ? "↑" : "↓"}`)),
      ...ds.map((d) => { const sp = (d.spread || {})[k], a = d.name;
        return h("td", { class: "mono" }, hsNum(row.values[a]), sp ? h("span", { class: "hs-sp" }, ` [${hsNum(sp[0])}, ${hsNum(sp[1])}]`) : "", a !== "robot" && rel(row.vs_ref[a]) ? h("div", { class: "hs-d " + better(row, a) }, rel(row.vs_ref[a])) : ""); }),
      h("td", { class: "mono", title: ck ? `equation against simulation, ${ck.n} cases: largest difference ${hsNum(100 * ck.worst, 2)} %` : "not checked" }, ck ? (ck.ok ? `✓ ${hsNum(100 * ck.worst, 2)} %` : `✗ ${hsNum(100 * ck.worst, 2)} %`) : "–")));
  }
  const table = h("table", { class: "t compact hs-des-res" }, h("tr", {}, h("th", {}, "metric"), ...names.map((a) => h("th", { style: one ? "" : `border-bottom:3px solid ${ink(a)}` }, one ? "median [10th, 90th percentile]" : lab(a))), h("th", { title: "the largest difference between the equation and the MuJoCo simulation" }, "eq. vs sim.")), ...rows);
  const methods = h("table", { class: "t compact hs-meth" }, h("tr", {}, ...["metric", "equation (closed form, Pinocchio)", "simulation (MuJoCo)", "cases", "max Δ", "agree"].map((t) => h("th", {}, t))),
    ...(r.methods || []).map((mm) => { const q = sumc[mm.check];
      return h("tr", {}, h("td", {}, h("b", {}, mm.metric)), h("td", { class: "hs-eq" }, mm.equation), h("td", {}, mm.simulation), h("td", { class: "mono" }, q ? `${q.n}` : "–"),
        h("td", { class: "mono" }, q ? `${hsNum(100 * q.worst, 2)} %` : "–"), h("td", {}, q ? (q.ok ? "✓" : h("b", { class: "bad" }, "✗")) : "–")); }));
  const all = Object.entries(sumc), bad = all.filter(([, q]) => !q.ok), n = all.reduce((a, [, q]) => a + q.n, 0);
  const xval = !v ? h("div", { class: "hint" }, "Tick “check against simulation” to compute every metric a second time in MuJoCo.") : v.skipped ? h("div", { class: "hint warn" }, `not checked against simulation: ${v.skipped}`) :
    h("div", {}, h("div", { class: "hs-tags" }, bad.length ? h("span", { class: "hs-tag bad" }, `✗ the equation and the simulation disagree on ${bad.map(([k]) => k).join(", ")}`) : h("span", { class: "hs-tag ok" }, `✓ equation and simulation agree: ${n} cases at ${v.poses} poses, MuJoCo ${v.mujoco || ""}`)),
      v.traces && v.traces.length ? h("div", { class: "hs-fig" }, h("div", { class: "card-title" }, "A hand trapped under the tool"), hsTraceSvg(v.traces, ink, lab),
        h("div", { class: "hint" }, `At one pose: the tool moving down at ${hsNum((r.spec.clamp || {}).speed || 0.1)} m/s meets a hand (${hsNum(((r.spec.contact || {}).k || 75000) / 1000)} N/mm). Line: the equation; rings: the whole arm simulated in MuJoCo. ▽ the monitor sees the contact, ▼ the drives stop ${hsNum(1000 * ((r.spec.clamp || {}).reaction || 0.01))} ms later.`)) : null);
  const dl = (text, file, type) => { const a = document.createElement("a"); a.href = URL.createObjectURL(new Blob([text], { type })); a.download = file; a.click(); setTimeout(() => URL.revokeObjectURL(a.href), 1000); };
  const legend = one || need ? null : h("div", { class: "hs-legend2" }, ...names.map((a) => h("span", {}, sw(a), lab(a))));
  return h("div", {},
    hsLimSeg(),
    h("div", { class: "card-title", style: "margin-top:10px" }, one ? `${lab("robot")}: the results` : `${lab("robot")} and its variants`, h("span", { class: "hint" }, one ? (d0.metrics.drive_mass > 0 ? ` ${hsNum(d0.metrics.drive_mass)} kg of drives` : "") : " median over the poses; the change against the robot (green better, red worse)")), tiles,
    reach ? h("div", { class: "hs-fig" }, h("div", { class: "card-title" }, "Payload over the reach"), verdict, legend, reach,
      h("div", { class: "hint" }, `The farther out the tool, the longer the lever. Line: the payload carried at 90 % of the poses at that reach${one ? "; band: up to the median" : ""}, `,
        `the tool accelerating ${hsNum((r.spec.dynamic || {}).accel || 2)} m/s² up or down, within the ${lim === "rated" ? "rated (continuous)" : "peak"} torque. `,
        `Dotted grey: the same poses standing still, the Load test scan's payload at the same limit: the gap is what the acceleration costs (the load feels heavier, and the arm and its rotors need torque to speed up).`)) : null,
    h("div", { class: "card-title", style: "margin-top:10px" }, "Every metric ", h("span", { class: "hint" }, "median over the poses [10th, 90th percentile]")), h("div", { class: "hs-des-res-wrap" }, table),
    h("div", { class: "card-title", style: "margin-top:12px" }, "Method: equation and simulation ", h("span", { class: "hint" }, "each metric computed twice, independently")), h("div", { class: "hs-des-res-wrap" }, methods), xval,
    h("div", { class: "row-actions" }, h("button", { class: "btn small", onclick: () => dl(r.markdown, `drive-study-${lab("robot")}.md`, "text/markdown") }, "Download the report (.md)")));
}

function hsTraceSvg(traces, ink, lab) {     // the trapped hand: force against time, the equation (line) and the simulation (rings), per design
  const W = 520, H = 210, l = 46, rt = 12, tp = 10, bt = 34;
  const tmax = Math.max(...traces.map((t) => Math.max(...t.equation.t, ...t.simulation.t))) * 1e3, fmax = Math.max(...traces.map((t) => Math.max(...t.equation.F, ...t.simulation.F)));
  const X = (t) => l + (W - l - rt) * (1e3 * t) / tmax, Y = (f) => tp + (H - tp - bt) * (1 - f / (fmax * 1.08));
  const ns = "http://www.w3.org/2000/svg", el = (n, a) => { const e = document.createElementNS(ns, n); for (const [k, v] of Object.entries(a)) e.setAttribute(k, v); return e; };
  const svg = el("svg", { viewBox: `0 0 ${W} ${H}`, width: "100%", class: "hs-trace", role: "img", "aria-label": "force on a trapped hand against time: equation and simulation" });
  const step = (x) => { const p = Math.pow(10, Math.floor(Math.log10(x))); return [1, 2, 5, 10].map((m) => m * p).find((s) => x / s <= 6); };
  const ft = step(fmax), tt = step(tmax);
  for (let f = 0; f <= fmax * 1.08; f += ft) { svg.append(el("line", { x1: l, x2: W - rt, y1: Y(f), y2: Y(f), class: "g" })); const t = el("text", { x: l - 5, y: Y(f) + 3, "text-anchor": "end" }); t.textContent = hsNum(f); svg.append(t); }
  for (let x = 0; x <= tmax + 1e-9; x += tt) { const t = el("text", { x: X(x / 1e3), y: H - bt + 14, "text-anchor": "middle" }); t.textContent = hsNum(x); svg.append(t); }
  svg.append(el("line", { x1: l, x2: W - rt, y1: H - bt, y2: H - bt, class: "a" }), el("line", { x1: l, x2: l, y1: tp, y2: H - bt, class: "a" }));
  const xl = el("text", { x: (l + W - rt) / 2, y: H - 4, "text-anchor": "middle" }); xl.textContent = "time from contact (ms)"; svg.append(xl);
  const yl = el("text", { x: 11, y: (tp + H - bt) / 2, "text-anchor": "middle", transform: `rotate(-90 11 ${(tp + H - bt) / 2})` }); yl.textContent = "force on the hand (N)"; svg.append(yl);
  for (const t of traces) {
    const c = ink(t.arch);
    svg.append(el("polyline", { points: t.equation.t.map((x, i) => `${X(x).toFixed(1)},${Y(t.equation.F[i]).toFixed(1)}`).join(" "), fill: "none", stroke: c, "stroke-width": "1.6" }));
    t.simulation.t.forEach((x, i) => { if (i % 2) return; const ci = el("circle", { cx: X(x), cy: Y(t.simulation.F[i]), r: 2.4, fill: "none", stroke: c, "stroke-width": "1" }); svg.append(ci); });
    for (const [k, fill] of [["t_detect", "white"], ["t_stop", c]]) if (t[k] !== null && t[k] !== undefined && 1e3 * t[k] <= tmax) { const x = X(t[k]); svg.append(el("path", { d: `M${x - 4},${H - bt - 7} L${x + 4},${H - bt - 7} L${x},${H - bt} Z`, fill, stroke: c })); }
    const tip = el("title", {}); tip.textContent = `${lab(t.arch)}: peak ${hsNum(t.peak)} N (equation), ${hsNum(t.peak_sim)} N (simulation)`; svg.lastChild && svg.append(tip);
  }
  return svg;
}


const hsLim = () => (typeof LT !== "undefined" && LT.scanKey) || localStorage.getItem("ws.limit") || "rated";
const hsSeries = (d, standing) => { const by = d.reach && d.reach.by, k = hsLim() + (standing ? "0" : "");   // a design's payload bins at the shared limit
  return by && by[k] ? by[k] : standing ? null : { p10: d.reach.p10, median: d.reach.median }; };
function hsLimSeg() {   // the torque limit, shared with the Load test
  return h("span", { class: "row-actions" }, h("span", { class: "hint" }, "payload against the"),
    h("span", { class: "seg small" }, ...[["rated", "rated torque", "continuous: what the drives hold for ever without overheating (the Load test's default)"], ["peak", "peak torque", "for a moment: how arm makers rate payload"]]
      .map(([v, t, tip]) => h("button", { class: hsLim() === v ? "active" : "", title: tip, onclick: () => tqSetLimit(v) }, t))), h("span", { class: "hint" }, "(shared with the Load test)"));
}

function hsNeed(designs) {   // per design: does it carry the working condition's payload at every reach up to the asked one (10th percentile of each reach bin)
  const nd = HS.des.need || {}, kg = +nd.kg, R = +nd.reach;
  if (!(kg > 0 && R > 0)) return null;
  const out = {};
  for (const d of designs) { if (!d.reach) continue; const w = d.reach.reach.length > 1 ? d.reach.reach[1] - d.reach.reach[0] : 0;
    const S = hsSeries(d), b = d.reach.reach.map((x, i) => [x, S.p10[i]]).filter(([x, v]) => x - w / 2 < R && v !== null);     // every bin that reaches into [0, R]
    out[d.name] = b.length ? { ok: b.every(([, v]) => v >= kg), worst: Math.min(...b.map(([, v]) => v)), at: b.reduce((a, c) => (c[1] < a[1] ? c : a))[0] } : null; }
  return { kg, R, by: out };
}


function hsReachSvg(designs, ink, lab, accel, need) {   // the payload over the reach: per design the rated payload (10th percentile, line) and the band up to the median
  const ds = designs.filter((d) => d.reach); if (!ds.length) return null;
  const W = 560, H = 230, l = 46, rt = 12, tp = 10, bt = 36;
  const SS = ds.map((d) => hsSeries(d)), S0 = ds.map((d) => hsSeries(d, true)), lim = hsLim();
  const xs = ds.flatMap((d) => d.reach.reach), ys = SS.flatMap((S) => S.median.concat(S.p10)).concat(S0.flatMap((S) => (S ? S.p10 : []))).filter((y) => y !== null);
  const xa = Math.min(...xs), xb = Math.max(...xs), ymax = Math.max(...ys) * 1.08 || 1;
  const X = (x) => l + (W - l - rt) * (x - xa) / ((xb - xa) || 1), Y = (y) => H - bt - (H - bt - tp) * y / ymax;
  const ns = "http://www.w3.org/2000/svg", el = (n, a) => { const e = document.createElementNS(ns, n); for (const [k, v] of Object.entries(a)) e.setAttribute(k, v); return e; };
  const svg = el("svg", { viewBox: `0 0 ${W} ${H}`, width: "100%", class: "hs-trace", role: "img", "aria-label": "payload over the reach, per design" });
  const step = ymax > 8 ? 2 : ymax > 4 ? 1 : 0.5;
  for (let y = 0; y <= ymax; y += step) { svg.append(el("line", { x1: l, x2: W - rt, y1: Y(y), y2: Y(y), class: "g" })); const t = el("text", { x: l - 5, y: Y(y) + 3, "text-anchor": "end" }); t.textContent = hsNum(y); svg.append(t); }
  { const m = xb - xa, r = Math.pow(10, Math.floor(Math.log10(m / 4))), st = [1, 2, 2.5, 5, 10].map((x) => x * r).find((x) => m / x <= 6);
    for (let x = Math.ceil(xa / st) * st; x <= xb + 1e-9; x += st) { const t = el("text", { x: X(x), y: H - bt + 14, "text-anchor": "middle" }); t.textContent = hsNum(x, 2); svg.append(t); } }
  svg.append(el("line", { x1: l, x2: W - rt, y1: H - bt, y2: H - bt, class: "a" }), el("line", { x1: l, x2: l, y1: tp, y2: H - bt, class: "a" }));
  const xl = el("text", { x: (l + W - rt) / 2, y: H - 4, "text-anchor": "middle" }); xl.textContent = "reach: the tool's distance from the base axis (m)"; svg.append(xl);
  const yl = el("text", { x: 11, y: (tp + H - bt) / 2, "text-anchor": "middle", transform: `rotate(-90 11 ${(tp + H - bt) / 2})` }); yl.textContent = `payload, ${lim} torque (kg)`; svg.append(yl);
  if (need) { const x2 = X(Math.min(need.R, xb)); if (need.kg <= ymax) { svg.append(el("polyline", { points: `${X(xa)},${Y(need.kg)} ${x2},${Y(need.kg)} ${x2},${H - bt}`, fill: "none", stroke: "currentColor", "stroke-width": "1.5", "stroke-dasharray": "5 3" }));
    const t = el("text", { x: x2 - 4, y: Y(need.kg) - 5, "text-anchor": "end" }); t.textContent = `asked: ${hsNum(need.kg)} kg to ${hsNum(need.R, 2)} m`; svg.append(t); } }
  // standing still: the Load test scan's payload at the same limit (grey, dotted), under the line accelerating
  ds.forEach((d, j) => { const s0 = S0[j]; if (!s0 || j > 0 && ds.length > 1) return;
    const ix = d.reach.reach.map((_, i) => i).filter((i) => s0.p10[i] !== null);
    svg.append(el("polyline", { points: ix.map((i) => `${X(d.reach.reach[i]).toFixed(1)},${Y(s0.p10[i]).toFixed(1)}`).join(" "), fill: "none", stroke: "#6b7280", "stroke-width": "1.5", "stroke-dasharray": "2 3" }));
    if (ix.length) { const i = ix[0], t = el("text", { x: X(d.reach.reach[i]) + 4, y: Y(s0.p10[i]) - 5, "text-anchor": "start", fill: "#6b7280" }); t.textContent = "standing still (the Load test)"; svg.append(t); } });
  ds.forEach((d, j) => { const c = ink(d.name), R = { ...d.reach, ...SS[j] }, ok = R.reach.map((_, i) => R.p10[i] !== null && R.median[i] !== null);
    const idx = R.reach.map((_, i) => i).filter((i) => ok[i]);
    if (idx.length > 1 && ds.length === 1) svg.append(el("polygon", { points: idx.map((i) => `${X(R.reach[i]).toFixed(1)},${Y(R.median[i]).toFixed(1)}`).concat(idx.slice().reverse().map((i) => `${X(R.reach[i]).toFixed(1)},${Y(R.p10[i]).toFixed(1)}`)).join(" "), fill: c, "fill-opacity": ".12", stroke: "none" }));
    svg.append(el("polyline", { points: idx.map((i) => `${X(R.reach[i]).toFixed(1)},${Y(R.p10[i]).toFixed(1)}`).join(" "), fill: "none", stroke: c, "stroke-width": "2", "stroke-dasharray": ["", "6 3", "2 2", "8 2 2 2"][j % 4] }));
    idx.forEach((i) => { const ci = el("circle", { cx: X(R.reach[i]), cy: Y(R.p10[i]), r: 4, fill: c, stroke: "white", "stroke-width": "1.5" });
      const tt = el("title", {}); tt.textContent = `${lab(d.name)}, reach ${hsNum(R.reach[i], 2)} m (${R.n[i]} poses), ${lim} torque, accelerating ${hsNum(accel)} m/s²: 90 % of the poses ${hsNum(R.p10[i])} kg, median ${hsNum(R.median[i])} kg${S0[j] && S0[j].p10[i] !== null ? `; standing still ${hsNum(S0[j].p10[i])} kg` : ""}`; ci.append(tt); svg.append(ci); }); });
  return svg;
}

