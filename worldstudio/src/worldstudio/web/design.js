"use strict";
// The Design tab: the analysis settings (robot model, materials, load test, motors), a run of design_check.py (a process
// of its own, design_web.py) and its report: mass and torque budget, the strength of each link, the weight / strength
// trade-off. The form is built from a saved check's settings and read back from the page when saved: the server keeps
// the settings as NAME.design.yaml in the workspace's design/ folder.

const DS = { list: null, name: "", info: null, report: null, md: null, poll: null, tab: false };
const DS_DEFAULT = { payload: { mass: 1, com: [0, 0, 0.1] }, safety_factor: 2, motion: { speed_fraction: 0.5, accel: 8 },
  materials: { default: "aluminium 6061-T6" }, shell: "auto", motors: { included_in_links: false }, fem: { max_elems: 60000, cases: 2 } };
const dsN = (el, d) => { const v = parseFloat(el.value); return Number.isFinite(v) ? v : d; };
const dsSay = (t, kind) => { const el = $("#ds-say"); el.textContent = t || ""; el.className = "hint " + (kind || ""); };

function dsField(label, input, hint) {
  return h("label", { class: "ds-f" }, h("span", { class: "k" }, label), input, hint ? h("span", { class: "hint" }, hint) : null);
}
const dsInput = (value, attrs = {}) => h("input", { type: "text", value: value === undefined || value === null ? "" : String(value), ...attrs });
const dsSelect = (opts, value, attrs = {}) => {
  const s = h("select", attrs, opts.map((o) => h("option", { value: o.value ?? o, selected: (o.value ?? o) === value }, o.label ?? o)));
  s.value = value;
  return s;
};

// ---------- the list and the form ----------
async function dsRefresh(force) {
  const at = performance.now();
  const r = await act("design_list");
  if (!r.ok) return;
  DS.list = r;
  const sig = JSON.stringify([r.specs, r.urdfs.length, DS.name]);
  if (!force && sig === DS.listSig) return dsJob(r.job, at);
  DS.listSig = sig;
  $("#ds-dir").textContent = r.dir;
  $("#ds-list").replaceChildren(...(r.specs.length ? r.specs.map((x) => h("div", { class: "rp-rec" + (x.name === DS.name ? " selected" : ""), onclick: () => dsOpen(x.name) },
    h("span", { class: "name" }, x.name), h("span", { class: "hint" }, new Date(x.mtime * 1000).toLocaleString()),
    h("span", { class: "meta" }, x.report ? "has a report" : "not run"))) : [h("div", { class: "empty" }, "No design checks yet: choose a model below, then Save.")]));
  const sol = r.solvers || {};
  $("#ds-solvers").textContent = "FEM solvers here: " + [["cudss", "cuDSS (GPU)"], ["pardiso", "Pardiso (CPU)"], ["pyamg", "AMG-CG (CPU)"]]
    .map(([k, n]) => `${n} ${sol[k] ? "yes" : "no"}`).join(", ") + ". The first that works is used.";
  if (!DS.form) dsBuild(DS_DEFAULT, "");
  dsJob(r.job, at);
}

async function dsOpen(name) {
  const r = await act("design_get", { name });
  if (!r.ok) return;
  DS.name = name;
  DS.report = r.report;
  DS.md = r.markdown;
  await dsBuild(r.spec, r.urdf_abs);
  dsReport();
  DS.listSig = ""; dsRefresh();
}

function dsNew() {
  DS.name = ""; DS.report = null; DS.md = null;
  dsBuild(DS_DEFAULT, "");
  dsReport();
  DS.listSig = ""; dsRefresh();
}

// the form from a spec (what a saved check holds): urdfAbs is the model's file
async function dsBuild(spec, urdfAbs) {
  spec = { ...DS_DEFAULT, ...spec, payload: { ...DS_DEFAULT.payload, ...(spec.payload || {}) }, motion: { ...DS_DEFAULT.motion, ...(spec.motion || {}) },
    materials: { ...DS_DEFAULT.materials, ...(spec.materials || {}) }, motors: { ...(spec.motors || {}) }, fem: { ...DS_DEFAULT.fem, ...(spec.fem || {}) } };
  const L = DS.list || { urdfs: [], materials: {} };
  const f = DS.form = {};
  // 1. model
  const urdfs = L.urdfs.map((u) => ({ value: u.path, label: `${u.label}  (${u.root})` }));
  if (urdfAbs && !urdfs.some((u) => u.value === urdfAbs)) urdfs.unshift({ value: urdfAbs, label: urdfAbs });
  f.name = dsInput(DS.name, { placeholder: "a name, e.g. crx10ia", maxlength: 60 });
  f.urdf = dsSelect([{ value: "", label: "choose the robot's URDF …" }, ...urdfs], urdfAbs || "", { onchange: () => dsInspect() });
  f.pmass = dsInput(spec.payload.mass, { size: 6 });
  f.pcom = spec.payload.com.map((c) => dsInput(c, { size: 5 }));
  f.sf = dsInput(spec.safety_factor, { size: 5 });
  $("#ds-model").replaceChildren(
    dsField("Robot model (URDF)", f.urdf, "the arm's links, joints, masses and meshes; designed in any CAD, exported to URDF"),
    h("div", { id: "ds-info", class: "hint" }),
    h("div", { class: "ds-row" },
      dsField("Payload kg", f.pmass, "at the tool, in the last link's frame"),
      dsField("Payload centre of mass m (x, y, z)", h("span", { class: "ds-trio" }, f.pcom)),
      dsField("Safety factor asked", f.sf, "yield / stress that every link must keep")));
  // 3. load test
  f.speed = dsInput(spec.motion.speed_fraction, { size: 5 });
  f.accel = dsInput(Array.isArray(spec.motion.accel) ? spec.motion.accel.join(", ") : spec.motion.accel, { size: 14 });
  f.elems = dsInput(spec.fem.max_elems, { size: 7 });
  f.cases = dsInput(spec.fem.cases, { size: 3 });
  f.samples = dsInput(1500, { size: 6 });
  f.sweep = h("div", { class: "ds-sweep" });
  $("#ds-load").replaceChildren(
    h("div", { class: "ds-row" },
      dsField("Speed, share of each joint's limit", f.speed, "all joints at once: a bound"),
      dsField("Acceleration rad/s², one number or one per joint", f.accel, "the peak the process asks"),
      dsField("Sampled poses", f.samples, "of the reachable space, worst case kept")),
    h("div", { class: "ds-row" },
      dsField("FEM bricks at most", f.elems, "more: finer, slower"),
      dsField("FEM load cases per link", f.cases, "the worst poses of the sampled ones")),
    h("div", { class: "ds-sub" }, "Trade-off sweep ", h("span", { class: "hint" }, "one link made lighter: its wall thickness in mm (solid = no hollowing), the weight against the strength"),
      f.sweep, h("button", { class: "btn small", onclick: () => dsSweepRow(null, "") }, "Add a link")));
  // motors
  f.included = h("input", { type: "checkbox", checked: !!spec.motors.included_in_links });
  f.mcat = h("div", { class: "ds-cat" });
  f.mjoints = h("div", { class: "ds-joints" });
  $("#ds-motors").replaceChildren(
    h("label", { class: "ds-f inline" }, f.included, h("span", {}, "the URDF's link masses already include the drives"), h("span", { class: "hint" }, "off: the catalog's motor masses are added at each joint")),
    f.mcat,
    h("button", { class: "btn small", onclick: () => dsMotorRow(f.mcat, "", {}) }, "Add a motor"),
    h("div", { class: "hint" }, "Torques at the output side: peak and rated N·m, max speed rad/s, mass kg, efficiency; gear ratio only if the figures are the motor's own."),
    f.mjoints);
  for (const [k, v] of Object.entries(spec.motors.catalog || {})) dsMotorRow(f.mcat, k, v);
  f.pending = spec;
  if (urdfAbs) await dsInspect(true);
  else dsMaterials(spec);
}

async function dsInspect(keep) {
  const f = DS.form, u = f.urdf.value;
  if (!u) { DS.info = null; $("#ds-info").textContent = ""; return dsMaterials(f.pending || DS_DEFAULT); }
  const r = await act("design_inspect", { urdf: u });
  if (!r.ok) { DS.info = null; return dsMaterials(f.pending || DS_DEFAULT); }
  DS.info = r;
  $("#ds-info").textContent = `${r.robot || "robot"}: ${r.joints.length} moving joints (${r.joints.map((j) => j.name).join(", ")}), links' mass ${r.mass.toFixed(2)} kg.`;
  dsMaterials(keep ? f.pending : dsCollect(true));
  dsJoints(keep ? f.pending : dsCollect(true));
}

// 2. materials (the default, per link, a custom one)
function dsMaterials(spec) {
  const f = DS.form, mats = Object.entries((DS.list && DS.list.materials) || {}), cat = (spec.materials && spec.materials.catalog) || {};
  f.customs = h("div", { class: "ds-cat" });
  const all = () => [...mats.map(([k]) => k), ...Array.from(f.customs.querySelectorAll(".ds-mat-name")).map((e) => e.value.trim()).filter(Boolean)];
  f.matNames = all;
  f.mdefault = dsSelect(all(), (spec.materials && spec.materials.default) || "aluminium 6061-T6");
  f.props = h("div", { class: "hint mono" });
  const showProps = () => {
    const m = Object.fromEntries(mats);
    const c = Array.from(f.customs.querySelectorAll(".ds-mat")).find((r) => r.querySelector(".ds-mat-name").value.trim() === f.mdefault.value);
    const p = m[f.mdefault.value] || (c && { E: dsN(c.querySelector('[data-k="E"]'), 0) * 1e9, rho: dsN(c.querySelector('[data-k="rho"]'), 0), yield: dsN(c.querySelector('[data-k="yield"]'), 0) * 1e6 });
    f.props.textContent = p ? `E ${(p.E / 1e9).toFixed(0)} GPa, density ${p.rho.toFixed(0)} kg/m³, yield ${(p.yield / 1e6).toFixed(0)} MPa. Typical handbook values: set the supplier's for a part you will make.` : "";
  };
  f.mdefault.addEventListener("change", showProps);
  f.linkMats = h("div", { class: "ds-links" });
  f.matRefresh = () => {   // the lists of materials follow the custom ones
    const names = all();
    for (const s of [f.mdefault, ...f.linkMats.querySelectorAll("select")]) {
      const cur = s.value, def = s === f.mdefault ? [] : [{ value: "", label: "default" }];
      s.replaceChildren(...[...def, ...names.map((n) => ({ value: n, label: n }))].map((o) => h("option", { value: o.value }, o.label)));
      s.value = names.includes(cur) || cur === "" ? cur : s === f.mdefault ? names[0] : "";
    }
    showProps();
  };
  for (const [k, v] of Object.entries(cat)) dsCustomMat(k, { E: v.E / 1e9, nu: v.nu, rho: v.rho, yield: v.yield / 1e6 });
  const shell = (spec.shell === null || spec.shell === "solid") ? "solid" : spec.shell === undefined ? "auto" : spec.shell;
  f.shell = dsInput(shell === "auto" || shell === "solid" ? "" : shell, { size: 5 });
  f.shellMode = dsSelect([{ value: "auto", label: "auto: the wall that weighs what the URDF says" }, { value: "solid", label: "solid" }, { value: "mm", label: "a wall of … mm" }],
    shell === "auto" || shell === "solid" ? shell : "mm", { onchange: () => f.shell.classList.toggle("hidden", f.shellMode.value !== "mm") });
  f.shell.classList.toggle("hidden", f.shellMode.value !== "mm");
  f.geometry = dsSelect([{ value: "collision", label: "the URDF's collision shapes (simplified)" }, { value: "visual", label: "the URDF's visual meshes (the real geometry)" }], spec.geometry || "collision");
  $("#ds-mat").replaceChildren(
    h("div", { class: "ds-row" }, dsField("Material of the links", f.mdefault), dsField("Link shape for the FEM", h("span", { class: "ds-trio" }, [f.shellMode, f.shell]), "hollowed from the mesh by a wall thickness"),
      dsField("Meshes the FEM is built on", f.geometry, "a URDF with simplified collision shapes: use the visual ones")),
    f.props,
    h("div", { class: "ds-sub" }, "Another material for one link ", f.linkMats),
    h("div", { class: "ds-sub" }, "Your own materials ", h("span", { class: "hint" }, "E in GPa, density kg/m³, yield MPa"), f.customs,
      h("button", { class: "btn small", onclick: () => dsCustomMat("", { E: 70, nu: 0.33, rho: 2700, yield: 200 }) }, "Add a material")));
  dsLinkMats(spec);
  f.matRefresh();
  dsSweeps(spec);
}

function dsCustomMat(name, v) {
  const f = DS.form, g = (k, w) => h("input", { type: "text", "data-k": k, size: w, value: String(v[k]), onchange: () => f.matRefresh() });
  const nm = h("input", { type: "text", class: "ds-mat-name", size: 18, value: name, placeholder: "name, e.g. SUS304", onchange: () => f.matRefresh() });
  const row = h("div", { class: "ds-mat" }, nm, h("span", { class: "hint" }, "E"), g("E", 5), h("span", { class: "hint" }, "ν"), g("nu", 4), h("span", { class: "hint" }, "ρ"), g("rho", 6),
    h("span", { class: "hint" }, "yield"), g("yield", 5), h("button", { class: "btn small danger", onclick: () => { row.remove(); f.matRefresh(); } }, "✕"));
  f.customs.append(row);
}

function dsLinks() { return DS.info ? DS.info.joints.map((j) => j.child) : []; }
function dsLinkMats(spec) {
  const f = DS.form, per = (spec.materials && spec.materials.links) || {};
  f.linkMats.replaceChildren(...dsLinks().map((l) => h("label", { class: "ds-f inline", "data-link": l }, h("span", { class: "k" }, l), dsSelect([{ value: "", label: "default" }, ...f.matNames().map((n) => ({ value: n, label: n }))], per[l] || "", { "data-mat": "1" }))));
  if (!dsLinks().length) f.linkMats.replaceChildren(h("span", { class: "hint" }, "(choose the model first)"));
}

// per-joint motors
function dsMotorRow(box, name, v) {
  const g = (k, w, d) => h("input", { type: "text", "data-k": k, size: w, value: v[k] === undefined ? d : String(v[k]), onchange: () => dsJoints(dsCollect(true)) });
  const nm = h("input", { type: "text", class: "ds-motor-name", size: 14, value: name, placeholder: "name", onchange: () => dsJoints(dsCollect(true)) });
  const row = h("div", { class: "ds-motor" }, nm, h("span", { class: "hint" }, "peak"), g("peak_torque", 5, ""), h("span", { class: "hint" }, "rated"), g("rated_torque", 5, ""),
    h("span", { class: "hint" }, "speed"), g("max_speed", 5, ""), h("span", { class: "hint" }, "kg"), g("mass", 5, ""), h("span", { class: "hint" }, "eff."), g("efficiency", 4, "1"),
    h("span", { class: "hint" }, "gear"), g("gear", 4, ""), h("button", { class: "btn small danger", onclick: () => { row.remove(); dsJoints(dsCollect(true)); } }, "✕"));
  box.append(row);
}
function dsJoints(spec) {
  const f = DS.form, names = Array.from(f.mcat.querySelectorAll(".ds-motor-name")).map((e) => e.value.trim()).filter(Boolean);
  const cur = (spec.motors && spec.motors.joints) || {};
  f.mjoints.replaceChildren(...(DS.info ? DS.info.joints : []).map((j) => h("label", { class: "ds-f inline", "data-joint": j.name }, h("span", { class: "k" }, j.name),
    dsSelect([{ value: "", label: "no motor" }, ...names.map((n) => ({ value: n, label: n }))], names.includes((cur[j.name] || {}).motor) ? cur[j.name].motor : "", { "data-motor": "1" }),
    h("span", { class: "hint" }, j.effort ? `URDF limit ${j.effort} N·m` : ""))));
}

// the sweep rows
function dsSweeps(spec) { DS.form.sweep.replaceChildren(); for (const [k, v] of Object.entries(spec.sweep || {})) dsSweepRow(k, v.join(", ")); }
function dsSweepRow(link, walls) {
  const sel = dsSelect([{ value: "", label: "link …" }, ...dsLinks().map((l) => ({ value: l, label: l }))], link || "");
  const row = h("div", { class: "ds-sweeprow" }, sel, dsInput(walls, { size: 22, placeholder: "solid, 10, 8, 6, 4" }), h("span", { class: "hint" }, "mm"),
    h("button", { class: "btn small danger", onclick: () => row.remove() }, "✕"));
  DS.form.sweep.append(row);
}

// the settings the page holds, as a spec (keep: tolerate half-filled; for rebuilding a part of the form)
function dsCollect(keep) {
  const f = DS.form, num = (el, d) => dsN(el, d);
  const spec = { urdf: f.urdf.value, payload: { mass: num(f.pmass, 0), com: f.pcom.map((e) => num(e, 0)) }, safety_factor: num(f.sf, 2) };
  const acc = f.accel.value.split(/[,\s]+/).filter(Boolean).map(Number);
  spec.motion = { speed_fraction: num(f.speed, 1), accel: acc.length > 1 ? acc : acc[0] || 8 };
  const catalog = {};
  for (const r of f.customs.querySelectorAll(".ds-mat")) {
    const n = r.querySelector(".ds-mat-name").value.trim();
    if (n) catalog[n] = { E: num(r.querySelector('[data-k="E"]'), 70) * 1e9, nu: num(r.querySelector('[data-k="nu"]'), 0.3), rho: num(r.querySelector('[data-k="rho"]'), 2700), yield: num(r.querySelector('[data-k="yield"]'), 200) * 1e6 };
  }
  const links = {};
  for (const l of f.linkMats.querySelectorAll("[data-link]")) if (l.querySelector("select").value) links[l.dataset.link] = l.querySelector("select").value;
  spec.materials = { default: f.mdefault.value, ...(Object.keys(links).length ? { links } : {}), ...(Object.keys(catalog).length ? { catalog } : {}) };
  spec.geometry = f.geometry.value;
  spec.shell = f.shellMode.value === "mm" ? num(f.shell, 5) : f.shellMode.value;
  const mcat = {};
  for (const r of f.mcat.querySelectorAll(".ds-motor")) {
    const n = r.querySelector(".ds-motor-name").value.trim();
    if (!n) continue;
    const m = {};
    for (const k of ["peak_torque", "rated_torque", "max_speed", "mass", "efficiency", "gear"]) { const e = r.querySelector(`[data-k="${k}"]`); if (e.value.trim() !== "") m[k] = num(e, 0); }
    mcat[n] = m;
  }
  const mj = {};
  for (const l of f.mjoints.querySelectorAll("[data-joint]")) if (l.querySelector("select").value) mj[l.dataset.joint] = { motor: l.querySelector("select").value };
  spec.motors = { included_in_links: f.included.checked, ...(Object.keys(mcat).length ? { catalog: mcat, joints: mj } : {}) };
  spec.fem = { max_elems: Math.round(num(f.elems, 60000)), cases: Math.round(num(f.cases, 2)) };
  const sweep = {};
  for (const r of f.sweep.querySelectorAll(".ds-sweeprow")) {
    const l = r.querySelector("select").value, w = r.querySelector("input").value.split(/[,\s]+/).filter(Boolean).map((x) => (x === "solid" ? "solid" : Number(x)));
    if (l && w.length && !(w.some((x) => x !== "solid" && !Number.isFinite(x)))) sweep[l] = w;
  }
  if (Object.keys(sweep).length) spec.sweep = sweep;
  return spec;
}

async function dsSave() {
  const f = DS.form, name = f.name.value.trim();
  if (!name) { dsSay("give the check a name first", "warn-text"); f.name.focus(); return null; }
  if (!f.urdf.value) { dsSay("choose the robot model first", "warn-text"); return null; }
  const r = await act("design_save", { name, spec: dsCollect() });
  if (!r.ok) return null;
  DS.name = r.name;
  f.name.value = r.name;
  dsSay(`saved as ${r.name}.design.yaml`);
  DS.listSig = ""; dsRefresh();
  return r.name;
}

async function dsRun(fem) {
  const name = await dsSave();
  if (!name) return;
  DS.report = null; DS.md = null; dsReport();
  const at = performance.now();
  const r = await act("design_run", { name, fem, samples: dsN(DS.form.samples, 1500) });
  if (r.ok) dsJob(r.job, at);
}

// ---------- the run ----------
function dsJob(job, at) {   // an answer that was asked before the one shown is stale: it does not replace it
  if (at !== undefined) { if (at < (DS.jobAt || 0)) return; DS.jobAt = at; }
  const box = $("#ds-job"), running = job.state === "running" || job.state === "cancelling";
  $("#ds-run").disabled = $("#ds-budget").disabled = running;
  $("#ds-cancel").classList.toggle("hidden", !running);
  if (job.state === "idle") box.replaceChildren();
  else {
    const note = { running: "running", cancelling: "cancelling", done: "finished", failed: "failed", cancelled: "cancelled" }[job.state];
    box.replaceChildren(h("div", { class: "hint" }, `${job.name}: ${note}, ${job.elapsed.toFixed(0)} s`, job.state === "failed" ? " (exit " + job.rc + ")" : ""),
      job.log.length ? h("pre", { class: "ds-log" }, job.log.slice(-14).join("\n")) : null);
  }
  if (running && !DS.poll) DS.poll = setInterval(async () => { const at = performance.now(), r = await api("/api/design_status", {}); if (r.ok) dsJob(r.job, at); }, 1500);
  if (!running && DS.poll) {
    clearInterval(DS.poll); DS.poll = null;
    if (job.state === "done" && job.name === DS.name) dsOpen(job.name);   // the report
    else if (job.state === "done") dsSay(`${job.name} finished: open it from the list`);
  }
}

// ---------- the report ----------
const dsCell = (v, nd = 1, cls) => h("td", { class: "r" + (cls ? " " + cls : "") }, v === null || v === undefined ? "–" : Number(v).toFixed(nd));
// a margin (capability / need): the colour and a mark, never the colour alone
function dsMargin(v, warn = 1.2) {
  if (v === null || v === undefined) return h("td", { class: "r" }, "–");
  const cls = v < 1 ? "bad" : v < warn ? "warn" : "ok", mark = v < 1 ? "✗ " : v < warn ? "! " : "✓ ";
  return h("td", { class: `r ds-${cls}` }, mark + (v > 99 ? "99+" : v.toFixed(2)));
}
const dsTable = (head, rows) => h("div", { class: "ds-scroll" }, h("table", { class: "t" }, h("thead", {}, h("tr", {}, head.map((t) => h("th", { class: t.startsWith(">") ? "r" : "" }, t.replace(/^>/, ""))))), h("tbody", {}, rows)));

function dsVerdicts(d) {
  const v = [];
  for (const j of d.budget.joints) for (const [what, m] of [["peak torque", j.peak_margin], ["continuous torque", j.cont_margin], ["holding torque", j.hold_margin], ["speed", j.speed_margin]]) {
    if (m !== null && m !== undefined) { if (m < 1) v.push({ bad: true, t: `${j.joint}: ${what} margin ${m.toFixed(2)} (needs 1 or more)` }); else if (m < 1.2) v.push({ bad: false, t: `${j.joint}: ${what} margin ${m.toFixed(2)} is thin` }); }
  }
  for (const s of d.links || []) if (!s.housing && s.sf !== null && s.sf < s.need) v.push({ bad: true, t: `${s.link}: safety factor ${s.sf.toFixed(2)}, ${s.need} asked` });
  return v;
}

function dsReport() {
  const box = $("#ds-report");
  if (!DS.report) { box.replaceChildren(h("div", { class: "empty" }, DS.name ? "No report yet: Run the check." : "A report appears here after a run.")); return; }
  const d = DS.report.data, sp = d.spec || {}, sf = sp.safety_factor || 2, v = dsVerdicts(d), bad = v.some((x) => x.bad);
  const out = [];
  out.push(h("div", { class: "ds-verdict " + (bad ? "bad" : v.length ? "warn" : "ok") },
    h("b", {}, bad ? "✗ Does not pass" : v.length ? "! Passes, with thin margins" : "✓ Every margin is above its limit"),
    h("span", { class: "hint" }, ` ${new Date(DS.report.mtime * 1000).toLocaleString()}` + (DS.report.stale ? " — the settings changed since this run" : "")),
    v.length ? h("ul", {}, v.map((x) => h("li", { class: x.bad ? "ds-bad" : "ds-warn" }, (x.bad ? "✗ " : "! ") + x.t))) : null));
  // what the numbers rest on
  const mats = sp.materials || {}, per = mats.links || {};
  out.push(h("div", { class: "ds-assume" }, h("b", {}, "Assumptions: "),
    `payload ${d.mass.payload.toFixed(1)} kg, safety factor asked ${sf}, speed ${(((sp.motion || {}).speed_fraction ?? 1) * 100).toFixed(0)}% of the limits, acceleration ${JSON.stringify((sp.motion || {}).accel ?? 8)} rad/s², `,
    `material ${mats.default || "aluminium 6061-T6"}${Object.keys(per).length ? " (" + Object.entries(per).map(([k, x]) => k + ": " + x).join(", ") + ")" : ""}, `,
    `meshes: ${sp.geometry || "collision"}, link shape ${sp.shell === null || sp.shell === "solid" ? "solid" : sp.shell === undefined ? "auto" : sp.shell}${typeof sp.shell === "number" ? " mm wall" : ""}, `,
    d.solver ? `FEM solver ${d.solver}. ` : "No FEM run. ", "Voxel bricks do not see a hole or a fillet smaller than a brick: a stress at a load or a support is a point of the model, not a measure."));
  for (const w of d.warnings || []) out.push(h("div", { class: "hint warn-text" }, "warning: " + w));
  // mass
  out.push(h("h4", {}, "Mass budget"), dsTable(["link (joint)", ">structure kg", ">drives kg"], [...d.mass.rows.map((r) => h("tr", {}, h("td", {}, `${r.link} (${r.joint})`), dsCell(r.structure, 2), dsCell(r.drives, 2))),
    h("tr", { class: "ds-sum" }, h("td", {}, "base and fixed parts"), dsCell(d.mass.base, 2), h("td")),
    h("tr", { class: "ds-sum" }, h("td", {}, `total, with the ${d.mass.payload.toFixed(1)} kg payload`), dsCell(d.mass.total, 2), h("td"))]));
  // torque
  out.push(h("h4", {}, "Torque budget ", h("span", { class: "hint" }, "worst of the sampled poses; margin = what the motor gives / what the load asks; 1 or more passes")),
    dsTable(["joint", ">hold N·m", ">moving N·m", ">peak N·m", ">RMS N·m", ">motor peak", ">motor cont.", ">peak margin", ">cont. margin", ">speed margin", ">URDF limit", ">limit margin"],
      d.budget.joints.map((j) => h("tr", {}, h("td", { class: "mono" }, j.joint), dsCell(j.static), dsCell(j.dynamic), dsCell(j.peak), dsCell(j.rms), dsCell(j.cap_peak), dsCell(j.cap_cont), dsMargin(j.peak_margin), dsMargin(j.cont_margin), dsMargin(j.speed_margin), dsCell(j.urdf_effort), dsMargin(j.urdf_margin)))));
  const cm = (d.capacity || {}).motor;
  if (cm) out.push(h("div", { class: "hint" }, `Payload the motors carry: ${cm.motor === null || cm.motor === undefined ? "–" : cm.motor.toFixed(1) + " kg"}${cm.joint ? ", the first limit is " + cm.joint : ""}.`));
  // strength
  if (d.links && d.links.length) {
    out.push(h("h4", {}, "Strength of each link ", h("span", { class: "hint" }, "voxel FEM at the worst sampled pose; stress = 99.5th percentile; safety factor = yield / stress")),
      dsTable(["link", "material", ">wall mm", ">kg", ">stress MPa", ">peak MPa", ">yield MPa", ">safety factor", ">tip defl. mm", "load-path check"], d.links.map((s) => {
        if (s.housing) return h("tr", {}, h("td", { class: "mono" }, s.link), h("td", {}, s.material), dsCell(s.wall_mm), dsCell(s.mass, 2), h("td", { class: "ds-na", colspan: 5 }, "joint housing: the next joint is at the support, not a beam"), h("td"));
        const need = s.need || sf;
        return h("tr", {}, h("td", { class: "mono" }, s.link), h("td", {}, s.material), dsCell(s.wall_mm), dsCell(s.mass, 2), dsCell(s.stress / 1e6), dsCell(s.peak / 1e6), dsCell(s.yield_ / 1e6, 0),
          h("td", { class: `r ds-${s.sf < need ? "bad" : s.sf < need * 1.2 ? "warn" : "ok"}` }, (s.sf < need ? "✗ " : s.sf < need * 1.2 ? "! " : "✓ ") + s.sf.toFixed(2)),
          dsCell(s.deflection_mm, 2), h("td", { class: "hint" }, `F ${(s.load_force_err * 100).toFixed(0)}%, M ${(s.load_moment_err * 100).toFixed(0)}%`));
      })));
    for (const s of d.links) for (const w of s.warnings || []) out.push(h("div", { class: "hint warn-text" }, `${s.link}: ${w}`));
    out.push(h("div", { class: "hint" }, "Load-path check: the FEM support reaction against the rigid-body dynamics' load on the link; a few percent is expected."));
    const lc = (d.capacity || {}).links || {};
    if (Object.keys(lc).length) out.push(h("div", { class: "hint" }, "Payload each link carries at the safety factor asked: " + Object.entries(lc).map(([k, x]) => `${k} ${x === null ? "no limit" : x.toFixed(1) + " kg"}`).join(", ") + "."));
  }
  // trade-off
  for (const [link, rows] of Object.entries(d.sweep || {})) {
    out.push(h("h4", {}, `Trade-off: ${link} `, h("span", { class: "hint" }, "lighter wall against strength, deflection, the motors' margin and the payload")), dsChart(link, rows, sf),
      dsTable(["material", ">wall mm", ">link kg", ">arm kg", ">stress MPa", ">safety factor", ">tip defl. mm", ">min motor margin", ">payload kg", "limited by"], rows.map((t) => h("tr", {}, h("td", {}, t.material), dsCell(t.wall_mm), dsCell(t.link_mass, 2), dsCell(t.arm_mass, 2), dsCell(t.stress / 1e6),
        h("td", { class: `r ds-${t.sf < sf ? "bad" : t.sf < sf * 1.2 ? "warn" : "ok"}` }, (t.sf < sf ? "✗ " : t.sf < sf * 1.2 ? "! " : "✓ ") + t.sf.toFixed(2)), dsCell(t.deflection_mm, 2), dsMargin(t.min_motor_margin), dsCell(t.payload_capacity), h("td", {}, t.limit || "–")))));
  }
  if (DS.md) out.push(h("div", { class: "ds-actions" }, h("button", { class: "btn small", onclick: () => dsDownload(DS.name + ".md", DS.md, "text/markdown") }, "Download as Markdown"),
    h("button", { class: "btn small", onclick: () => dsDownload(DS.name + ".json", JSON.stringify(DS.report.data, null, 1), "application/json") }, "Download the numbers (JSON)")));
  box.replaceChildren(...out);
}

function dsDownload(name, text, type) {
  const a = h("a", { href: URL.createObjectURL(new Blob([text], { type })), download: name });
  document.body.append(a); a.click(); a.remove();
}

// link mass (x) against safety factor (y), a line per material; the asked factor a dashed line; a table below holds the same numbers
function dsChart(link, rows, need) {
  const W = 560, H = 220, m = { l: 46, r: 14, t: 24, b: 34 }, pts = rows.filter((r) => r.sf !== null && r.link_mass !== null);
  if (pts.length < 2) return h("span");
  const xs = pts.map((p) => p.link_mass), ys = pts.map((p) => p.sf).concat([need]);
  const x0 = Math.min(...xs), x1 = Math.max(...xs), y1 = Math.max(...ys) * 1.08, X = (v) => m.l + (x1 === x0 ? 0.5 : (v - x0) / (x1 - x0)) * (W - m.l - m.r), Y = (v) => m.t + (1 - v / y1) * (H - m.t - m.b);
  const NS = "http://www.w3.org/2000/svg", el = (t, a, ...k) => { const e = document.createElementNS(NS, t); for (const [n, v] of Object.entries(a || {})) e.setAttribute(n, v); e.append(...k); return e; };
  const svg = el("svg", { viewBox: `0 0 ${W} ${H}`, class: "ds-chart", role: "img", "aria-label": `${link}: safety factor against link mass` });
  const mats = [...new Set(pts.map((p) => p.material))], colors = ["#2563eb", "#b45309", "#15803d", "#7c3aed"];
  for (let i = 0; i <= 4; i++) { const v = (y1 * i) / 4; svg.append(el("line", { x1: m.l, x2: W - m.r, y1: Y(v), y2: Y(v), stroke: "#e5e7eb" }), el("text", { x: m.l - 6, y: Y(v) + 4, "text-anchor": "end", class: "ds-ax" }, v.toFixed(1))); }
  svg.append(el("line", { x1: m.l, x2: W - m.r, y1: Y(need), y2: Y(need), stroke: "#dc2626", "stroke-dasharray": "5 4" }), el("text", { x: W - m.r, y: Y(need) - 4, "text-anchor": "end", class: "ds-ax", fill: "#dc2626" }, `asked ${need}`));
  for (let i = 0; i <= 4; i++) { const v = x0 + ((x1 - x0) * i) / 4; svg.append(el("text", { x: X(v), y: H - 14, "text-anchor": "middle", class: "ds-ax" }, v.toFixed(2))); }
  svg.append(el("text", { x: (m.l + W - m.r) / 2, y: H - 1, "text-anchor": "middle", class: "ds-ax" }, "link mass kg"), el("text", { x: 4, y: 11, class: "ds-ax" }, "safety factor"));
  mats.forEach((mat, i) => {
    const mine = pts.filter((p) => p.material === mat).sort((a, b) => a.link_mass - b.link_mass), c = colors[i % colors.length];
    svg.append(el("polyline", { points: mine.map((p) => `${X(p.link_mass)},${Y(p.sf)}`).join(" "), fill: "none", stroke: c, "stroke-width": 2 }));
    for (const p of mine) {
      const dot = el("circle", { cx: X(p.link_mass), cy: Y(p.sf), r: 4.5, fill: c, stroke: "#fff", "stroke-width": 2 }, el("title", {}, `${mat}, ${p.wall_mm === null ? "solid" : p.wall_mm + " mm wall"}: ${p.link_mass.toFixed(2)} kg, safety factor ${p.sf.toFixed(2)}`));
      svg.append(dot, el("text", { x: X(p.link_mass), y: Y(p.sf) - 9, "text-anchor": "middle", class: "ds-ax" }, p.wall_mm === null ? "solid" : +p.wall_mm.toFixed(1) + " mm"));
    }
  });
  return h("div", {}, svg, mats.length > 1 ? h("div", { class: "hint" }, mats.map((mt, i) => h("span", { class: "ds-key" }, h("i", { style: `background:${colors[i % colors.length]}` }), mt))) : null);
}

// the 3D view shows the FEA model (the CAD parts) or the simulator's robot: the button of the parts card switches (PRT.as)
function viewSrcSync(view) { PRT.as = (view && view.as) || "fea"; srcButton(); }
function srcButton() {   // at the top of the tab: the view's switch, while parts are shown
  const b = document.getElementById("ds-src");
  if (!b) return;
  b.classList.toggle("hidden", !(PRT.shown && PRT.shown.length) && PRT.as !== "sim");   // in the simulator view it stays: the way back
  b.textContent = PRT.as === "sim" ? "Show the FEA model" : "Show the simulator";
  b.title = PRT.as === "sim" ? "back to the CAD parts of the strength study (the FEA model)" : "the robot as the simulator runner has it, with its world; the CAD parts stay for the way back";
}
document.addEventListener("click", async (ev) => {
  if (!ev.target.closest("#ds-src")) return;
  const to = PRT.as === "sim" ? "fea" : "sim";
  PRT.as = to; srcButton();   // at once: the server only flips the visibility of two groups
  const r = await act("design_cad_view", { path: PRT.path, mode: to });
  if (r.ok) viewSrcSync(r.view); else { PRT.as = to === "sim" ? "fea" : "sim"; srcButton(); }
});

function renderDesignTab() {
  DS.tab = true;
  dsRefresh();
  cadRefresh();
}
// ---------- CAD parts: a STEP or STL file's parts in the 3D view; the page's list and a click in the view choose the same ones ----------
const PRT = { fea: { material: "", h_mm: 2, loads: [{ mag: 50, dir: "-z", force: [0, 0, 0], moment: [0, 0, 0] }], result: null, resultId: null }, picks: {}, mode: null, mats: {}, files: [], path: "", parts: [], meshed: [], shown: [], selected: [], q: "", kinds: { part: true, motor: true, small: true }, isolate: true, poll: null, scan: null, clicks: 0 };

async function cadRefresh() {
  const r = await act("design_cad_list");
  if (!r.ok) return;
  PRT.files = r.files; PRT.scan = r.scan; PRT.mats = r.materials || {}; PRT.urdfs = r.urdfs || [];
  viewSrcSync(r.view);
  if (r.view && r.view.source) { PRT.selected = r.view.selected; PRT.shown = r.view.shown; if (!PRT.path) PRT.path = r.view.source; }
  if (!PRT.path && r.files.length) PRT.path = r.files[0].path;
  await cadParts();
}

async function cadParts() {
  PRT.parts = [];
  if (PRT.path) {
    const r = await act("design_cad_parts", { path: PRT.path });
    if (r.ok && r.scanned) { PRT.parts = r.parts; PRT.meshed = r.meshed || []; if (r.view && r.view.source === PRT.path) { PRT.selected = r.view.selected; PRT.shown = r.view.shown; } }
  }
  if (typeof poseLoad === "function") await poseLoad();
  cadDraw();
  cadPoll(PRT.scan && (PRT.scan.state === "running" || PRT.scan.state === "cancelling"));
}

function cadPoll(on) {
  if (on && !PRT.poll) PRT.poll = setInterval(cadTick, 1200);
  if (!on && PRT.poll) { clearInterval(PRT.poll); PRT.poll = null; }
}

async function cadTick() {   // the scan's progress, and the selection a click in the 3D view made
  const was = PRT.scan && PRT.scan.state;
  const at = performance.now(), r = await api("/api/design_cad_status", {});
  if (!r.ok) return;
  PRT.scan = r.scan;
  const sel = r.view && r.view.source === PRT.path ? r.view.selected : null;
  if (r.view) {
    const pk = JSON.stringify([r.view.picks, r.view.mode, r.view.result, r.view.probe, r.view.points, r.view.jpicks, r.view.jinfo, r.view.key_part]);
    if (pk !== PRT.pickSig) { PRT.pickSig = pk; PRT.picks = r.view.picks || {}; PRT.info = r.view.pickinfo || {}; PRT.mode = r.view.mode; PRT.viewResult = r.view.result; PRT.probe = r.view.probe; PRT.points = r.view.points; PRT.jinfo = r.view.jinfo; PRT.jpicks = r.view.jpicks; PRT.keyPart = r.view.key_part || {}; if (typeof rbRender === "function" && RB.path) rbRender(); cadFea(); if (typeof studyChanged === "function" && ST.part != null) { studyChanged(); cadViz(); } }
  }
  if (was === "running" && r.scan.kind === "fea" && r.scan.state !== "running") { cadFeaDone(r.scan); return; }
  const changed = sel && JSON.stringify(sel) !== JSON.stringify(PRT.selected);
  if (sel) { PRT.selected = sel; PRT.shown = r.view.shown; }
  if (was === "running" && r.scan.state !== "running") {
    await cadParts();
    if (PRT.auto === "scan" && r.scan.kind === "scan") {   // the list is read: every part meshed next
      if (r.scan.state !== "done") { PRT.auto = null; return; }
      PRT.auto = "mesh";
      const m = await act("design_cad_mesh", { path: PRT.path, all: true });
      if (m.ok) { PRT.scan = m.scan; cadDraw(); cadPoll(true); } else PRT.auto = null;
      return;
    }
    if (PRT.auto === "mesh" && r.scan.kind === "mesh") {   // every part meshed: the structural ones shown
      PRT.auto = null;
      if (r.scan.state === "done") cadShow(PRT.parts.filter((p) => cadVisible(p) && PRT.meshed.includes(p.id)).map((p) => p.id), true);
      return;
    }
    if (PRT.afterMesh && r.scan.state === "done") { PRT.afterMesh = false; cadShow(PRT.selected.filter((i) => PRT.meshed.includes(i))); }
    return;
  }
  if (r.scan.state === "running") { if (r.scan.kind === "fea") cadRes(); else cadDraw(); }
  else if (changed) cadDraw();
}

const cadVisible = (p) => PRT.kinds[p.kind] && (!PRT.q || (p.name + " " + p.group).toLowerCase().includes(PRT.q.toLowerCase()));

function cadDraw() {
  srcButton();
  if (typeof rbOpen === "function") { rbOpen(); if (RB.path === PRT.path) setTimeout(rbRender, 0); }
  const box = $("#ds-cad"), f = PRT.files.find((x) => x.path === PRT.path), sc = PRT.scan || { state: "idle" };
  const running = sc.state === "running" || sc.state === "cancelling";
  const out = [];
  out.push(h("div", { class: "ds-row" },
    dsField("CAD file", dsSelect(PRT.files.length ? PRT.files.map((x) => ({ value: x.path, label: `${x.kind === "folder" ? "folder " : x.kind === "urdf" ? "URDF " : ""}${x.label} (${x.kind === "folder" ? `${x.count} mesh files, ` : ""}${x.mb} MB${x.scanned ? ", scanned" : ""})` })) : [{ value: "", label: "no STEP, URDF or STL found" }], PRT.path, { onchange: (ev) => { PRT.path = ev.target.value; PRT.selected = []; PRT.shown = []; cadParts(); } }),
      "a STEP file, a URDF (its meshes and joints), or a folder of STL files, from the workspace's cad/ folder, the repository's examples, or the folders of WORLDSTUDIO_CAD"),
    h("button", { class: "btn small primary", disabled: !f || running, title: "read the file's parts, mesh them all and show them in the 3D view (a few minutes for a big assembly); then choose the parts to analyse", onclick: async () => { PRT.auto = "scan"; const r = await act("design_cad_scan", { path: PRT.path }); if (r.ok) { PRT.scan = r.scan; cadDraw(); cadPoll(true); } else PRT.auto = null; } }, PRT.parts.length ? "Reload all parts" : "Load all parts"),
    running ? h("button", { class: "btn small danger", onclick: async () => { PRT.auto = null; const r = await act("design_cad_cancel"); if (r.ok) { PRT.scan = r.scan; cadDraw(); } } }, "Cancel") : null,
    h("label", { class: "btn small", title: "a STEP or STL file from this computer: kept in the workspace's cad/ folder" }, "Load a model file…",
      h("input", { type: "file", accept: ".step,.stp,.stl", style: "display:none", onchange: (ev) => cadUpload(ev.target.files[0]) }))));
  if (PRT.up) out.push(h("div", { class: "hint" }, PRT.up));
  if (running) out.push(h("div", { class: "hint" }, `${{ scan: "reading the part list of", mesh: "meshing the parts of", fea: "checking" }[sc.kind] || "working on"} ${sc.path.split("/").pop()}: ${sc.elapsed.toFixed(0)} s. It runs in processes of its own (a big assembly: a few minutes).`, sc.log.length ? h("pre", { class: "ds-log" }, sc.log.join("\n")) : null));
  else if (sc.state === "failed") out.push(h("div", { class: "hint warn-text" }, "the scan failed: ", h("pre", { class: "ds-log" }, sc.log.join("\n"))));
  if (!PRT.parts.length) { if (!running) out.push(h("div", { class: "empty" }, f ? "Not scanned yet: Scan lists the file's parts by name (STEP: about a minute for a big assembly); you then choose the ones to analyse." : "Put a STEP or STL file in the workspace's cad/ folder, or set WORLDSTUDIO_CAD to a folder of them.")); box.replaceChildren(...out); return; }
  const vis = PRT.parts.filter(cadVisible), sel = PRT.selected.map((i) => PRT.parts.find((p) => p.id === i)).filter(Boolean);
  const kinds = { part: "structural parts", motor: "motors (solid blocks)", small: "small: screws, nuts" };
  out.push(h("div", { class: "ds-row" },
    dsField("Filter", h("input", { type: "text", value: PRT.q, placeholder: "name or assembly, e.g. J4", oninput: (ev) => { PRT.q = ev.target.value; cadList(); } })),
    ...Object.entries(kinds).map(([k, t]) => h("label", { class: "ds-f inline" }, h("input", { type: "checkbox", checked: PRT.kinds[k], onchange: (ev) => { PRT.kinds[k] = ev.target.checked; cadList(); } }), `${t} ${PRT.parts.filter((p) => p.kind === k).length}`)),
    h("label", { class: "ds-f inline" }, h("input", { type: "checkbox", checked: PRT.isolate, onchange: (ev) => { PRT.isolate = ev.target.checked; } }), "hide the robots and the floor")));
  const listed = vis.filter((p) => PRT.meshed.includes(p.id));
  const setSel = async (ids) => { PRT.selected = ids; cadDraw(); const r = await act("design_cad_select", { ids, mode: "set" }); if (r.ok) { PRT.selected = r.view.selected; cadList(); } };
  out.push(h("div", { class: "ds-row" },
    h("button", { class: "btn small", title: "check every listed part", onclick: () => setSel([...new Set([...PRT.selected, ...listed.map((p) => p.id)])]) }, "Check all listed"),
    h("button", { class: "btn small", title: "uncheck every listed part", onclick: () => setSel(PRT.selected.filter((i) => !listed.some((p) => p.id === i))) }, "Uncheck listed"),
    h("button", { class: "btn small", title: "checked becomes unchecked and the other way", onclick: () => setSel(listed.filter((p) => !PRT.selected.includes(p.id)).map((p) => p.id)) }, "Invert"),
    h("span", { class: "hint" }, "In the 3D view: Shift + drag a box chooses the parts inside it (Ctrl + Shift adds them); a click chooses one. Here: check or uncheck them.")));
  out.push(h("div", { id: "ds-cad-list", class: "ds-cadlist" }));
  out.push(h("div", { id: "ds-cad-sel", class: "ds-assume" }));
  const need = sel.filter((p) => !PRT.meshed.includes(p.id)), unmeshed = PRT.parts.filter((p) => !PRT.meshed.includes(p.id)).length;
  const meshedVis = vis.filter((p) => PRT.meshed.includes(p.id));
  out.push(h("div", { class: "ds-row" },
    h("button", { class: "btn small", disabled: !meshedVis.length || running, title: "every listed part in the 3D view at once", onclick: () => cadShow(meshedVis.map((p) => p.id), true) }, `Show all ${meshedVis.length} listed`),
    h("button", { class: "btn small primary", disabled: !sel.length || running, title: "only the chosen parts stay in the 3D view: pick their faces there", onclick: async () => {
      if (need.length) { const r = await act("design_cad_mesh", { path: PRT.path, ids: need.map((p) => p.id) }); if (r.ok) { PRT.scan = r.scan; PRT.afterMesh = true; cadDraw(); cadPoll(true); } }
      else cadShow(sel.map((p) => p.id), true);
    } }, need.length ? `Mesh and isolate the ${sel.length} chosen` : `Isolate the ${sel.length} chosen`),
    unmeshed ? h("button", { class: "btn small", disabled: running, title: "the parts without a mesh yet (a part that cannot be meshed is left out)", onclick: async () => { PRT.auto = "mesh"; const m = await act("design_cad_mesh", { path: PRT.path, all: true }); if (m.ok) { PRT.scan = m.scan; cadDraw(); cadPoll(true); } else PRT.auto = null; } }, `Mesh the other ${unmeshed}`) : null,
    h("button", { class: "btn small", onclick: async () => { await act("design_cad_hide"); PRT.shown = []; PRT.as = "fea"; srcButton(); cadDraw(); } }, "Clear the 3D view"),
    h("span", { class: "hint" }, "Isolate hides the others; Show all brings them back.")));
  out.push(h("div", { id: "ds-cad-model" }));
  out.push(h("div", { id: "ds-cad-fea" }));
  box.replaceChildren(...out);
  cadList();
  if (typeof poseRender === "function") poseRender();
  cadFea();
}

// ---------- the strength check of the one chosen part ----------
async function cadUpload(file) {
  if (!file) return;
  const CH = 3 << 20, n = Math.max(1, Math.ceil(file.size / CH));
  try {
    let last = null;
    for (let k = 0; k < n; k++) {
      PRT.up = `sending ${file.name}: ${Math.round((100 * k) / n)}%`; cadDraw();
      const bytes = new Uint8Array(await file.slice(k * CH, (k + 1) * CH).arrayBuffer());
      let bin = ""; for (let i = 0; i < bytes.length; i += 32768) bin += String.fromCharCode.apply(null, bytes.subarray(i, i + 32768));
      const r = await act("design_cad_upload", { name: file.name, index: k, count: n, data: btoa(bin) });
      if (!r.ok) { PRT.up = `the file was not taken: ${r.error || ""}`; cadDraw(); return; }
      last = r;
    }
    PRT.up = `${file.name} kept (${last.mb} MB): reading its parts`;
    await cadRefresh();
    PRT.path = last.path; PRT.selected = []; PRT.shown = [];
    PRT.auto = "scan";
    const r = await act("design_cad_scan", { path: PRT.path });
    if (r.ok) { PRT.scan = r.scan; cadPoll(true); } else PRT.auto = null;
    PRT.up = "";
    await cadParts();
  } catch (e) { PRT.up = `the file was not taken: ${e}`; cadDraw(); }
}

function cadSel() {
  const sel = PRT.selected.map((i) => PRT.parts.find((p) => p.id === i)).filter(Boolean), el = $("#ds-cad-sel");
  if (!el) return;
  el.replaceChildren(sel.length ? h("span", {}, h("b", {}, `Chosen ${sel.length}: `), sel.map((p) => `${p.name} (${p.vol_cm3.toFixed(1)} cm³, ${p.ext_mm.map(Math.round).join("×")} mm)`).join("; "))
    : h("span", { class: "hint" }, "Nothing chosen yet."));
}

function cadList() {
  const el = $("#ds-cad-list");
  if (!el) return;
  cadSel();
  const rows = PRT.parts.filter(cadVisible).sort((a, b) => b.vol_cm3 - a.vol_cm3).slice(0, 400);
  el.replaceChildren(dsTable(["", "part", "assembly", ">volume cm³", ">size mm"], rows.map((p) => {
    const on = PRT.selected.includes(p.id);
    return h("tr", { class: on ? "ds-selrow" : "", onclick: () => cadPick(p.id) },
      h("td", {}, h("input", { type: "checkbox", checked: on, tabindex: "-1" })), h("td", { class: "mono" }, p.name, PRT.meshed.includes(p.id) ? h("span", { class: "hint" }, "  ● meshed") : null), h("td", { class: "hint" }, p.group), dsCell(p.vol_cm3, 1), h("td", { class: "r" }, p.ext_mm.map(Math.round).join("×")));
  })));
  if (PRT.parts.filter(cadVisible).length > 400) el.append(h("div", { class: "hint" }, "the 400 largest are listed: filter to narrow it"));
}

async function cadPick(id) {
  const next = PRT.selected.includes(id) ? PRT.selected.filter((i) => i !== id) : [...PRT.selected, id];
  PRT.selected = next;
  const keep = $("#ds-cad-list") ? $("#ds-cad-list").scrollTop : 0;
  cadDraw();  // (the buttons depend on what is chosen)
  if ($("#ds-cad-list")) $("#ds-cad-list").scrollTop = keep;
  if (PRT.shown.length) { const r = await act("design_cad_select", { ids: next, mode: "set" }); if (r.ok) PRT.selected = r.view.selected; }
}

async function cadShow(ids, quiet) {
  if (!ids.length) return toast("error", "no parts to show");
  if (ids.length > 300 && !quiet) { if (!confirm(`Show ${ids.length} parts in the 3D view? It may be slow: filter first.`)) return; }
  const r = await act("design_cad_show", { path: PRT.path, ids, isolate: PRT.isolate, selected: PRT.selected });
  if (r.ok) { PRT.shown = r.view.shown; PRT.selected = r.view.selected; viewSrcSync(r.view); cadPoll(true); cadList(); cadFea(); }
}


document.addEventListener("DOMContentLoaded", () => {
  const on = (id, fn) => { const e = $(id); if (e) e.addEventListener("click", fn); };
  on("#ds-new", dsNew);
  on("#ds-save", dsSave);
  on("#ds-run", () => dsRun(true));
  on("#ds-budget", () => dsRun(false));
  on("#ds-cancel", () => act("design_cancel").then((r) => r.ok && dsJob(r.job, performance.now())));
  on("#ds-delete", async () => {
    if (!DS.name || !confirm(`Delete the design check "${DS.name}" and its report?`)) return;
    await act("design_delete", { name: DS.name }); DS.name = ""; DS.report = null; dsNew();
  });
});
