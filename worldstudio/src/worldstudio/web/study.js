// The strength study of one CAD part, laid out like a simulation package: a setup tree (part, material, constraints, loads,
// mesh), a properties editor for the chosen node, Solve, and the results (stress, displacement or safety factor on the part
// with a legend, deformation, a probe, the reactions, a report). The faces are picked in the 3D view (design.js's PRT holds
// the file, the parts and the picks; the server's step_parts.PartsView draws them). A study is saved as it is edited.

const ST = {
  part: null, sel: "part", material: "", robot: { urdf: "", link: "", pose: {}, v: 0, a: 0, payload: { mass: 0, com: [0, 0, 0], link: "" }, info: null, res: null, applied: false, align: { xyz_mm: [0, 0, 0], rpy_deg: [0, 0, 0] } }, gravity: { on: false, factor: 1, dir: "-z" }, h_mm: 2.5, target_sf: 1.5,
  supports: [{ label: "Fixed support 1" }],
  loads: [],
  result: null, field: "vm", scale: 0, top: "", legend: null, probe: null, saved: "", loaded: null,
};

const FORCE_DIRS = [["-z", "down (−z)"], ["+z", "up (+z)"], ["-x", "−x"], ["+x", "+x"], ["-y", "−y"], ["+y", "+y"],
  ["in", "into the surface (against its normal)"], ["out", "out of the surface (along its normal)"], ["aim", "toward another picked point"], ["custom", "custom x, y, z"]];
const RAMP_CSS = "linear-gradient(to right, rgb(26,51,191), rgb(0,179,217), rgb(38,204,64), rgb(242,217,26), rgb(230,26,26))";
const supKey = (k) => (k === 0 ? "support" : `support${k}`);
const loadKey = (k) => `load${k}`;
const onPart = (key) => { const id = (PRT.keyPart || {})[key]; const p = id != null && PRT.parts.find((x) => x.id === id); return p ? ` · on ${p.name}` : ""; };
const picked = (key) => (PRT.picks[key] || []).length;

function cadNum(arr, k, ev) { const v = parseFloat(ev.target.value); arr[k] = Number.isFinite(v) ? v : 0; }

const LOAD_TYPES = [["force", "Force on faces"], ["point", "Point force"], ["remote", "Force at a distance (payload, tool)"], ["torque", "Torque / moment"], ["pressure", "Pressure"]];
const AXES = { "+x": [1, 0, 0], "-x": [-1, 0, 0], "+y": [0, 1, 0], "-y": [0, -1, 0], "+z": [0, 0, 1], "-z": [0, 0, -1] };
ST.cases = ["Case 1"]; ST.combos = []; ST.members = []; ST.tieTol = 0;
const membersIds = () => ST.members.map((m) => m.id);
const asmPayload = () => (ST.members.length ? { members: ST.members.map((m) => ({ id: m.id, material: m.material })), tie_tol_mm: ST.tieTol || 0 } : {});
const casesPayload = () => (ST.cases.length > 1 ? { cases: ST.cases, combos: ST.combos.map((c) => ({ name: c.name, factors: c.factors.map(Number) })) } : {});
function limitPayload() {   // the case whose factor is searched, with the other cases at the first combination's factors
  if (ST.limitCase == null || ST.cases.length < 2) return {};
  const c0 = (ST.combos[0] && ST.combos[0].factors) || ST.cases.map(() => 1);
  return { limit: { case: ST.limitCase, target_sf: ST.target_sf || 1.5, base: ST.cases.map((_, i) => (i === ST.limitCase ? 0 : Number(c0[i] ?? 1))) } };
}
const unit = (v) => { const n = Math.hypot(...v) || 1; return v.map((c) => c / n); };
const newLoad = (k) => ({ axisMode: "faces", axisDir: "+z", flip: false, label: `Load ${k}`, type: "force", mag: 50, dir: "-z", force: [0, 0, 0], torque: 5, axis: "+z", pressure: 0.5, pdir: "in", radius: 0, at: [0, 0, 0], mass: 0, moment: [0, 0, 0] });
ST.loads = [newLoad(1)];
const ptOf = (k) => (PRT.points || {})[`pt${k}`], aimOf = (k) => (PRT.points || {})[`aim${k}`];

// a load's force vector: its size and direction (a picked surface's normal, or toward a second picked point, when asked)
function cadForce(L, k) {
  if (L.type === "torque" || L.type === "pressure") return [0, 0, 0];
  if (L.dir === "custom") return L.force.map(Number);
  const m = Number(L.mag) || 0;
  if (AXES[L.dir]) return AXES[L.dir].map((c) => c * m);
  if (L.dir === "aim") {
    const a = aimOf(k), p = ptOf(k) || ((PRT.info || {})[loadKey(k)] && { p: PRT.info[loadKey(k)].centre });
    return a && p ? unit(a.p.map((c, i) => c - p.p[i])).map((c) => c * m) : [0, 0, 0];
  }
  const p = ptOf(k), info = (PRT.info || {})[loadKey(k)], n = p ? p.n : info ? info.normal : null;   // in / out along the surface normal
  return n ? n.map((c) => c * (L.dir === "in" ? -m : m)) : [0, 0, 0];
}
// a torque's rotation axis: from the picked faces (a bore's or a flange's own axis and centre) or the one chosen by hand
function torqueAxis(L, k) {
  const info = (PRT.info || {})[loadKey(k)], pt = ptOf(k);
  let vec = null, centre = null;
  if (L.axisMode === "custom") {
    centre = pt ? pt.p.map((c) => c * 1000) : L.at.map(Number);
    vec = AXES[L.axisDir] || (L.axisDir === "normal" ? (pt ? pt.n : null) : info && info.axis);
  } else if (info && info.axis) { vec = info.axis; centre = info.axis_centre.map((c) => c * 1000); }
  if (!vec) return null;
  const u = unit(vec).map((c) => (L.flip ? -c : c));
  return { vec: u, centre };
}
function cadMoment(L, k) {
  if (L.type !== "torque") return (L.moment || [0, 0, 0]).map(Number);
  const a = torqueAxis(L, k);
  return a ? a.vec.map((c) => c * (Number(L.torque) || 0)) : [0, 0, 0];
}
function loadPayload(L, k) {
  const q = { key: loadKey(k), case: ST.cases.length > 1 ? L.case || 0 : 0, label: L.label, type: L.type, force: cadForce(L, k), moment: cadMoment(L, k) };
  if (L.type === "torque") { const a = torqueAxis(L, k); if (a && a.centre) q.axis_point_mm = a.centre; }
  if (L.type === "pressure") q.pressure = (L.pdir === "out" ? -1 : 1) * (Number(L.pressure) || 0);
  if (L.type === "point") q.radius_mm = Number(L.radius) || undefined;
  if (L.type === "remote") q.at_mm = L.at.map(Number);
  return q;
}

let cadVizT = null;
function cadViz() {   // the arrows in the 3D view follow the numbers
  clearTimeout(cadVizT);
  cadVizT = setTimeout(() => act("design_cad_loadviz", { loads: ST.loads.map(loadPayload) }), 200);
}

// ---- keeping the study ----
let saveT = null;
function studySerial() {
  return { robot: { ...ST.robot, info: null }, gravity: ST.gravity, material: ST.material, h_mm: ST.h_mm, refine: ST.refine || 0, criterion: ST.criterion || "vm", cases: ST.cases, combos: ST.combos, members: ST.members, tie_tol_mm: ST.tieTol || 0, target_sf: ST.target_sf, supports: ST.supports, loads: ST.loads, field: ST.field, limit_case: ST.limitCase ?? null, arm: typeof armSerial === "function" ? armSerial() : undefined };
}
function studyChanged() {
  clearTimeout(saveT);
  ST.saved = "";
  saveT = setTimeout(async () => {
    if (ST.part == null) return;
    const r = await act("design_cad_study_save", { path: PRT.path, id: ST.part, study: studySerial() });
    if (r.ok) { ST.saved = `saved (${r.faces} faces)`; const el = $("#st-saved"); if (el) el.textContent = ST.saved; }
  }, 700);
}

async function studyOpen(p) {   // a part chosen and shown: its saved study back, or a fresh one
  ST.part = p.id; ST.result = null; ST.legend = null; ST.probe = null; ST.sel = "part";
  const r = await act("design_cad_study_load", { path: PRT.path, id: p.id, restore: true });
  const s = r.ok ? r.study : null;
  if (s) {
    ST.material = s.material || ST.material; ST.h_mm = s.h_mm || 2.5; ST.refine = s.refine || 0; ST.criterion = s.criterion || "vm"; ST.cases = s.cases && s.cases.length ? s.cases : ["Case 1"]; ST.combos = s.combos || []; ST.combo = null; ST.members = s.members || []; ST.tieTol = s.tie_tol_mm || 0; ST.target_sf = s.target_sf || 1.5; ST.limitCase = s.limit_case ?? null; if (s.arm && typeof armRestore === "function") armRestore(s.arm); ST.gravity = s.gravity || { on: false, factor: 1, dir: "-z" }; if (s.robot) ST.robot = { ...ST.robot, ...s.robot, info: null };
    ST.supports = s.supports && s.supports.length ? s.supports : [{ label: "Fixed support 1" }];
    ST.loads = s.loads && s.loads.length ? s.loads.map((L, k) => ({ ...newLoad(k + 1), ...L })) : [newLoad(1)];
    if (r.view) { PRT.picks = r.view.picks || {}; PRT.info = r.view.pickinfo || {}; PRT.points = r.view.points || {}; }
    ST.saved = `study restored (${r.found} faces)`;
  } else {
    ST.supports = [{ label: "Fixed support 1" }];
    ST.loads = [newLoad(1)];
    ST.members = []; ST.tieTol = 0;   // (a new study has no assembly: not the last part's)
    if (!ST.material) ST.material = PRT.mats["stainless 304"] ? "stainless 304" : Object.keys(PRT.mats)[0] || "";
    ST.saved = "new study";
  }
  const res = await act("design_cad_fea_result", { path: PRT.path, id: p.id });
  if (res.ok && res.result && s) ST.result = res.result;
  const mres = await act("design_cad_modal_result", { path: PRT.path, id: p.id });
  ST.modal = mres.ok && mres.result ? mres.result : null;
  cadViz();
}

async function studyPick(key, withFace) {   // faces or a point picked for this node (a click on its button again stops)
  const on = PRT.mode === key;
  const r = await act("design_cad_pick", { mode: on ? null : key, part: ST.part, members: membersIds(), point_face: !!withFace, bore: ST.bore !== false });
  if (r.ok) { PRT.mode = r.view.mode; PRT.picks = r.view.picks; PRT.info = r.view.pickinfo; PRT.points = r.view.points; PRT.keyPart = r.view.key_part || {}; if (!r.view.result) ST.legend = null; studyRender(); cadViz(); }
}
async function studySelect(id) {
  ST.sel = id;
  const key = id.startsWith("sup:") ? supKey(+id.slice(4)) : id.startsWith("load:") ? loadKey(+id.slice(5)) : null;
  const L = key && key.startsWith("load") ? ST.loads[+key.slice(4)] : null;
  const mk = L && L.type === "point" ? `pt${key.slice(4)}` : key;
  const r = await act("design_cad_pick", { mode: mk, part: ST.part, members: membersIds(), point_face: !!(L && L.type === "point") });   // picking follows the chosen node
  if (r.ok) { PRT.mode = r.view.mode; PRT.picks = r.view.picks; PRT.info = r.view.pickinfo; PRT.points = r.view.points; if (!r.view.result) ST.legend = null; }
  studyRender();
}

// ---- the page ----
function studyReady() {
  const bad = [];
  ST.supports.forEach((s, k) => { if (!picked(supKey(k))) bad.push(`${s.label}: pick its faces`); });
  ST.loads.forEach((L, k) => {
    if (!picked(loadKey(k))) bad.push(`${L.label}: ` + (L.type === "point" ? "click the point on the part" : "pick its faces"));
    else if (L.type === "remote" && !ptOf(k) && !L.at.some((x) => x)) bad.push(`${L.label}: pick or type the point where it acts`);
    else if (L.type === "torque" && !torqueAxis(L, k)) bad.push(`${L.label}: no rotation axis found on these faces: choose the centre and axis by hand`);
    else if (L.type === "pressure" ? !Number(L.pressure) : L.type === "torque" ? !Number(L.torque) : !cadForce(L, k).some((x) => x)) bad.push(`${L.label}: give its size and direction`);
  });
  if (!ST.material) bad.push("choose a material");
  if (!ST.loads.length && !ST.gravity.on) bad.push("add a load or switch on the part's own weight");
  return bad;
}

function applyAsm() {   // the parts chosen together join the part studied (once its study is open)
  const pa = ST.pendingAsm;
  if (!pa || pa.main !== ST.part) return;
  ST.pendingAsm = null;
  const mat = ST.material || Object.keys(PRT.mats)[0];
  for (const id of pa.ids) if (!ST.members.some((m) => m.id === id)) ST.members.push({ id, material: mat });
  ST.sel = "asm";
  studyChanged(); studyRender();
}

function cadFea() { studyRender(); }

function studyRender() {
  const el = $("#ds-cad-fea");
  if (!el) return;
  const sel = PRT.selected.map((i) => PRT.parts.find((p) => p.id === i)).filter(Boolean);
  if (sel.length > 12) {
    el.replaceChildren(h("div", { class: "hint" }, `${sel.length} parts selected: select one part to study it, or up to 12 to study them bonded together as an assembly.`));
    return;
  }
  if (sel.length > 1) {   // several parts chosen: one is studied, the others join it as an assembly (bonded where they touch)
    const ok = sel.filter((x) => PRT.meshed.includes(x.id)), un = sel.length - ok.length;
    if (ok.length < 2) {
      el.replaceChildren(h("div", { class: "hint" }, `${sel.length} parts chosen: ${un ? "mesh them first (Mesh the chosen parts), " : ""}then they can be studied together as an assembly.`));
      return;
    }
    if (!ST.asmMain || !ok.some((x) => x.id === ST.asmMain)) ST.asmMain = ok.reduce((m, x) => ((x.vol_cm3 || 0) > (m.vol_cm3 || 0) ? x : m), ok[0]).id;
    const mats = Object.keys(PRT.mats);
    el.replaceChildren(
      h("div", { class: "st-grp2" }, `${ok.length} parts chosen: study them as one assembly`),
      h("div", { class: "hint" }, "One part is the part studied: its supports and loads are set up on it, and the faces of the others can be picked too. The others join it, each in its own material, bonded where their surfaces touch (no slip, no gap)."),
      h("div", { class: "ds-row" }, dsField("Part studied", dsSelect(ok.map((x) => ({ value: String(x.id), label: x.name })), String(ST.asmMain), { onchange: (ev) => { ST.asmMain = +ev.target.value; } })),
        h("button", { class: "btn small primary", title: "the others become the assembly's parts; the strength study opens on the part studied", onclick: async () => {
          const main = ok.find((x) => x.id === ST.asmMain), others = ok.filter((x) => x.id !== main.id);
          ST.pendingAsm = { main: main.id, ids: others.map((x) => x.id) };
          const r = await act("design_cad_select", { ids: [main.id], mode: "set" });
          if (r.ok) { PRT.selected = r.view.selected; if (typeof cadList === "function") cadList(); }
          if (ST.part === main.id) applyAsm(); else studyRender();
        } }, "Study as an assembly")),
      un ? h("div", { class: "hint" }, `${un} chosen part${un > 1 ? "s are" : " is"} not meshed yet and left out.`) : null);
    return;
  }
  if (sel.length !== 1 || !PRT.meshed.includes(sel[0].id)) {
    el.replaceChildren(h("div", { class: "hint" }, "Select one part to set up its strength study: in the CAD model card's tree (1 · Parts) or in the 3D view, then Isolate it. Several parts selected together are studied as an assembly."));
    return;
  }
  const p = sel[0];
  if (ST.part !== p.id) { ST.part = p.id; studyOpen(p).then(() => { applyAsm(); studyRender(); }); return; }
  const running = PRT.scan && PRT.scan.state === "running";
  const bad = studyReady();
  const stage = (n, t, done) => h("span", { class: "st-stage" + (done ? " done" : "") }, h("b", {}, done ? "✓" : n), " " + t);
  const hasRes = !!ST.result;

  const node = (id, icon, title, sub, extra) => h("div", { class: "st-node" + (ST.sel === id ? " on" : ""), onclick: () => studySelect(id) },
    h("span", { class: "st-ic" }, icon), h("span", { class: "st-t" }, title), h("span", { class: "st-s" }, sub || ""), extra || null);
  const ok = (b) => (b ? "✓" : "!");
  const rm = (fn) => h("button", { class: "st-x", title: "remove", onclick: (ev) => { ev.stopPropagation(); fn(); } }, "×");
  const tree = h("div", { class: "st-tree" },
    node("part", "▣", p.name, `${p.vol_cm3.toFixed(1)} cm³ · ${p.ext_mm.map(Math.round).join("×")} mm`),
    node("mat", ok(!!ST.material), "Material", ST.material),
    // (the "Loads from a robot" node is off for now: the strength study stands on its own; robotProps and robot_loads.py are kept)
    ...(ST.showRobot ? [node("robot", ST.robot.applied ? "✓" : "○", "Loads from a robot", ST.robot.link ? `${ST.robot.link}${ST.robot.applied ? " · applied" : ""}` : "off")] : []),
    node("asm", ST.members.length ? "✓" : "○", "Assembly", ST.members.length ? `${p.name} + ${ST.members.length} part${ST.members.length > 1 ? "s" : ""}, bonded` : "just this part (add parts bonded to it)"),
    node("grav", ST.gravity.on ? "✓" : "○", "Own weight", ST.gravity.on ? `${ST.gravity.factor} g ${ST.gravity.dir.replace("-", "−")} · ${((p.vol_cm3 * (PRT.mats[ST.material] || { rho: 0 }).rho) / 1e3).toFixed(0)} g part` : "off"),
    h("div", { class: "st-grp" }, "Constraints", h("button", { class: "st-add", onclick: () => { ST.supports.push({ label: `Support ${ST.supports.length + 1}`, type: "fixed" }); studyChanged(); studySelect(`sup:${ST.supports.length - 1}`); } }, "+ Support")),
    ...ST.supports.map((s, k) => node(`sup:${k}`, ok(picked(supKey(k)) > 0), s.label, `${s.type && s.type !== "fixed" ? s.type + " · " : ""}${picked(supKey(k))} face${picked(supKey(k)) === 1 ? "" : "s"}${onPart(supKey(k))}`,
      ST.supports.length > 1 ? rm(() => removeNode("sup", k)) : null)),
    h("div", { class: "st-grp" }, "Loads", h("button", { class: "st-add", onclick: () => { ST.loads.push({ ...newLoad(ST.loads.length + 1), mag: 0 }); studyChanged(); studySelect(`load:${ST.loads.length - 1}`); } }, "+ Load")),
    ...ST.loads.map((L, k) => node(`load:${k}`, ok(picked(loadKey(k)) > 0 && (L.type === "pressure" ? Number(L.pressure) : L.type === "torque" ? Number(L.torque) : cadForce(L, k).some((x) => x))), L.label,
      `${L.type} · ${L.type === "pressure" ? L.pressure + " MPa" : L.type === "torque" ? (L.flip ? "−" : "") + L.torque + " N·m" : Math.hypot(...cadForce(L, k)).toFixed(1) + " N"}${onPart(loadKey(k))}`, rm(() => removeNode("load", k)))),
    node("cases", ST.cases.length > 1 ? "✓" : "○", "Load cases", ST.cases.length > 1 ? `${ST.cases.length} cases · ${ST.combos.length || 1} combination${ST.combos.length > 1 ? "s" : ""}` : "one (add more to combine them)"),
    node("mesh", "▦", "Mesh", `${ST.h_mm} mm${ST.refine ? ` → ${ST.refine} mm at supports and loads` : ""} · about ${Math.round((p.vol_cm3 * 1000) / (0.118 * ST.h_mm ** 3) / 1000)}k elements`));

  const props = h("div", { class: "st-props" }, studyProps(p));
  const bar = h("div", { class: "st-bar" },
    h("button", { class: "btn primary", disabled: running || bad.length > 0, title: bad.join("\n"), onclick: () => studyRun(false) }, running ? "Solving…" : hasRes ? "Solve again" : "Solve"),
    h("button", { class: "btn", disabled: running || bad.length > 0, title: "the same study on four meshes, coarse to fine: do the answers stop changing?", onclick: () => studyRun(true) }, "Convergence study"),
    h("button", { class: "btn", disabled: running, title: "the part's natural frequencies and mode shapes on the supports picked (free in space with none); no loads needed", onclick: studyModal }, "Natural frequencies"),
    h("span", { id: "st-saved", class: "hint" }, ST.saved),
    bad.length ? h("span", { class: "hint warn-text" }, bad[0] + (bad.length > 1 ? ` (+${bad.length - 1})` : "")) : null);
  el.replaceChildren(
    h("div", { class: "st-head" }, h("b", {}, `Strength study · ${p.name}`),
      h("button", { class: "btn small" + (ST.io ? " primary" : ""), title: "save this study as a file, or open one saved before (or a worked example)", onclick: () => { ST.io = !ST.io; if (ST.io) studyFiles(); studyRender(); } }, "Export / import"),
      h("span", { class: "st-stages" }, stage(1, "Setup", bad.length === 0), stage(2, "Solve", hasRes), stage(3, "Results", hasRes && !!ST.legend))),
    ST.io ? studyIO(p) : null,
    tree, props, bar, h("div", { id: "ds-cad-res" }), h("div", { id: "ds-cad-modal" }));
  cadRes();
}

// ---- a study as a file: saved with its parts by name and its faces by where they are, opened again on the same model ----
async function studyFiles() {
  const r = await act("design_cad_study_files", { path: PRT.path });
  if (r.ok) { ST.files = r.files; studyRender(); }
}
function studyDownload(text, name) {
  const a = h("a", { href: URL.createObjectURL(new Blob([text], { type: "text/yaml" })), download: name });
  document.body.append(a); a.click(); a.remove();
}
async function studyExport(download) {
  const r = await act("design_cad_study_export", { path: PRT.path, id: ST.part, study: studySerial(), title: ST.ioName || "", note: ST.ioNote || "" });
  if (!r.ok) return;
  ST.ioMsg = `saved as ${r.name} in the workspace's design/studies folder`;
  if (download) studyDownload(r.text, r.name);
  studyFiles();
}
async function studyImport(args) {
  let r = await act("design_cad_study_import", { path: PRT.path, ...args });
  if (r.ok && r.exists) {
    if (!confirm(`${r.part} already has a study here. Replace it with "${r.title || "the one in the file"}"? (Its solved results are cleared.)`)) return;
    r = await act("design_cad_study_import", { path: PRT.path, ...args, replace: true });
  }
  if (!r.ok) return;
  if (r.pose && typeof poseLoad === "function") await poseLoad();   // (the arm is at the study's pose now)
  const ids = r.shown && r.shown.length ? r.shown : [r.id, ...r.members];
  const sh = await act("design_cad_show", { path: PRT.path, ids: [...new Set([...ids, r.id, ...r.members])], isolate: true, reload: !!r.pose, selected: r.selected && r.selected.length ? r.selected : [r.id] });
  if (sh.ok) { PRT.shown = sh.view.shown; PRT.selected = sh.view.selected; }
  ST.part = null; ST.io = false;
  ST.ioMsg = "";
  if (typeof cadList === "function") cadList();
  studyRender();   // (the part is not the open one: its study is read from the file just written)
  toast("ok", `study "${r.title || r.part}" opened on ${r.part}` + (r.warn && r.warn.length ? ` (${r.warn.join("; ")})` : ""));
}
function studyIO(p) {
  const files = ST.files || [];
  const row = (f) => h("div", { class: "st-io-row" },
    h("div", {}, h("b", {}, f.title), h("span", { class: "hint" }, ` ${f.part} · ${f.own ? "yours" : "example"}${f.model && f.model !== PRT.path.split(/[\\/]/).pop() ? ` · for ${f.model}` : ""}`),
      f.note ? h("div", { class: "hint" }, f.note) : null),
    h("button", { class: "btn small", onclick: () => studyImport({ file: f.file }) }, "Import"));
  return h("div", { class: "st-io" },
    h("div", { class: "st-grp" }, "Save this study"),
    h("div", { class: "ds-row" },
      h("input", { type: "text", placeholder: `${p.name} study`, value: ST.ioName || "", style: "flex:1;min-width:10em", oninput: (ev) => { ST.ioName = ev.target.value; } }),
      h("button", { class: "btn small primary", onclick: () => studyExport(false) }, "Save"),
      h("button", { class: "btn small", title: "also download the file", onclick: () => studyExport(true) }, "Save + download")),
    h("input", { type: "text", placeholder: "a note for whoever opens it (what it checks, what to look at)", value: ST.ioNote || "", style: "width:100%", oninput: (ev) => { ST.ioNote = ev.target.value; } }),
    ST.ioMsg ? h("div", { class: "hint" }, ST.ioMsg) : null,
    h("div", { class: "st-grp" }, "Open a saved study"),
    ...(files.length ? files.map(row) : [h("div", { class: "hint" }, "none saved yet: the file holds the setting, the parts by name and the faces by where they are, so it opens on another copy of the same model.")]),
    h("div", { class: "ds-row" }, h("label", { class: "btn small" }, "Open a file…", h("input", { type: "file", accept: ".yaml,.yml", style: "display:none", onchange: async (ev) => { const f = ev.target.files[0]; if (f) studyImport({ text: await f.text() }); } }))));
}

function removeNode(kind, k) {
  (kind === "sup" ? ST.supports : ST.loads).splice(k, 1);
  act("design_cad_picks_clear", {});   // keys shift: the picks are made again from the saved faces
  studyChanged();
  ST.sel = "part";
  studyRender();
}

function asmProps(p) {   // the parts bonded to this one: each its own material; where they touch they act as one (no slip, no gap)
  const pname = (id) => (PRT.parts.find((x) => x.id === id) || {}).name || `part ${id}`;
  const mats = Object.keys(PRT.mats);
  const chg = () => { studyChanged(); studyRender(); };
  const showAsm = async () => {
    const r = await act("design_cad_show", { path: PRT.path, ids: [p.id, ...membersIds()], isolate: PRT.isolate, selected: [p.id] });
    if (r.ok) { PRT.shown = r.view.shown; PRT.selected = r.view.selected; if (typeof cadList === "function") cadList(); studyRender(); }
  };
  if (ST.touchFor !== p.id) { ST.touchFor = p.id; ST.touching = null; act("design_cad_touching", { path: PRT.path, id: p.id }).then((r) => { if (r.ok) { ST.touching = r.touching; if (ST.sel === "asm") studyRender(); } }); }
  const near = (ST.touching || []).filter((x) => !membersIds().includes(x.id) && PRT.meshed.includes(x.id));
  const q = (ST.asmFilter || "").toLowerCase();
  const cands = PRT.parts.filter((x) => x.id !== p.id && !membersIds().includes(x.id) && PRT.meshed.includes(x.id) && (!q || x.name.toLowerCase().includes(q))).slice(0, 40);
  return [
    h("div", { class: "hint" }, "Add the parts that hold or load this one: the study then solves them together, each in its own material. Where two parts touch (surfaces within the tolerance, facing each other) they are bonded: no slip, no gap. Supports and loads can be picked on any of them (select the node, then click the part in the 3D view)."),
    h("div", { class: "st-grp2" }, `${p.name} (the part studied)`),
    ...ST.members.map((m, i) => h("div", { class: "ds-row" }, h("b", { style: "min-width:8em" }, pname(m.id)),
      dsSelect(mats.map((k) => ({ value: k, label: k })), m.material, { onchange: (ev) => { m.material = ev.target.value; chg(); } }),
      h("button", { class: "btn small", onclick: () => { ST.members.splice(i, 1); act("design_cad_picks_clear", {}); chg(); } }, "remove"))),
    near.length ? h("div", { class: "hint" }, "Touching this part (within 0.5 mm):") : null,
    ...near.map((x) => h("div", { class: "ds-row" }, h("b", { style: "min-width:10em" }, x.name), h("span", { class: "hint" }, `${x.points} points · ${x.vol_cm3.toFixed(1)} cm³`),
      h("button", { class: "btn small", onclick: () => { ST.members.push({ id: x.id, material: ST.material || mats[0] }); chg(); } }, "add"))),
    h("div", { class: "ds-row" },
      h("input", { type: "text", placeholder: "find a part to add", value: ST.asmFilter || "", style: "width:10em", oninput: (ev) => { ST.asmFilter = ev.target.value; clearTimeout(ST.asmT); ST.asmT = setTimeout(studyRender, 400); } }),
      dsSelect([{ value: "", label: cands.length ? `add one of ${cands.length}${cands.length === 40 ? "+" : ""}…` : "no meshed part matches" }, ...cands.map((x) => ({ value: String(x.id), label: x.name }))], "",
        { onchange: (ev) => { if (!ev.target.value) return; ST.members.push({ id: +ev.target.value, material: ST.material || mats[0] }); chg(); } })),
    ST.members.length ? h("div", { class: "ds-row" }, h("button", { class: "btn small primary", onclick: showAsm }, "Show the assembly in 3D"),
      dsField("Contact tolerance mm", h("input", { type: "number", step: "any", min: "0", value: ST.tieTol || "", placeholder: "auto", style: "width:5em", oninput: (ev) => { ST.tieTol = parseFloat(ev.target.value) || 0; studyChanged(); } }),
        "how close two surfaces must be to be bonded (auto: a quarter of the mesh size)")) : null,
    ST.members.length ? h("div", { class: "hint" }, "Bonded only: contact that can open, slide or carry friction (a clamped joint, a bolt) is not modelled; bolt preload is not either. A part that touches nothing is refused.") : null,
  ];
}

function casesProps() {   // load cases (each load belongs to one) and the combinations: factors per case, solved once, the worst decides
  const n = ST.cases.length, chg = () => { studyChanged(); studyRender(); };
  const items = [...ST.loads.map((L, k) => ({ label: L.label, get: () => L.case || 0, set: (c) => { L.case = c; } })), ...(ST.gravity.on ? [{ label: "Own weight", get: () => ST.gravity.case || 0, set: (c) => { ST.gravity.case = c; } }] : [])];
  const caseSel = (it) => dsSelect(ST.cases.map((c, i) => ({ value: String(i), label: c })), String(Math.min(it.get(), n - 1)), { onchange: (ev) => { it.set(+ev.target.value); chg(); } });
  const drop = (i) => {
    ST.cases.splice(i, 1);
    for (const it of items) { const c = it.get(); it.set(c === i ? 0 : c > i ? c - 1 : c); }
    for (const cb of ST.combos) cb.factors.splice(i, 1);
    chg();
  };
  return [
    h("div", { class: "hint" }, "A load case is a set of loads that act together (the weight; a payload; a sudden stop). A combination is the cases at factors (1.35 × weight + 1.5 × payload): the part is solved once per case, the combinations are their sums, and the one with the lowest safety factor decides. Linear studies only."),
    h("div", { class: "st-grp2" }, "Cases"),
    ...ST.cases.map((c, i) => h("div", { class: "ds-row" }, h("input", { type: "text", value: c, style: "width:11em", oninput: (ev) => { ST.cases[i] = ev.target.value; studyChanged(); } }), n > 1 ? h("button", { class: "btn small", onclick: () => drop(i) }, "remove") : null)),
    h("button", { class: "btn small", onclick: () => { ST.cases.push(`Case ${ST.cases.length + 1}`); for (const cb of ST.combos) cb.factors.push(0); chg(); } }, "+ Case"),
    n > 1 ? h("div", { class: "st-grp2" }, "Which case each load is in") : null,
    ...(n > 1 ? items.map((it) => dsField(it.label, caseSel(it))) : []),
    n > 1 ? h("div", { class: "st-grp2" }, "Combinations") : null,
    ...(n > 1 ? ST.combos.map((cb, j) => h("div", { class: "ds-row" }, h("input", { type: "text", value: cb.name, style: "width:9em", oninput: (ev) => { cb.name = ev.target.value; studyChanged(); } }),
      ...ST.cases.map((c, i) => h("label", { class: "ds-f inline", title: c }, h("span", { class: "hint" }, `${c.slice(0, 8)} ×`), h("input", { type: "number", step: "any", value: cb.factors[i] ?? 0, style: "width:4.5em", oninput: (ev) => { cb.factors[i] = ev.target.value; studyChanged(); } }))),
      h("button", { class: "btn small", onclick: () => { ST.combos.splice(j, 1); chg(); } }, "×"))) : []),
    n > 1 ? h("div", { class: "ds-row" },
      h("button", { class: "btn small", onclick: () => { ST.combos.push({ name: `Combination ${ST.combos.length + 1}`, factors: ST.cases.map(() => 1) }); chg(); } }, "+ Combination"),
      h("button", { class: "btn small", title: "one combination per case, at factor 1, and one with all of them", onclick: () => { ST.combos = [...ST.cases.map((c, i) => ({ name: c, factors: ST.cases.map((_, j) => (i === j ? 1 : 0)) })), { name: "all together", factors: ST.cases.map(() => 1) }]; chg(); } }, "Each case, and all")) : null,
    n > 1 && !ST.combos.length ? h("div", { class: "hint" }, "No combination: all the cases at ×1 are solved together.") : null,
  ];
}

function studyProps(p) {
  const id = ST.sel, info = PRT.info || {};
  const num = (arr, i, w) => h("input", { type: "number", step: "any", value: arr[i], style: `width:${w || 5.5}em`, oninput: (ev) => { cadNum(arr, i, ev); cadViz(); studyChanged(); } });
  const faceTools = (key) => h("div", { class: "ds-row" },
    h("button", { class: "btn small" + (PRT.mode === key ? " primary" : ""), onclick: () => studyPick(key) }, PRT.mode === key ? "● selecting: click faces in the 3D view — click to stop" : "Select faces in the 3D view"),
    h("label", { class: "ds-f inline", title: "a click on a bore's wall picks the whole bore (every face of that cylinder, also when the file splits it in halves); a click on a flat face picks just it" },
      h("input", { type: "checkbox", checked: ST.bore !== false, onchange: async (ev) => { ST.bore = ev.target.checked; if (PRT.mode) await act("design_cad_pick", { mode: PRT.mode, part: ST.part, bore: ST.bore }); } }), " whole bore on a click"),
    h("button", { class: "btn small", disabled: !picked(key), onclick: async () => { const r = await act("design_cad_unpick", { key }); if (r.ok) { PRT.picks = r.view.picks; PRT.info = r.view.pickinfo; PRT.points = r.view.points; studyRender(); studyChanged(); cadViz(); } } }, "Undo"),
    h("button", { class: "btn small", disabled: !picked(key), onclick: async () => { const r = await act("design_cad_picks_clear", { key }); if (r.ok) { PRT.picks = r.view.picks; PRT.info = r.view.pickinfo; PRT.points = r.view.points; studyRender(); studyChanged(); cadViz(); } } }, "Clear"),
    h("span", { class: "hint" }, picked(key) ? `${picked(key)} face${picked(key) > 1 ? "s" : ""}, ${info[key] ? info[key].area_mm2 + " mm²" : ""}` : "none yet"),
    PRT.mode === key ? h("div", { class: "hint" }, "Click on the part itself: a face is added, click it again to take it off. A click on empty space or on another part does nothing.") : null);
  const label = (o) => dsField("Name", h("input", { type: "text", value: o.label, oninput: (ev) => { o.label = ev.target.value; studyChanged(); }, onchange: studyRender }));
  if (id === "part") return [h("div", { class: "hint" }, `${p.group || "model"} · ${p.vol_cm3.toFixed(2)} cm³ · ${p.ext_mm.join(" × ")} mm · ${p.faces || "?"} faces.`),
    h("div", { class: "hint" }, "Setup: material, then the faces that hold the part (constraints), then the loads, each picked in the 3D view. Then Solve.")];
  if (id === "mat") {
    const m = PRT.mats[ST.material];
    return [dsField("Material", dsSelect(Object.keys(PRT.mats).map((k) => ({ value: k, label: k })), ST.material, { onchange: (ev) => { ST.material = ev.target.value; studyChanged(); studyRender(); } })),
      m ? h("div", { class: "hint" }, `E ${m.E / 1e9} GPa · ν ${m.nu} · density ${m.rho} kg/m³ · yield ${m.yield / 1e6} MPa · mass of the part ${(p.vol_cm3 * m.rho / 1e3).toFixed(0)} g`) : null,
      m && m.note ? h("div", { class: "hint" }, m.note) : null,
      dsField("Failure criterion", dsSelect([["vm", "von Mises (ductile metals)"], ["principal", "Max principal stress (brittle: printed, cast, composite)"], ["tresca", "Tresca max shear (cautious, ductile)"]].map(([v, t]) => ({ value: v, label: t })), ST.criterion || "vm", { onchange: (ev) => { ST.criterion = ev.target.value; studyChanged(); studyRender(); } }),
        "which stress is held against the strength. Ductile metals yield by shear: von Mises. A printed, cast or composite part cracks in tension: max principal. Tresca is a little more cautious than von Mises."),
      m && /printed|cast|CFRP|carbon|PLA|ABS|PETG/i.test(ST.material) && (ST.criterion || "vm") === "vm" ? h("div", { class: "hint warn-text" }, "This material breaks by tension: von Mises can read too kind (a cross-layer failure): consider the max principal stress.") : null,
      dsField("Safety factor wanted", h("input", { type: "number", step: "0.1", min: "1", value: ST.target_sf, style: "width:5em", oninput: (ev) => { ST.target_sf = parseFloat(ev.target.value) || 1.5; studyChanged(); } }), "yield over the stress: the verdict's line"),
      ST.cases.length > 1 ? dsField("Find the limit of", dsSelect([{ value: "", label: "(not asked)" }, ...ST.cases.map((c, i) => ({ value: String(i), label: c }))], ST.limitCase == null ? "" : String(ST.limitCase), { onchange: (ev) => { ST.limitCase = ev.target.value === "" ? null : +ev.target.value; studyChanged(); } }),
        "how many times that case the part takes before its safety factor falls to the wanted one, the other cases of the first combination held as they are (e.g. the payload's case, with the arm's own weight as the other). The problem is linear: the factor is exact, found without solving again.") : null];
  }
  if (id === "robot") return robotProps(p);
  if (id === "grav") {
    const G = ST.gravity, m = PRT.mats[ST.material];
    if (G.vec) return [h("div", { class: "hint" }, `From the robot: the link's own weight and inertia, a body acceleration of (${G.vec.map((x) => x.toFixed(2)).join(", ")}) m/s². `), h("button", { class: "btn small", onclick: () => { delete G.vec; G.on = false; ST.robot.applied = false; studyChanged(); studyRender(); } }, "Use plain gravity instead")];
    return [h("label", { class: "ds-f inline" }, h("input", { type: "checkbox", checked: G.on, onchange: (ev) => { G.on = ev.target.checked; studyChanged(); studyRender(); } }), " Include the part's own weight"),
      h("div", { class: "hint" }, m ? `The part is ${(p.vol_cm3 * m.rho / 1e3).toFixed(0)} g in ${ST.material}: its weight acts through the whole volume, not on a face. It matters for a big or heavy part (a steel link, a long arm), little for a small light one.` : "choose a material first"),
      h("div", { class: "ds-row" },
        dsField("Acceleration in g", h("input", { type: "number", step: "0.1", min: "0.01", value: G.factor, style: "width:5em", oninput: (ev) => { G.factor = parseFloat(ev.target.value) || 1; studyChanged(); } }), "1 = standing still; a robot that accelerates or stops hard loads its links with 2 to 5 g of the payload and the arm"),
        dsField("Pulled toward", dsSelect(Object.keys(AXES).map((v) => ({ value: v, label: v.replace("-", "−") + (v === "-z" ? " (down)" : "") })), G.dir, { onchange: (ev) => { G.dir = ev.target.value; studyChanged(); } }), "the direction of gravity in the STEP's axes"))];
  }
  if (id === "cases") return casesProps();
  if (id === "asm") return asmProps(p);
  if (id === "mesh") {
    const est = (p.vol_cm3 * 1000) / (0.118 * ST.h_mm ** 3);
    return [dsField("Element size mm", h("input", { type: "number", step: "0.1", min: "0.3", value: ST.h_mm, style: "width:5em", oninput: (ev) => { ST.h_mm = parseFloat(ev.target.value) || 2.5; studyChanged(); }, onchange: studyRender }), "quadratic tetrahedra; about 3 through a sheet's thickness"),
      h("div", { class: est > 300000 ? "hint warn-text" : "hint" }, `about ${Math.round(est / 1000)}k elements${est > 300000 ? ": over the limit of 400k: use a larger size" : ""}. Finer: the peak at a load or support rises; the stress away from them settles.`),
      h("label", { class: "ds-f inline", title: "smaller elements on the faces that carry a support or a load, growing to the base size away from them: the stress where the part is held or loaded is the one that needs a fine mesh" },
        h("input", { type: "checkbox", checked: !!ST.refine, onchange: (ev) => { ST.refine = ev.target.checked ? +(ST.h_mm / 2).toFixed(2) : 0; studyChanged(); studyRender(); } }), " Refine at the supports and loads"),
      ST.refine ? dsField("Size there mm", h("input", { type: "number", step: "0.1", min: "0.2", value: ST.refine, style: "width:5em", oninput: (ev) => { ST.refine = parseFloat(ev.target.value) || 0; studyChanged(); }, onchange: studyRender }), "must be smaller than the element size; about 4 elements across the width of a bolt hole's wall is good") : null,
      ST.refine && ST.refine >= ST.h_mm ? h("div", { class: "hint warn-text" }, "smaller than the element size, please") : null,
      h("div", { class: "hint" }, "Convergence study (button beside Solve): runs the study at 2×, 1.4×, 1× and 0.7× this size and shows whether the answers settle. A stress that keeps rising with every refinement is a singularity, not a result.")].filter(Boolean);
  }
  if (id.startsWith("sup:")) {
    const k = +id.slice(4), s = ST.supports[k];
    if (!s) return [];
    const typ = s.type || "fixed", inf = (PRT.info || {})[supKey(k)];
    const HINT = {
      fixed: "Fixed: the picked faces cannot move or turn (a bolted flange, a clamped end). Stiffer than a real joint: the stress at its edge is an artefact.",
      cylindrical: "Cylindrical: a bore on a bearing or pin. The bore wall cannot move radially; along the axis and around it you choose. Pick the whole wall of one bore.",
      displacement: "Prescribed displacement: the faces are moved by a given amount along the directions you choose (0 = held still), free in the others. Hold a direction 0 to make a roller or a guide; give a value to push or pull the part by a known stroke.",
      elastic: "Elastic support: the faces rest on a spring (a bearing, a rubber mount, a bolted joint, the flexibility of what holds the part). Stiffness per area: MPa/mm = N/mm³. Steel plate on steel: about 1e5; rubber: 1-10.",
      frictionless: "Frictionless: the faces cannot move along their normal, but slide freely along themselves (a face pressed on a plate, a symmetry plane). Needs other supports to stop sliding.",
    };
    const sel = (v, opts, set) => dsSelect(opts.map(([x, t]) => ({ value: x, label: t })), v, { onchange: (ev) => { set(ev.target.value); studyChanged(); studyRender(); } });
    const out = [label(s), dsField("Type", sel(typ, [["fixed", "Fixed (bolted, clamped)"], ["cylindrical", "Cylindrical (bore, pin, bearing)"], ["frictionless", "Frictionless (slides on its plane)"], ["displacement", "Prescribed displacement (roller, guide, stroke)"], ["elastic", "Elastic (spring, bearing, rubber mount)"]], (x) => { s.type = x; })),
      h("div", { class: "hint" }, HINT[typ])];
    if (typ === "cylindrical") {
      out.push(h("div", { class: "ds-row" },
        dsField("Along the axis", sel(s.axial || "free", [["free", "free: it can slide"], ["fixed", "held"]], (x) => { s.axial = x; })),
        dsField("Around the axis", sel(s.tangential || "free", [["free", "free: it can turn"], ["fixed", "held"]], (x) => { s.tangential = x; }))));
      out.push(h("div", { class: inf && inf.kind === "cylinder" ? "hint" : "hint warn-text" }, inf && inf.kind === "cylinder" ? `a bore or shaft, Ø ${(inf.radius_mm * 2).toFixed(1)} mm, axis (${inf.axis.map((x) => x.toFixed(2)).join(", ")})` : (picked(supKey(k)) ? "these faces are not one cylinder: pick the faces of a single bore" : "pick the bore's wall")));
      if ((s.axial || "free") === "free" && (s.tangential || "free") === "free") out.push(h("div", { class: "hint warn-text" }, "Free both ways, the part can slide and turn about the bore: another support must hold it, or the loads must balance."));
    }
    if (typ === "displacement") {
      s.disp = s.disp || { x: "free", y: "free", z: "free" };
      out.push(h("div", { class: "ds-row" }, ...["x", "y", "z"].map((ax) => dsField(`${ax} mm`, h("input", { type: "text", value: s.disp[ax], placeholder: "free", style: "width:5em", title: "free, or the movement in mm (0 holds it)", oninput: (ev) => { const t = ev.target.value.trim(); s.disp[ax] = t === "" || t === "free" ? "free" : t; studyChanged(); } })))));
      out.push(h("div", { class: "hint" }, "Type a number to hold a direction at that movement; leave it free to let the faces move. A fixed support is x, y and z all 0."));
    }
    if (typ === "elastic") {
      if (s.k_normal === undefined) { s.k_normal = 1000; s.k_tangent = 0; }
      out.push(h("div", { class: "ds-row" },
        dsField("Normal N/mm³", h("input", { type: "number", min: "0", step: "any", value: s.k_normal, style: "width:7em", title: "the spring across the face", oninput: (ev) => { s.k_normal = parseFloat(ev.target.value) || 0; studyChanged(); } })),
        dsField("Sliding N/mm³", h("input", { type: "number", min: "0", step: "any", value: s.k_tangent, style: "width:7em", title: "0 = the faces slide freely along themselves", oninput: (ev) => { s.k_tangent = parseFloat(ev.target.value) || 0; studyChanged(); } }))));
    }
    if (typ === "frictionless") out.push(h("div", { class: "hint warn-text" }, "It can slide on the face: add a support that stops that, or the study has nothing to hold it."));
    out.push(faceTools(supKey(k)));
    return out;
  }
  if (id.startsWith("load:")) {
    const k = +id.slice(5), L = ST.loads[k];
    if (!L) return [];
    const T = L.type, pt = ptOf(k), aim = aimOf(k), fmtp = (q) => q.p.map((c) => (c * 1000).toFixed(1)).join(", ");
    const pointTool = (mk, what, withFace) => h("div", { class: "ds-row" },
      h("button", { class: "btn small" + (PRT.mode === mk ? " primary" : ""), onclick: () => studyPick(mk, withFace) }, PRT.mode === mk ? "● click the part in the 3D view — click to stop" : what),
      h("button", { class: "btn small", disabled: !(PRT.points || {})[mk], onclick: async () => { const r = await act("design_cad_picks_clear", { key: mk.startsWith("aim") ? undefined : loadKey(k) }); if (r.ok) { if (mk.startsWith("aim")) { delete PRT.points[mk]; } studyRender(); studyChanged(); cadViz(); } } }, "Clear"),
      h("span", { class: "hint" }, (PRT.points || {})[mk] ? `at ${fmtp(PRT.points[mk])} mm` : "not picked"));
    const num3 = (arr, tag) => h("div", { class: "ds-row" }, h("span", { class: "k" }, tag), ...[0, 1, 2].map((i) => h("label", { class: "ds-f inline" }, "xyz"[i], num(arr, i))));
    const sizeDir = (unitTxt) => [
      h("div", { class: "ds-row" },
        dsField(`Force ${unitTxt}`, h("input", { type: "number", step: "any", min: "0", value: L.mag, style: "width:6em", disabled: L.dir === "custom", oninput: (ev) => { L.mag = parseFloat(ev.target.value) || 0; if (T === "remote") L.mass = 0; cadViz(); studyChanged(); } })),
        dsField("Direction", dsSelect(FORCE_DIRS.map(([v, t]) => ({ value: v, label: t })), L.dir, { onchange: (ev) => { L.dir = ev.target.value; if (L.dir === "custom") L.force = cadForce({ ...L, dir: "-z" }, k); studyChanged(); studyRender(); cadViz(); } }),
          L.dir === "in" || L.dir === "out" ? "along the surface normal at the point / faces" : L.dir === "aim" ? "toward a second point you pick" : "the STEP's axes (red x, green y, blue z)")),
      L.dir === "aim" ? pointTool(`aim${k}`, "Pick the point to aim at") : null,
      L.dir === "custom" ? num3(L.force, "force N") : null];
    const typeSel = dsField("Type", dsSelect(LOAD_TYPES.map(([v, t]) => ({ value: v, label: t })), T, { onchange: (ev) => { L.type = ev.target.value; PRT.mode = null; act("design_cad_pick", { mode: null, part: ST.part }); studyChanged(); studyRender(); cadViz(); } }),
      { force: "a force spread over the picked faces", point: "a force on a small patch round one clicked point", remote: "a force acting at a point away from its faces: the faces carry it with the moment it makes",
        torque: "a pure moment about an axis, taken by the picked faces", pressure: "a pressure on the picked faces, normal to them" }[T]);
    const out = [label(L), typeSel];
    if (T === "point") {
      out.push(pointTool(`pt${k}`, "Click the point where the force acts", true),
        dsField("Patch radius mm", h("input", { type: "number", step: "0.5", min: "0.2", value: L.radius || (3 * ST.h_mm).toFixed(1), style: "width:5em", oninput: (ev) => { L.radius = parseFloat(ev.target.value) || 0; studyChanged(); } }), "the force spreads over the mesh nodes of the face within this radius"), ...sizeDir("N"));
    } else if (T === "remote" && L.robot) {
      out.push(faceTools(loadKey(k)),
        h("div", { class: "hint" }, `From the robot: force (${L.force.map((x) => x.toFixed(1)).join(", ")}) N and moment (${L.moment.map((x) => x.toFixed(2)).join(", ")}) N·m acting at (${L.at.map((x) => x.toFixed(1)).join(", ")}) mm. Pick the faces by which this interface is carried: the bore or the flange where it attaches. To change the numbers, change the robot's pose or payload and apply again.`));
    } else if (T === "remote") {
      out.push(faceTools(loadKey(k)), pointTool(`pt${k}`, "Click the point where the force acts"),
        !ptOf(k) ? h("div", null, num3(L.at, "or type x y z mm"), h("div", { class: "hint" }, "in the STEP's axes; a point in the air is fine (a gripper's centre, a payload's centre of mass)")) : null,
        dsField("Payload mass kg", h("input", { type: "number", step: "any", min: "0", value: L.mass || "", placeholder: "or a force below", style: "width:6em", oninput: (ev) => { L.mass = parseFloat(ev.target.value) || 0; if (L.mass) { L.mag = +(L.mass * 9.81).toFixed(3); } cadViz(); studyChanged(); studyRender(); } }), "weight = mass × 9.81 N, along the direction below (down is −z)"), ...sizeDir("N"));
    } else if (T === "torque") {
      const inf = info[loadKey(k)], ax = torqueAxis(L, k);
      const what = !inf ? "pick the joint's flange or bore first" : inf.kind === "cylinder" ? `a bore or shaft, diameter ${(inf.radius_mm * 2).toFixed(1)} mm` : inf.kind === "plane" ? "a flat flange: the axis is its normal" : "no cylinder or plane: choose the axis by hand";
      out.push(faceTools(loadKey(k)),
        h("div", { class: "hint" }, "Pick the faces that take the torque: the flange or the bore of the joint. " + (inf ? `Found: ${what}.` : "")),
        dsField("Rotation centre and axis", dsSelect([{ value: "faces", label: "from the picked faces (detected)" }, { value: "custom", label: "I choose the centre and the axis" }], L.axisMode, { onchange: (ev) => { L.axisMode = ev.target.value; studyChanged(); studyRender(); cadViz(); } })),
        L.axisMode === "custom" ? h("div", { class: "ds-sub" },
          pointTool(`pt${k}`, "Click the rotation centre on the part"),
          !ptOf(k) ? h("div", null, num3(L.at, "or type the centre x y z mm")) : null,
          dsField("Axis", dsSelect([...Object.keys(AXES).map((v) => ({ value: v, label: v.replace("-", "−") + " (the STEP's axis)" })), { value: "normal", label: "along the surface normal at the clicked point" }, { value: "faces", label: "the detected axis of the picked faces" }], L.axisDir, { onchange: (ev) => { L.axisDir = ev.target.value; studyChanged(); studyRender(); cadViz(); } }))) : null,
        ax ? h("div", { class: "hint" }, `Axis (${ax.vec.map((c) => c.toFixed(2)).join(", ")}) through (${ax.centre.map((c) => c.toFixed(1)).join(", ")}) mm; drawn in the 3D view as a ring with its arrow.`) : h("div", { class: "hint warn-text" }, "No axis yet."),
        h("div", { class: "ds-row" },
          dsField("Torque N·m", h("input", { type: "number", step: "any", min: "0", value: L.torque, style: "width:6em", oninput: (ev) => { L.torque = parseFloat(ev.target.value) || 0; cadViz(); studyChanged(); } }), "a motor's output torque, or a tool's reaction"),
          dsField("Sense", dsSelect([{ value: "ccw", label: "counter-clockwise (+), seen from the axis tip" }, { value: "cw", label: "clockwise (−)" }], L.flip ? "cw" : "ccw", { onchange: (ev) => { L.flip = ev.target.value === "cw"; studyChanged(); cadViz(); } }), "right-hand rule about the arrow of the axis")));
    } else if (T === "pressure") {
      out.push(faceTools(loadKey(k)), h("div", { class: "ds-row" },
        dsField("Pressure MPa", h("input", { type: "number", step: "any", min: "0", value: L.pressure, style: "width:6em", oninput: (ev) => { L.pressure = parseFloat(ev.target.value) || 0; cadViz(); studyChanged(); } }), "1 MPa = 1 N/mm²; a gripper pad: grip force ÷ pad area"),
        dsField("Pushes", dsSelect([{ value: "in", label: "into the part" }, { value: "out", label: "out of the part (suction)" }], L.pdir, { onchange: (ev) => { L.pdir = ev.target.value; studyChanged(); cadViz(); } }))));
    } else {
      out.push(faceTools(loadKey(k)), ...sizeDir("N"),
        h("div", { class: "ds-row" }, h("span", { class: "k" }, "moment N·m"), ...[0, 1, 2].map((i) => h("label", { class: "ds-f inline" }, "xyz"[i], num(L.moment, i))), h("span", { class: "hint" }, "about the faces' centre (optional)")));
    }
    return out;
  }
  return [];
}

async function studyRun(converge) {
  const p = PRT.parts.find((x) => x.id === ST.part);
  await act("design_cad_pick", { mode: null, part: ST.part });
  PRT.mode = null;
  const r = await act("design_cad_fea", { path: PRT.path, id: ST.part, material: ST.material, h_mm: ST.h_mm, refine_mm: ST.refine || 0, criterion: ST.criterion || "vm", converge: converge === true, ...casesPayload(), ...asmPayload(), ...limitPayload(),
    supports: ST.supports.map((s, k) => ({ key: supKey(k), label: s.label, type: s.type || "fixed", axial: s.axial, tangential: s.tangential, disp: s.disp, k_normal: s.k_normal, k_tangent: s.k_tangent })),
    loads: ST.loads.map(loadPayload), gravity: { ...ST.gravity, case: ST.cases.length > 1 ? ST.gravity.case || 0 : 0 } });
  if (r.ok) { PRT.scan = r.scan; ST.result = null; ST.legend = null; ST.running = p ? p.id : null; cadPoll(true); cadDraw(); }
}

async function studyModal() {   // natural frequencies: the supports that have faces (none: free in space), no loads
  const p = PRT.parts.find((x) => x.id === ST.part);
  await act("design_cad_pick", { mode: null, part: ST.part });
  PRT.mode = null;
  const sups = ST.supports.map((s, k) => ({ s, k })).filter(({ k }) => (PRT.picks[supKey(k)] || []).length > 0);
  const r = await act("design_cad_fea", { path: PRT.path, id: ST.part, material: ST.material, h_mm: ST.h_mm, refine_mm: ST.refine || 0, modal: ST.nmodes || 6, ...asmPayload(),
    supports: sups.map(({ s, k }) => ({ key: supKey(k), label: s.label, type: s.type || "fixed", axial: s.axial, tangential: s.tangential, disp: s.disp, k_normal: s.k_normal, k_tangent: s.k_tangent })) });
  if (r.ok) { PRT.scan = r.scan; ST.modalRun = true; ST.running = p ? p.id : null; cadPoll(true); cadDraw(); }
}

async function modalShow(mode) {
  ST.mode_i = mode;
  const r = await act("design_cad_modal_result", { path: PRT.path, id: ST.part, mode, amp: ST.modeAmp || 10, ghost: ST.ghost !== false });
  if (r.ok) { ST.legend = r.legend; PRT.viewResult = true; modalRes(); }
}

function modalRes() {
  const el = $("#ds-cad-modal"), r = ST.modal;
  if (!el) return;
  if (!r || !r.freq_hz || !r.freq_hz.length) { el.replaceChildren(); return; }
  const pct = (x) => (100 * x).toFixed(x >= 0.1 ? 0 : 1);
  el.replaceChildren(h("div", { class: "st-res" },
    h("div", { class: "st-verdict ok" }, `Natural frequencies: ${r.freq_hz.slice(0, 3).map((f) => f.toFixed(f >= 100 ? 0 : 1)).join(", ")} Hz … (${r.supported ? "on the supports picked" : "free in space, the six rigid-body motions left out"})`),
    h("table", { class: "ds-table st-sum" },
      h("thead", {}, h("tr", {}, h("th", {}, "Mode"), h("th", { class: "r" }, "Hz"), h("th", { class: "r" }, "moves x %"), h("th", { class: "r" }, "y %"), h("th", { class: "r" }, "z %"))),
      h("tbody", {}, ...r.freq_hz.map((f, i) => h("tr", { class: ST.mode_i === i ? "sel" : "", style: "cursor:pointer", title: "show this mode in the 3D view", onclick: () => modalShow(i) },
        h("td", {}, `${ST.mode_i === i ? "● " : ""}${i + 1}`), h("td", { class: "r" }, f.toFixed(f >= 100 ? 0 : 1)), ...r.mass_fraction[i].map((x) => h("td", { class: "r" }, pct(x))))))),
    h("div", { class: "ds-row" },
      dsField("Modes", h("input", { type: "number", min: 1, max: 20, value: ST.nmodes || 6, style: "width:4em", onchange: (ev) => { ST.nmodes = Math.max(1, Math.min(20, +ev.target.value || 6)); } }), "how many to find; run again to change"),
      dsField("Original shape", h("label", { class: "ds-f inline" }, h("input", { type: "checkbox", checked: ST.ghost !== false, onchange: (ev) => { ST.ghost = ev.target.checked; if (ST.mode_i != null) modalShow(ST.mode_i); } }), " faint, beside the mode")),
      dsField("Shown as", dsSelect([2, 5, 10, 20, 35].map((v) => ({ value: String(v), label: `${v} % of the size` })), String(ST.modeAmp || 10), { onchange: (ev) => { ST.modeAmp = +ev.target.value; if (ST.mode_i != null) modalShow(ST.mode_i); } }))),
    h("div", { class: "hint" }, "Click a mode to see its shape (the movement is exaggerated and has no real size; red moves most). \"moves %\" is the share of the part's mass that moves along x, y, z in that mode: a mode with little in a direction is hardly excited by a force that way. " + r.note)));
}

async function cadFeaDone(scan) {
  PRT.scan = scan;
  if (scan.state === "done" && ST.part != null && ST.modalRun) {
    ST.modalRun = false;
    const r = await act("design_cad_modal_result", { path: PRT.path, id: ST.part });
    if (r.ok && r.result) { ST.modal = r.result; ST.mode_i = null; ST.sel = "part"; await modalShow(0); }
    cadDraw();
    return;
  }
  ST.modalRun = false;
  if (scan.state === "done" && ST.part != null) {
    const r = await act("design_cad_fea_result", { path: PRT.path, id: ST.part });
    if (r.ok && r.result) { ST.result = r.result; ST.sel = "part"; ST.combo = r.result.combos && r.result.combos.length > 1 ? r.result.governing : null; await studyShow("vm"); }
  }
  cadDraw();
}

async function studyShow(field, keepTop) {
  ST.field = field;
  if (!keepTop) ST.top = "";
  const r = await act("design_cad_result_show", { path: PRT.path, id: ST.part, field, scale: ST.scale, top: ST.top, ghost: ST.ghost !== false, combo: ST.combo, section: ST.section && ST.section.axis ? ST.section : null });
  if (r.ok) { ST.legend = r.legend; ST.result = r.result; PRT.viewResult = true; studyRender(); }
}

function cadRes() {   // the progress of a running study, then the results
  modalRes();
  const el = $("#ds-cad-res"), sc = PRT.scan || {};
  if (!el) return;
  if (sc.kind === "fea" && sc.state === "running") {
    el.replaceChildren(h("div", { class: "st-prog" }, h("b", {}, `Solving… ${sc.elapsed.toFixed(0)} s`), h("pre", { class: "ds-log" }, sc.log.join("\n"))),
      h("button", { class: "btn small danger", onclick: async () => { const r = await act("design_cad_cancel"); if (r.ok) { PRT.scan = r.scan; cadDraw(); } } }, "Cancel"));
    return;
  }
  if (sc.kind === "fea" && sc.state === "failed") { el.replaceChildren(h("div", { class: "hint warn-text" }, "The study failed: ", h("pre", { class: "ds-log" }, sc.log.join("\n")))); return; }
  const r = ST.result;
  if (!r || r.sf_far === undefined) { el.replaceChildren(); return; }
  const lg = ST.legend, f = ST.field;
  const target = ST.target_sf || 1.5, good = r.sf_far >= target, mark = good ? "✓" : r.sf_far >= 1 ? "!" : "✗";
  const fields = [["vm", r.criterion === "principal" ? "Max principal" : r.criterion === "tresca" ? "Tresca" : "von Mises"], ...(r.criterion && r.criterion !== "principal" ? [["s1", "Max principal"]] : []), ["disp", "Displacement"], ["sf", "Safety factor"]];
  const rx = r.reaction_sum_n || [0, 0, 0];
  const fmt = (x) => (Math.abs(x) >= 100 ? x.toFixed(0) : Math.abs(x) >= 10 ? x.toFixed(1) : x.toFixed(2));
  el.replaceChildren(h("div", { class: "st-res" },
    h("div", { class: "st-verdict " + (good ? "ok" : "bad") }, `${mark} Safety factor ${r.sf_far.toFixed(2)} away from the loads and supports (wanted ${target}); ${r.sf_peak.toFixed(2)} at the peak`),
    r.limit ? h("div", { class: "st-verdict " + (r.limit.factor > 0 ? "ok" : "bad") }, r.limit.factor > 0
      ? `Limit: the part takes ${r.limit.factor.toFixed(2)} × "${(r.cases || [])[r.limit.case] || "the case"}" before the safety factor falls to ${r.limit.target_sf}`
      : `Limit: none, ${r.limit.note}`) : null,
    h("div", { class: "st-tabs" }, ...fields.map(([k, t]) => h("button", { class: "btn small" + (f === k ? " primary" : ""), onclick: () => studyShow(k) }, t))),
    lg ? h("div", { class: "st-legend" },
      h("div", { class: "st-bar-grad", style: `background:${f === "sf" ? "linear-gradient(to left, rgb(26,51,191), rgb(0,179,217), rgb(38,204,64), rgb(242,217,26), rgb(230,26,26))" : RAMP_CSS}` }),
      h("div", { class: "st-lg-l" }, h("span", {}, f === "sf" ? `${fmt(lg.cap)}+` : `${fmt(lg.min)} ${lg.unit}`), h("span", {}, lg.label), h("span", {}, f === "sf" ? "0" : `${fmt(lg.cap)} ${lg.unit}`)),
      h("div", { class: "hint" }, f === "sf" ? `lowest ${fmt(lg.min)} (peak); red below the safety factor wanted is the area to fix.` : `colours span 0 to ${fmt(lg.cap)} ${lg.unit}; the part's maximum is ${fmt(lg.max)} ${lg.unit}.`)) : null,
    h("div", { class: "ds-row" },
      dsField("Deformation ×", dsSelect([0, 1, 10, 50, 200, 1000].map((v) => ({ value: String(v), label: v === 0 ? "off" : v === 1 ? "true scale" : `${v}× exaggerated` })), String(ST.scale), { onchange: (ev) => { ST.scale = +ev.target.value; studyShow(ST.field, true); } })),
      dsField("Original shape", h("label", { class: "ds-f inline" }, h("input", { type: "checkbox", checked: ST.ghost !== false, onchange: (ev) => { ST.ghost = ev.target.checked; studyShow(ST.field, true); } }), " faint, beside the deformed one"), "the loads' arrows follow the deformed part; the original is kept for comparison"),
      dsField("Section", dsSelect([{ value: "", label: "off" }, { value: "x", label: "cut across x" }, { value: "y", label: "cut across y" }, { value: "z", label: "cut across z" }], (ST.section && ST.section.axis) || "", { onchange: (ev) => { ST.section = ev.target.value ? { axis: ev.target.value, frac: (ST.section && ST.section.frac) ?? 0.5, flip: !!(ST.section && ST.section.flip) } : null; studyShow(ST.field, true); } }), "a plane through the part: the stress inside, on the cut"),
      ST.section && ST.section.axis ? dsField("Position", h("input", { type: "range", min: 0, max: 100, value: Math.round(ST.section.frac * 100), style: "width:9em", onchange: (ev) => { ST.section.frac = +ev.target.value / 100; studyShow(ST.field, true); } })) : null,
      ST.section && ST.section.axis ? h("label", { class: "ds-f inline" }, h("input", { type: "checkbox", checked: !!ST.section.flip, onchange: (ev) => { ST.section.flip = ev.target.checked; studyShow(ST.field, true); } }), " other side") : null,
      f !== "sf" ? dsField(`Legend max ${lg ? lg.unit : ""}`, h("input", { type: "number", step: "any", value: ST.top || "", placeholder: "auto", style: "width:6em", onchange: (ev) => { ST.top = ev.target.value; studyShow(ST.field, true); } })) : null,
      h("button", { class: "btn small" + (PRT.mode === "probe" ? " primary" : ""), onclick: async () => { const rr = await act("design_cad_pick", { mode: PRT.mode === "probe" ? null : "probe", part: ST.part }); if (rr.ok) { PRT.mode = rr.view.mode; studyRender(); } } }, PRT.mode === "probe" ? "● probing: click the part" : "Probe a point")),
    PRT.probe ? h("div", { class: "st-probe" }, `Probe: ${fmt(PRT.probe.vm)} MPa · ${fmt(PRT.probe.disp)} µm · safety factor ${fmt(PRT.probe.sf)}`) : null,
    h("table", { class: "ds-table st-sum" },
      h("tbody", {},
        ...[[`Peak ${r.criterion_label || "von Mises stress"}`, `${fmt(r.peak_mpa)} MPa`], ["Away from loads and supports", `${fmt(r.far_max_mpa)} MPa`], ["Largest displacement", `${fmt(r.umax_um)} µm`],
          ["Yield", r.members && r.members.length > 1 ? r.members.map((m) => `${m.yield_mpa.toFixed(0)} (${m.material})`).join(" · ") + " MPa" : `${r.yield_mpa} MPa (${r.material})`], ["Mass", `${r.mass_g.toFixed(0)} g`],
          ...(r.members && r.members.length > 1 ? [["Assembly", r.members.map((m) => `${m.name} ${m.mass_g.toFixed(0)} g`).join(" + ")], ...(r.ties || []).map((t) => ["Bonded", `${t.slave} to ${t.master}: ${t.points} points, gaps up to ${t.max_gap_um.toFixed(0)} µm`])] : []),
          ["Reactions (sum)", `${fmt(rx[0])}, ${fmt(rx[1])}, ${fmt(rx[2])} N`],
          ...(ST.robot.applied && ST.robot.expected ? [["Joint's force from the robot", (() => { const e = ST.robot.expected.force, d = Math.hypot(rx[0] - e[0], rx[1] - e[1], rx[2] - e[2]), n = Math.hypot(...e) || 1; return `${fmt(e[0])}, ${fmt(e[1])}, ${fmt(e[2])} N · ${d / n < 0.02 ? "agrees ✓" : "differs by " + ((100 * d) / n).toFixed(1) + " % ✗"}`; })()]] : []), ["Load balance error", r.balance_error < 0.01 ? `${(r.balance_error * 100).toExponential(1)} % ✓` : `${(r.balance_error * 100).toFixed(1)} % ✗ check the supports`],
          ["Mesh / solver", `${r.tets} tets at ${r.h_mm} mm${r.mesh && r.mesh.refine_mm ? ` (${r.mesh.refine_mm} mm at supports and loads)` : ""} · ${r.solver}`],
          ...(r.mesh ? [["Mesh quality", (() => { const q = r.mesh; return `worst ${q.q_min.toFixed(2)}, mean ${q.q_mean.toFixed(2)}${q.q_bad ? ` · ${q.q_bad} poor (<0.1) ✗` : " ✓"}`; })()]] : [])].map(([a, b]) => h("tr", {}, h("td", {}, a), h("td", { class: "r" }, b))))),
    (() => {   // a linear study is valid while the part moves little: warn when it moves a few percent of its size, or the stress passes yield
      const size = Math.max(...(r.bbox_mm || [1, 1, 1])), big = r.umax_um * 1e-3 > 0.02 * size, over = r.far_max_mpa > r.yield_mpa;
      return big || over ? h("div", { class: "hint warn-text" }, `${big ? `The part moves ${(r.umax_um * 1e-3).toFixed(1)} mm, ${(100 * r.umax_um * 1e-3 / size).toFixed(0)} % of its size: a linear study is not valid for movements this large (the load would change the geometry). ` : ""}${over ? `The stress away from the loads (${r.far_max_mpa.toFixed(0)} MPa) is past the yield (${r.yield_mpa} MPa): the material would deform for good, and a linear result overstates it. ` : ""}Reduce the load or stiffen the part, and read this result as "it fails", not as numbers.`) : null;
    })(),
    r.combos && r.combos.length > 1 ? combosView(r) : null,
    r.converge && r.converge.done ? convergenceView(r.converge) : null,
    h("div", { class: "hint" }, r.note),
    h("div", { class: "ds-row" },
      h("button", { class: "btn small", onclick: studyReport }, "Report (Markdown)"),
      h("button", { class: "btn small", onclick: async () => { await act("design_cad_result_hide"); ST.legend = null; PRT.viewResult = false; studyRender(); } }, "Hide the results"))));
}

async function studyReport() {
  const r = await act("design_cad_report", { path: PRT.path, id: ST.part, study: studySerial() });
  if (!r.ok) return;
  const a = h("a", { href: URL.createObjectURL(new Blob([r.markdown], { type: "text/markdown" })), download: r.name });
  document.body.append(a); a.click(); a.remove();
}

// ---- loads from a robot: the pose and payload of a URDF turned into the loads on this part's link ----
const deg = (r) => (r * 180) / Math.PI, rad = (d) => (d * Math.PI) / 180;

async function robotLoad() {
  const R = ST.robot;
  if (!R.urdf) return;
  const r = await act("design_robot_info", { urdf: R.urdf });
  if (r.ok) { R.info = r; if (!R.link || !r.links.find((l) => l.name === R.link)) R.link = ""; studyRender(); }
}

function chainOf(R) {   // the joints that matter to a link: those from the base to it and those beyond it
  if (!R.info || !R.link) return [];
  const byId = Object.fromEntries(R.info.joints.map((j) => [j.id, j]));
  const L = R.info.links.find((l) => l.name === R.link);
  const jid = L ? (R.info.joints.find((j) => j.name === L.joint) || {}).id : null;
  if (jid == null) return R.info.joints;
  const out = new Set();
  for (let c = jid; c && byId[c]; c = byId[c].parent) out.add(c);
  const below = (i) => { for (const j of R.info.joints) if (j.parent === i && !out.has(j.id)) { out.add(j.id); below(j.id); } };
  below(jid);
  R.info.joints.forEach((j) => { if (!out.has(j.id)) { let c = j.parent; while (c && c !== jid) c = (byId[c] || {}).parent; if (c === jid) out.add(j.id); } });
  return R.info.joints.filter((j) => out.has(j.id));
}

async function robotCompute() {
  const R = ST.robot, p = PRT.parts.find((x) => x.id === ST.part);
  const r = await act("design_robot_loads", { urdf: R.urdf, link: R.link, q: R.pose, v: R.v, a: R.a, payload: R.payload.mass > 0 ? R.payload : null, align: R.align, path: PRT.path, id: ST.part });
  if (r.ok) { R.res = r.loads; R.applied = false; studyChanged(); studyRender(); }
}

function robotApply() {
  const R = ST.robot, res = R.res;
  if (!res) return;
  ST.loads = ST.loads.filter((L) => !L.robot);
  PRT.mode = null;
  const add = (label, point, force, moment) => ST.loads.push({ ...newLoad(ST.loads.length + 1), label, type: "remote", robot: true, dir: "custom", force: force.map((x) => +x.toFixed(4)), moment: moment.map((x) => +x.toFixed(5)), at: point.map((x) => +x.toFixed(3)) });
  for (const c of res.children) add(`Robot: ${c.joint}`, c.point_mm, c.force, c.moment);
  if (res.payload) add(`Robot: payload ${res.payload.mass_kg} kg`, res.payload.point_mm, res.payload.force, [0, 0, 0]);
  // the CAD part is only a piece of the link (its motor, covers, fasteners are other parts): the rest of the link's mass is a load of its own,
  // at the link's centre of mass, so that the joint carries what it carries
  const p = PRT.parts.find((x) => x.id === ST.part), m = PRT.mats[ST.material];
  const rest = m && p ? res.mass_kg - p.vol_cm3 * 1e-6 * m.rho : 0;
  if (rest > 0.005) add(`Robot: the link's other components (${rest.toFixed(2)} kg)`, res.com_mm, res.body_accel.map((x) => x * rest), [0, 0, 0]);
  ST.gravity = { on: true, factor: 1, dir: "-z", vec: res.body_accel };
  R.applied = true;
  R.expected = res.reaction;
  studyChanged(); studyRender(); cadViz();
}

function robotProps(p) {
  const R = ST.robot, I = R.info, fmt3 = (v, n = 1) => v.map((x) => x.toFixed(n)).join(", ");
  const urdfs = PRT.urdfs || [];
  const out = [h("div", { class: "hint" }, "Where the loads come from: a robot model (URDF) in a pose, with a payload. Rigid-body dynamics gives the force and moment each joint transmits; this part's link takes its own weight, what hangs beyond it, and the payload. The faces by which the link is held become the fixed support, and the solver checks that its reaction equals the joint's.")];
  out.push(dsField("Robot (URDF)", dsSelect([{ value: "", label: urdfs.length ? "choose a robot" : "no URDF found" }, ...urdfs.map((u) => ({ value: u.path, label: u.label }))], R.urdf, { onchange: (ev) => { R.urdf = ev.target.value; R.info = null; R.res = null; R.link = ""; studyChanged(); robotLoad(); } })));
  if (R.urdf && !I) { out.push(h("button", { class: "btn small", onclick: robotLoad }, "Read the robot")); return out; }
  if (!I) return out;
  out.push(dsField("This part is the link", dsSelect([{ value: "", label: "choose the link" }, ...I.links.map((l) => ({ value: l.name, label: `${l.name} (${l.mass.toFixed(2)} kg)` }))], R.link, { onchange: (ev) => { R.link = ev.target.value; R.res = null; R.applied = false; if (!R.payload.link) R.payload.link = ""; studyChanged(); studyRender(); } }), "the CAD must be in the robot's zero pose, with the URDF's axes"));
  if (!R.link) return out;
  const ch = chainOf(R);
  out.push(h("div", { class: "hint" }, "Pose (degrees, or metres for a slide): the joints from the base to this link and beyond it."),
    h("div", { class: "st-pose" }, ...ch.map((j) => h("label", { class: "ds-f inline", title: j.name }, h("span", { class: "k" }, j.name.replace(/^openarm_/, "").replace(/_joint/, "")),
      h("input", { type: "number", step: j.prismatic ? "0.01" : "5", value: j.prismatic ? (R.pose[j.name] || 0) : +deg(R.pose[j.name] || 0).toFixed(2), style: "width:5.2em",
        oninput: (ev) => { const x = parseFloat(ev.target.value) || 0; R.pose[j.name] = j.prismatic ? x : rad(x); R.res = null; R.applied = false; studyChanged(); } })))),
    h("div", { class: "ds-row" },
      dsField("Joint speed rad/s", h("input", { type: "number", step: "0.1", value: R.v, style: "width:5em", oninput: (ev) => { R.v = parseFloat(ev.target.value) || 0; R.res = null; studyChanged(); } }), "all joints at once: the centrifugal part"),
      dsField("Acceleration rad/s²", h("input", { type: "number", step: "0.5", value: R.a, style: "width:5em", oninput: (ev) => { R.a = parseFloat(ev.target.value) || 0; R.res = null; studyChanged(); } }), "all joints at once, the worst moment of a move")),
    h("div", { class: "ds-row" },
      dsField("Payload kg", h("input", { type: "number", step: "0.1", min: "0", value: R.payload.mass, style: "width:5em", oninput: (ev) => { R.payload.mass = parseFloat(ev.target.value) || 0; R.res = null; studyChanged(); } })),
      dsField("Rides on link", dsSelect([{ value: "", label: "this link" }, ...I.links.map((l) => ({ value: l.name, label: l.name }))], R.payload.link, { onchange: (ev) => { R.payload.link = ev.target.value; R.res = null; studyChanged(); } }), "the last link of the arm, or this one")),
    h("div", { class: "ds-row" }, h("span", { class: "k" }, "payload centre m, in that link's frame"), ...[0, 1, 2].map((i) => h("label", { class: "ds-f inline" }, "xyz"[i], h("input", { type: "number", step: "0.01", value: R.payload.com[i], style: "width:5em", oninput: (ev) => { R.payload.com[i] = parseFloat(ev.target.value) || 0; R.res = null; studyChanged(); } })))),
    h("div", { class: "hint" }, "Alignment of the URDF to the CAD (the URDF's zero pose placed in the CAD's axes): shift in mm, then turn in degrees about x, y, z."),
    h("div", { class: "ds-row" }, h("span", { class: "k" }, "shift mm"), ...[0, 1, 2].map((i) => h("label", { class: "ds-f inline" }, "xyz"[i], h("input", { type: "number", step: "1", value: R.align.xyz_mm[i], style: "width:5.5em", oninput: (ev) => { R.align.xyz_mm[i] = parseFloat(ev.target.value) || 0; R.res = null; studyChanged(); } })))),
    h("div", { class: "ds-row" }, h("span", { class: "k" }, "turn °"), ...[0, 1, 2].map((i) => h("label", { class: "ds-f inline" }, "xyz"[i], h("input", { type: "number", step: "5", value: R.align.rpy_deg[i], style: "width:5.5em", oninput: (ev) => { R.align.rpy_deg[i] = parseFloat(ev.target.value) || 0; R.res = null; studyChanged(); } })))),
    h("div", { class: "ds-row" }, h("button", { class: "btn small primary", onclick: robotCompute }, "Compute the loads"),
      R.res && R.res.frame_check ? h("button", { class: "btn small", title: "shift the URDF so the link's centre of mass lands on the centre of this part's box (a first guess: check the turn)", onclick: async () => { const c = R.res.com_mm, t = R.res.frame_check.part_centre_mm; R.align.xyz_mm = R.align.xyz_mm.map((x, i) => +(x + t[i] - c[i]).toFixed(1)); await robotCompute(); } }, "Snap the link onto this part") : null,
      R.res ? h("button", { class: "btn small", onclick: robotApply }, R.applied ? "Applied: apply again" : "Apply to the study") : null));
  const r = R.res;
  if (r) {
    const fc = r.frame_check;
    out.push(h("div", { class: "st-robotres" },
      fc && fc.distance_mm > 60 ? h("div", { class: "hint warn-text" }, `The link's centre of mass is ${fc.distance_mm.toFixed(0)} mm from this part: the CAD and the URDF may not share a frame (the CAD must be in the zero pose). Check before trusting the loads.`) : fc ? h("div", { class: "hint" }, "The CAD and the URDF agree (the link's centre of mass is in or near this part).") : null,
      h("table", { class: "ds-table st-sum" }, h("tbody", {},
        ...[["Link", `${r.link} on ${r.joint}, ${r.mass_kg.toFixed(2)} kg`],
          ["Its own weight and inertia", `body acceleration (${fmt3(r.body_accel, 2)}) m/s²`],
          ["Held by its joint with", `force (${fmt3(r.reaction.force)}) N, moment (${fmt3(r.reaction.moment, 2)}) N·m`],
          ...r.children.map((c) => [`Carries ${c.joint}`, `force (${fmt3(c.force)}) N, moment (${fmt3(c.moment, 2)}) N·m at (${fmt3(c.point_mm, 0)}) mm`]),
          ...(r.payload ? [["Carries the payload", `(${fmt3(r.payload.force)}) N at (${fmt3(r.payload.point_mm, 0)}) mm`]] : []),
          ["Joint torques N·m", Object.entries(r.joint_torque).filter(([k]) => ch.some((j) => j.name === k)).map(([k, v]) => `${k.replace(/^openarm_/, "")} ${v.toFixed(1)}`).join(" · ")]].map(([a, b]) => h("tr", {}, h("td", {}, a), h("td", {}, b)))))));
  }
  return out;
}

// the convergence study's table, chart and verdict: each answer as a percentage of the finest mesh's, against the number of elements
function combosView(r) {   // each combination's answer: the governing one is the result above; a click shows another in the 3D view
  const target = ST.target_sf || 1.5, shown = ST.combo ?? r.governing;
  return h("div", { class: "st-conv" }, h("b", {}, "Load combinations"),
    h("table", { class: "ds-table st-sum" },
      h("thead", {}, h("tr", {}, h("th", {}, ""), h("th", {}, "Combination"), h("th", { class: "r" }, "SF"), h("th", { class: "r" }, "Peak MPa"), h("th", { class: "r" }, "Moves µm"))),
      h("tbody", {}, ...r.combos.map((c, j) => h("tr", { class: shown === j ? "sel" : "", style: "cursor:pointer", title: "show this combination in the 3D view: " + r.cases.map((n, i) => `${c.factors[i]} × ${n}`).join(" + "),
        onclick: () => { ST.combo = j; studyShow(ST.field, true); } },
        h("td", {}, j === r.governing ? "▲" : ""), h("td", {}, c.name), h("td", { class: "r" }, `${c.sf_far.toFixed(2)} ${c.sf_far >= target ? "✓" : c.sf_far >= 1 ? "!" : "✗"}`),
        h("td", { class: "r" }, c.peak_mpa.toFixed(0)), h("td", { class: "r" }, c.umax_um.toFixed(0)))))),
    h("div", { class: "hint" }, `▲ the combination with the lowest safety factor decides the verdict above. ${r.cases.length} cases solved once each; the combinations are their sums, so they cost nothing more.`));
}

function convergenceView(cv) {
  const runs = cv.runs.filter((x) => x.tets), vd = cv.verdict || {};
  if (runs.length < 2) return h("div", { class: "hint warn-text" }, "Only one mesh fitted in the limit of the machine: use a larger element size to run the study.");
  const W = 300, H = 130, pad = 28, xs = runs.map((x) => Math.log10(x.tets)), x0 = Math.min(...xs), x1 = Math.max(...xs) || x0 + 1;
  const px = (v) => pad + ((v - x0) / (x1 - x0 || 1)) * (W - pad - 8);
  const series = [["far_max_mpa", "stress away from loads", "#4aa3ff"], ["umax_um", "displacement", "#26cc40"], ["peak_mpa", "peak (a singularity grows)", "#e6532e"]];
  const norm = (k) => runs.map((x) => (100 * x[k]) / runs[runs.length - 1][k]);
  const all = series.flatMap(([k]) => norm(k)), lo = Math.min(80, ...all), hi = Math.max(120, ...all);
  const py = (v) => 6 + (1 - (v - lo) / (hi - lo)) * (H - 24);
  const svg = `<svg viewBox="0 0 ${W} ${H}" width="100%" style="max-width:${W * 1.4}px"><line x1="${pad}" x2="${W - 8}" y1="${py(100)}" y2="${py(100)}" stroke="#888" stroke-dasharray="3 3"/>`
    + series.map(([k, , c]) => `<polyline fill="none" stroke="${c}" stroke-width="2" points="${norm(k).map((v, i) => `${px(xs[i]).toFixed(1)},${py(v).toFixed(1)}`).join(" ")}"/>` + norm(k).map((v, i) => `<circle cx="${px(xs[i]).toFixed(1)}" cy="${py(v).toFixed(1)}" r="3" fill="${c}"/>`).join("")).join("")
    + `<text x="${pad}" y="${H - 3}" font-size="9" fill="currentColor">${(runs[0].tets / 1000).toFixed(0)}k</text><text x="${W - 30}" y="${H - 3}" font-size="9" fill="currentColor">${(runs[runs.length - 1].tets / 1000).toFixed(0)}k elements</text>`
    + `<text x="2" y="${py(100) + 3}" font-size="9" fill="currentColor">100%</text></svg>`;
  const box = h("div", { class: "st-conv" });
  box.innerHTML = svg;
  const verdict = vd.settled === null || vd.settled === undefined ? null
    : h("div", { class: "st-verdict " + (vd.settled ? "ok" : "bad") }, vd.settled
      ? `✓ Converged: the last refinement changed the stress away from the loads by ${vd.far_change_pct.toFixed(1)} % and the displacement by ${vd.u_change_pct.toFixed(1)} %.`
      : `✗ Not converged: the last refinement still changed the stress by ${vd.far_change_pct.toFixed(1)} % and the displacement by ${vd.u_change_pct.toFixed(1)} %. Use a finer size (the result shown is the finest mesh).`);
  return h("div", { class: "st-convbox" }, h("b", {}, "Mesh convergence"), box,
    h("div", { class: "st-legendrow" }, ...series.map(([, t, c]) => h("span", { class: "hint" }, h("span", { style: `color:${c}` }, "● "), t))),
    h("table", { class: "ds-table st-sum" }, h("thead", {}, h("tr", {}, ...["size mm", "tetrahedra", "away MPa", "peak MPa", "disp µm", "s"].map((t) => h("th", {}, t)))),
      h("tbody", {}, ...runs.map((x) => h("tr", {}, h("td", {}, x.h_mm), h("td", {}, x.tets), h("td", {}, x.far_max_mpa.toFixed(1)), h("td", {}, x.peak_mpa.toFixed(1)), h("td", {}, x.umax_um.toFixed(2)), h("td", {}, x.seconds))))),
    verdict, vd.peak_singular ? h("div", { class: "hint warn-text" }, "The peak keeps growing with every refinement: a singularity at a patch load, a point support or a sharp edge. Judge the part by the stress away from it, or round the corner / spread the load.") : null,
    cv.runs.some((x) => x.skipped) ? h("div", { class: "hint warn-text" }, "A finer mesh did not fit in the machine's limit (80k elements), so the study stopped there.") : null);
}
