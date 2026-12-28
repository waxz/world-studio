// 3 · Robot (the CAD model card): a robot from the CAD parts. The parts are grouped into links (chosen in the 3D view, by a
// sub-assembly, or all the sub-assemblies at once), each link's joint is placed by picking its bore or flange in the 3D view (the axis
// and its centre are fitted from the faces) or typed; each link's mass comes from its material (volume x density) or is typed, its
// centre of mass and inertia from the meshes. Export writes the URDF, its meshes, a robot config and a project.yaml into a folder of
// its own (cad_export.py): Open it and the robot moves in MuJoCo, Steel or Isaac (the runner's simulator: the Tasks tab).
// The links and joints are kept with the project (cad.robot, default cad_robot.json) or, for another CAD file, with its cache.

const RB = { path: null, name: "robot", origin: [0, 0, 0], links: [], open: 0, out: null, busy: false, skipSmall: true, group: "",
  collision: "parts", calc: null, xjob: null, saving: false };
const rbLink = (k, name) => ({ name: name || (k === 0 ? "base" : `link${k}`), parts: [], material: "aluminium 6061-T6", mass: "", parent: "", joint: k === 0 ? null : rbJoint(k) });
const rbJoint = (k) => ({ name: `joint${k}`, type: "revolute", axisMode: "faces", axis: [0, 0, 1], originMode: "faces", origin: [0, 0, 0], lower: -180, upper: 180, effort: 10, velocity: 3 });
const rbSub = (g) => { const x = (g || "").split("/").map((s) => s.trim()).filter(Boolean); return x.length > 1 ? x[1] : "(top)"; };   // (top): drawn loose at the top level
const RB_UI = () => ({ name: RB.name, origin: RB.origin, links: RB.links, open: RB.open, skipSmall: RB.skipSmall, collision: RB.collision, tint: RB.tint, jaxes: RB.jaxes });
// each link's colour: its badge in the parts tree, its parts in the 3D view (when "colour the parts by link" is on)
const RB_COLORS = [[70, 120, 220], [230, 120, 50], [60, 170, 100], [200, 70, 150], [215, 180, 40], [50, 180, 195], [140, 100, 215], [175, 120, 80], [110, 150, 50], [225, 80, 90]];
const rbRgb = (k) => RB_COLORS[k % RB_COLORS.length];
const rbCss = (k) => `rgb(${rbRgb(k).join(",")})`;
const RB_AXES = { "+x": [1, 0, 0], "-x": [-1, 0, 0], "+y": [0, 1, 0], "-y": [0, -1, 0], "+z": [0, 0, 1], "-z": [0, 0, -1] };
const rbSame = (a, b) => a && b && a.every((x, i) => Math.abs(+x - b[i]) < 1e-6);

async function rbOpen() {   // the definition kept for this CAD file, once per file
  if (!PRT.path || RB.path === PRT.path) return;
  RB.path = PRT.path;
  RB.out = null; RB.calc = null;
  const r = await act("design_robot_spec_load", { path: PRT.path });
  const s = r.ok ? r.spec : null;
  if (s && s.ui) { Object.assign(RB, s.ui); RB.path = PRT.path; }
  else { RB.name = (PRT.path.split("/").pop() || "robot").replace(/\.[^.]+$/, "").replace(/[^\w-]/g, "_").slice(0, 40) || "robot"; RB.origin = [0, 0, 0]; RB.links = [rbLink(0)]; RB.open = 0; }
  const x = await act("design_robot_export_status");
  if (x.ok && x.xjob.state === "done" && x.xjob.result) RB.out = x.xjob.result;
  rbRender();
}

let rbSaveT = null;
function rbChanged() {
  RB.calc = null;
  clearTimeout(rbSaveT);
  rbSaveT = setTimeout(() => act("design_robot_spec_save", { path: RB.path, spec: { ...rbResolve(), ui: RB_UI() } }), 800);
}

const rbInfo = (k) => (PRT.jinfo || {})[`jax${k}`];
const rbPartMass = (L) => {
  const m = PRT.mats[L.material];
  return m ? L.parts.reduce((a, id) => { const p = PRT.parts.find((x) => x.id === id); return a + (p ? p.vol_cm3 * 1e-6 * m.rho : 0); }, 0) : 0;
};

function rbResolve() {   // the definition the server builds from: axes and origins from the picked faces unless typed
  return {
    name: RB.name, origin_mm: RB.origin,
    links: RB.links.map((L, k) => {
      const o = { name: L.name, parts: L.parts, material: L.material, mass_kg: L.mass ? Number(L.mass) : null, parent: L.parent || null };
      if (L.parent && L.joint) {
        const J = L.joint, inf = rbInfo(k);
        const axis = J.axisMode === "faces" && inf && inf.axis ? inf.axis.map((x) => (J.flip ? -x : x)) : J.axis;
        const origin = J.originMode === "faces" && inf && inf.axis_centre ? inf.axis_centre.map((c) => c * 1000) : J.origin;
        if (J.axisMode === "faces" && inf && inf.axis) J.axis = axis.map((x) => +x.toFixed(6));   // (kept: the picks are not saved)
        if (J.originMode === "faces" && inf && inf.axis_centre) J.origin = origin.map((x) => +Number(x).toFixed(3));
        o.joint = { name: J.name, type: J.type, axis, origin_mm: origin.map((x) => +Number(x).toFixed(3)), lower: J.lower, upper: J.upper, effort: J.effort, velocity: J.velocity };
      }
      return o;
    }),
  };
}

async function rbPick(k) {
  const key = `jax${k}`, on = PRT.mode === key;
  if (!on && typeof CC !== "undefined") { CC.ex.amount = 0; CC.ex.parts = 0; }   // (the server puts the parts back as built for the picking)
  const r = await act("design_cad_pick", { mode: on ? null : key });
  if (r.ok) { PRT.mode = r.view.mode; PRT.jinfo = r.view.jinfo; PRT.jpicks = r.view.jpicks; rbChanged(); rbRender(); }
}

function rbTake(k, ids) {   // the parts into link k (out of any other)
  ids = ids.filter((id) => { const p = PRT.parts.find((x) => x.id === id); return p && (!RB.skipSmall || p.kind !== "small"); });
  RB.links.forEach((L) => { L.parts = L.parts.filter((id) => !ids.includes(id)); });
  RB.links[k].parts = [...new Set([...RB.links[k].parts, ...ids])];
  rbChanged(); rbRender();
}
const rbAssign = (k) => rbTake(k, PRT.selected);
function rbDrop(ids) {   // the parts out of their links
  RB.links.forEach((L) => { L.parts = L.parts.filter((id) => !ids.includes(id)); });
  rbChanged(); rbRender();
}
function rbSelCentre() {   // the selected parts' middle (their boxes'), mm
  const P = PRT.selected.map((i) => PRT.parts.find((p) => p.id === i)).filter(Boolean);
  if (!P.length) return null;
  const lo = [0, 1, 2].map((i) => Math.min(...P.map((p) => p.bbox_mm[i]))), hi = [0, 1, 2].map((i) => Math.max(...P.map((p) => p.bbox_mm[i + 3])));
  return lo.map((x, i) => +((x + hi[i]) / 2).toFixed(2));
}

// the 3D view follows the builder: the open joint's axis (and every joint's, when asked) as arrows, the parts coloured by link
let rbAxSig = "", rbTintSig = "";
function rbAxes() {
  const mode = RB.jaxes || (RB.allAxes ? "all" : "open");   // (allAxes: the earlier switch)
  const on = RB.path === PRT.path && PRT.shown && PRT.shown.length && PRT.as !== "sim" && (mode === "all" || (mode === "open" && typeof CC !== "undefined" && CC.tab === "robot"));
  const spec = on ? rbResolve() : null;
  const items = on ? spec.links.map((o, k) => (o.joint && o.joint.type !== "fixed" && (mode === "all" || k === RB.open)
    ? { axis: o.joint.axis, origin_mm: o.joint.origin_mm, label: o.joint.name, active: k === RB.open } : null)).filter(Boolean) : [];
  const sig = JSON.stringify(items);
  if (sig !== rbAxSig) { rbAxSig = sig; act("design_robot_axes", { axes: items }); }
}
function rbTint() {
  const tint = {};
  if (RB.tint && RB.path === PRT.path) RB.links.forEach((L, k) => L.parts.forEach((id) => { tint[id] = rbRgb(k); }));
  const sig = JSON.stringify(tint);
  if (sig !== rbTintSig) { rbTintSig = sig; act("design_cad_tint", { tint }); }
}
const rbAssignGroup = (k, sub) => rbTake(k, PRT.parts.filter((p) => rbSub(p.group) === sub).map((p) => p.id));

function rbFromSubs() {   // a first guess: a link a sub-assembly, in the file's order, each on the one before (an arm's chain)
  const subs = [...new Set(PRT.parts.map((p) => rbSub(p.group)))].filter((s) => s !== "(top)");
  if (!subs.length) return toast("error", "the file has no sub-assemblies: assign the parts by hand");
  if (RB.links.some((L) => L.parts.length) && !confirm(`Replace the ${RB.links.length} links with one a sub-assembly (${subs.length})?`)) return;
  const bi = Math.max(0, subs.findIndex((s) => /base/i.test(s)));   // the base: a sub-assembly called so, else the first
  const order = [subs[bi], ...subs.filter((_, i) => i !== bi)], used = new Set();
  RB.links = order.map((s, k) => {
    let n = k === 0 ? "base" : s.replace(/[^\w-]/g, "_").toLowerCase() || `link${k}`;
    if (k && n === "base") n = "base_" + k;
    while (used.has(n)) n += "_";
    used.add(n);
    const L = rbLink(k, n);
    L.parts = PRT.parts.filter((p) => rbSub(p.group) === s && (!RB.skipSmall || p.kind !== "small")).map((p) => p.id);
    if (k) L.joint.name = `j${k}`;
    return L;
  });
  RB.links.forEach((L, k) => { if (k) L.parent = RB.links[k - 1].name; });
  RB.open = 1;
  rbChanged(); rbRender();
  toast("ok", `${subs.length} links from the sub-assemblies, each on the one before: check the parents, then pick each joint's bore`);
}

async function rbShowLink(k) {
  const ids = RB.links[k].parts;
  const r = await act("design_cad_select", { ids, mode: "set" });
  if (r.ok) { PRT.selected = r.view.selected; cadDraw(); rbRender(); }
}

async function rbCalc() {
  const r = await act("design_robot_inertia", { path: PRT.path, spec: rbResolve() });
  RB.calc = r.ok ? r : null;
  rbRender();
}

async function rbValidate() {   // the URDF built into the project's robot/.staging/ and checked (the server's job: polled)
  const r = await act("design_robot_export", { path: PRT.path, spec: { ...rbResolve(), ui: RB_UI() }, collision: RB.collision });
  if (!r.ok) return;
  RB.busy = true; RB.out = null; RB.xjob = r.xjob; rbRender();
  for (;;) {
    await new Promise((ok) => setTimeout(ok, 1000));
    const x = await act("design_robot_export_status");
    if (!x.ok) break;
    RB.xjob = x.xjob;
    if (x.xjob.state !== "running") { if (x.xjob.state === "failed") toast("error", x.xjob.error); else RB.out = x.xjob.result; break; }
    rbRender();
  }
  RB.busy = false; rbRender();
}

// the project's CAD robot: its config (cad.robot), its name, its simulator (runner.kind: none until one is bound)
function rbCadRobot() {
  const p = (st() && st().project) || {}, cfg = (p.cad || {}).robot;
  if (!cfg) return null;
  const pr = (p.robots || []).find((r) => r.config === cfg), name = pr ? pr.name : null;
  const card = name ? (st().robots || []).find((r) => r.name === name) : null;
  const runner = card && card.config && card.config.runner ? card.config.runner.kind : "none";
  return { config: cfg, name, runner, placeholder: !!(card && card.joints && card.joints.length === 1 && (card.joints[0].name || card.joints[0]) === "placeholder") };
}
async function rbSave() {
  const o = RB.out; if (!o) return;
  if (!o.validation.ok && !confirm("Some checks failed. Save this URDF over the robot's anyway?")) return;
  RB.saving = true; rbRender();
  const r = await act("workspace_cad_save", { urdf: o.urdf });
  RB.saving = false;
  if (r.ok) { RB.out = null; toast("ok", "saved: the robot is the URDF made from the CAD now (the project opened again)"); }
  rbRender();
}
async function rbBind(kind) {
  RB.saving = true; rbRender();
  const r = await act("workspace_cad_bind", { kind });
  RB.saving = false;
  if (r.ok) toast("ok", kind === "none" ? "no simulator: its runner and controller do not run" : `bound to ${kind}: its runner and controller start (Tasks shows them); move it in Explore or Control`);
  rbRender();
}

function rbPartsBox(L, k, subs, scount) {   // a link's parts: listed by sub-assembly, each taken out with ×, a click selects it
  const mine = PRT.selected.filter((id) => L.parts.includes(id)), sel = new Set(PRT.selected);
  const P = L.parts.map((id) => PRT.parts.find((p) => p.id === id)).filter(Boolean);
  const by = new Map();
  for (const p of P) { const g = (p.group || "").split("/").map((x) => x.trim()).filter(Boolean).slice(1).join(" / ") || "(top)"; if (!by.has(g)) by.set(g, []); by.get(g).push(p); }
  const label = (p) => (typeof atLabel === "function" ? atLabel(p) : p.name);
  const rows = [];
  for (const [g, ps] of by) {
    rows.push(h("div", { class: "rbl-pg" }, h("span", { onclick: (ev) => (typeof atSelect === "function" ? atSelect(ps.map((p) => p.id), ev.ctrlKey || ev.metaKey ? "toggle" : "set") : null) }, `${g} (${ps.length})`),
      h("button", { class: "st-x", title: `take the ${ps.length} out of ${L.name}`, onclick: () => rbDrop(ps.map((p) => p.id)) }, "×")));
    for (const p of ps.sort((a, b) => b.vol_cm3 - a.vol_cm3))
      rows.push(h("div", { class: "rbl-pr" + (sel.has(p.id) ? " sel" : ""), onclick: (ev) => (typeof atSelect === "function" ? atSelect([p.id], ev.ctrlKey || ev.metaKey ? "toggle" : "set") : null) },
        h("span", { class: "at-ic " + p.kind }, (typeof AT_KIND !== "undefined" && AT_KIND[p.kind] ? AT_KIND[p.kind][0] : "◧")), h("span", { class: "at-name" }, label(p)),
        h("span", { class: "at-meta" }, `${p.vol_cm3.toFixed(1)} cm³`),
        h("button", { class: "st-x", title: `take it out of ${L.name}`, onclick: (ev) => { ev.stopPropagation(); rbDrop([p.id]); } }, "×")));
  }
  return h("div", { class: "rbl-parts" },
    h("div", { class: "rbl-ph" }, h("span", { class: "rbl-dot", style: `background:${rbCss(k)}` }), h("b", {}, `Parts ${L.parts.length}`),
      h("button", { class: "btn small primary", disabled: !PRT.selected.length, title: "the parts selected in the tree or the 3D view into this link (out of any other)", onclick: () => rbAssign(k) }, `+ Add ${PRT.selected.length || ""} selected`.replace("  ", " ")),
      h("button", { class: "btn small", disabled: !mine.length, title: "the selected parts that are in this link, taken out", onclick: () => rbDrop(mine) }, `− Remove ${mine.length || ""} selected`.replace("  ", " ")),
      h("button", { class: "btn small", disabled: !L.parts.length, title: "select this link's parts (tree and 3D view; then Isolate or Zoom to in the view bar)", onclick: () => rbShowLink(k) }, "Select"),
      subs.length > 1 ? dsSelect([{ value: "", label: "+ a sub-assembly…" }, ...subs.map((g) => ({ value: g, label: `${g} (${scount(g)})` }))], "", { title: "every part of a sub-assembly into this link", onchange: (ev) => { if (ev.target.value) rbAssignGroup(k, ev.target.value); } }) : null,
      h("button", { class: "btn small", disabled: !L.parts.length, title: "take every part out", onclick: () => { if (confirm(`Take the ${L.parts.length} parts out of ${L.name}?`)) { L.parts = []; rbChanged(); rbRender(); } } }, "Empty")),
    rows.length ? h("div", { class: "rbl-plist" }, ...rows) : h("div", { class: "hint" }, "No parts yet: select them in the tree (1 · Parts) or the 3D view, then + Add; or + a sub-assembly. A part is in one link: adding it here takes it out of another."));
}

function rbAxisBox(J, k, inf) {   // a joint's axis: a detected axis, picked faces (flipped if need be), a principal direction, or typed
  const faces = J.axisMode === "faces", pre = !faces && !J.typed && Object.entries(RB_AXES).find(([, v]) => rbSame(J.axis, v));
  const set = (fn) => { fn(); rbChanged(); rbRender(); };
  const pick = PRT.mode === `jax${k}`;
  const startPick = () => { set(() => { J.axisMode = "faces"; J.originMode = "faces"; J.typed = false; }); if (!pick) rbPick(k); };
  const num3 = (arr) => [0, 1, 2].map((i) => h("label", { class: "ds-f inline" }, "xyz"[i], h("input", { type: "number", step: "any", value: arr[i], style: "width:5.5em", oninput: (ev) => { arr[i] = parseFloat(ev.target.value) || 0; rbChanged(); rbAxes(); } })));
  const spec = rbResolve().links[k].joint || {}, ax = spec.axis || J.axis, org = spec.origin_mm || J.origin;
  // the detected axes: those through this link's or its parent's parts first
  let det = null;
  if (typeof AX !== "undefined") {
    if (!AX.list && !AX.busy && PRT.meshed.length) axLoad();
    if (AX.list) {
      const mine = new Set(RB.links[k].parts), par = RB.links.find((x) => x.name === RB.links[k].parent), pp = new Set(par ? par.parts : []);
      const score = (a) => a.parts.filter((i) => mine.has(i)).length * 2 + a.parts.filter((i) => pp.has(i)).length;
      const ranked = AX.list.map((a) => ({ a, s: score(a) })).sort((x, y) => (y.s > 0) - (x.s > 0) || y.a.area_mm2 - x.a.area_mm2).slice(0, 40);
      const cur = AX.list.find((a) => axOnLine(a, ax, org));
      det = dsSelect([{ value: "", label: cur ? `on: ${axDiam(cur)} mm ${axDirLabel(cur)} (${cur.parts.length} parts)` : "choose a detected axis…" },
        ...ranked.map(({ a, s }) => ({ value: String(a.i), label: `${s ? "★ " : ""}${axDiam(a)} mm · ${axDirLabel(a)} · through (${a.origin_mm.map((x) => Math.round(x)).join(", ")}) · ${a.parts.slice(0, 2).map((id) => { const p = atPart(id); return p ? p.name : id; }).join(", ")}${a.parts.length > 2 ? ` +${a.parts.length - 2}` : ""}` }))],
        "", { title: "the assembly's bores and shafts (1 · Parts → Axes): ★ through this link's or its parent's parts", onchange: (ev) => { if (ev.target.value !== "") axUse(AX.list[+ev.target.value], k); } });
    }
  }
  return h("div", { class: "rbl-axis" + (pick ? " picking" : "") },
    h("div", { class: "ds-row" }, h("span", { class: "k" }, "Detected"), det || h("span", { class: "hint" }, AX && AX.busy ? "finding the bores and shafts…" : "mesh the parts first")),
    h("div", { class: "ds-row" }, h("span", { class: "k" }, "Axis"),
      h("span", { class: "seg" },
        h("button", { class: faces ? "on" : "", title: "click a bore, shaft or flange in the 3D view: the axis and its point are fitted to the faces", onclick: startPick }, "pick faces"),
        ...Object.entries(RB_AXES).map(([n, v]) => h("button", { class: pre && pre[0] === n ? "on" : "", title: `the CAD's ${n} direction`, onclick: () => set(() => { J.axisMode = "custom"; J.axis = [...v]; J.typed = false; }) }, n.replace("-", "−"))),
        h("button", { class: !faces && !pre ? "on" : "", title: "type the direction", onclick: () => set(() => { J.axisMode = "custom"; J.axis = J.axis.map((x) => +(+x).toFixed(4)); J.typed = true; }) }, "typed")),
      h("button", { class: "btn small", title: "the other way round (the joint turns the other way for a positive angle)", onclick: () => set(() => { if (faces) J.flip = !J.flip; else { J.axis = J.axis.map((x) => (+x ? -x : 0)); } }) }, "⇄ Flip")),
    !faces && !pre ? h("div", { class: "ds-row" }, h("span", { class: "k" }, "direction"), ...num3(J.axis)) : null,
    pick ? h("div", { class: "rbl-picking" }, h("b", {}, `● Picking for ${J.name}`), " click the faces of a bore, a shaft or a flange in the 3D view (a click again takes a face out)",
      h("button", { class: "btn small primary", onclick: () => rbPick(k) }, "Done (Esc)")) : null,
    h("div", { class: "ds-row" }, h("span", { class: "k" }, "Point"),
      h("span", { class: "seg" },
        h("button", { class: J.originMode === "faces" ? "on" : "", title: "the picked bore's centre line (or the flange's middle)", onclick: () => set(() => { J.originMode = "faces"; }) }, "picked faces"),
        h("button", { class: J.originMode !== "faces" ? "on" : "", title: "type it, mm in the CAD's frame", onclick: () => set(() => { J.originMode = "custom"; J.origin = org.map((x) => +(+x).toFixed(2)); }) }, "typed")),
      h("button", { class: "btn small", disabled: !PRT.selected.length, title: "the middle of the selected parts (their boxes): a motor, a bearing", onclick: () => set(() => { J.originMode = "custom"; J.origin = rbSelCentre(); }) }, "middle of the selection")),
    J.originMode !== "faces" ? h("div", { class: "ds-row" }, h("span", { class: "k" }, "mm"), ...num3(J.origin)) : null,
    inf ? h("div", { class: "ds-row" }, h("span", { class: "hint" }, inf.kind === "cylinder" ? `picked: a bore or shaft, Ø ${(inf.radius_mm * 2).toFixed(1)} mm, ${inf.faces} face${inf.faces > 1 ? "s" : ""}` : inf.kind === "plane" ? "picked: a flat flange (its normal is the axis)" : "picked: no cylinder or plane found: pick other faces, or choose a direction"),
        h("button", { class: "btn small", onclick: async () => { const r = await act("design_robot_jclear", { key: `jax${k}` }); if (r.ok) { PRT.jinfo = r.view.jinfo; PRT.jpicks = r.view.jpicks; rbRender(); } } }, "Clear the picks"))
      : (faces || J.originMode === "faces") && !pick ? h("div", { class: "hint warn-text" }, "nothing picked yet: the last values are used until faces are picked (pick faces, or a detected axis)") : null,
    h("div", { class: "rbl-ax-now" }, h("span", { class: "rbl-arrow" }, "➜"), `axis (${ax.map((x) => (+x).toFixed(3)).join(", ")}) through (${org.map((x) => (+x).toFixed(1)).join(", ")}) mm`, h("span", { class: "hint" }, " · the orange arrow in the 3D view")));
}

function rbRender() {
  const el = $("#ds-rb");
  if (!el) return;
  if (!PRT.path || !PRT.parts || !PRT.parts.length) { el.replaceChildren(h("div", { class: "hint" }, "Load the parts of the robot's STEP or STL file first (1 · Parts: Load all parts).")); return; }
  const subs = [...new Set(PRT.parts.map((p) => rbSub(p.group)))];
  const scount = (g) => PRT.parts.filter((p) => rbSub(p.group) === g).length;
  const linkNames = RB.links.map((L) => L.name);
  const inLink = new Set(RB.links.flatMap((L) => L.parts));
  const loose = PRT.parts.filter((p) => !inLink.has(p.id) && (!RB.skipSmall || p.kind !== "small"));
  const f = (label, inp, hint) => dsField(label, inp, hint);
  const cards = RB.links.map((L, k) => {
    const open = RB.open === k, inf = rbInfo(k), J = L.joint;
    const est = rbPartMass(L);
    const head = h("div", { class: "rbl-head" + (open ? " on" : ""), onclick: () => { RB.open = open ? -1 : k; rbRender(); } },
      h("span", { class: "rbl-dot", style: `background:${rbCss(k)}` }), h("b", {}, L.name), h("span", { class: "hint" }, `${L.parts.length} parts · ${L.mass ? `${L.mass} kg typed` : est ? `${est.toFixed(2)} kg solid` : "no mass"}${L.parent ? ` · ${J ? J.type : ""} on ${L.parent}` : " · base"}`),
      h("span", { class: "grow" }), RB.links.length > 1 ? h("button", { class: "st-x", title: "remove this link", onclick: (ev) => { ev.stopPropagation(); RB.links.splice(k, 1); RB.links.forEach((x) => { if (x.parent === L.name) x.parent = ""; }); RB.open = 0; rbChanged(); rbRender(); } }, "×") : null);
    if (!open) return h("div", { class: "rbl-link" }, head);
    const num = (obj, key, w, step) => h("input", { type: "number", step: step || "any", value: obj[key], style: `width:${w || 5.5}em`, oninput: (ev) => { obj[key] = parseFloat(ev.target.value) || 0; rbChanged(); } });
    const num3 = (arr, tag) => h("div", { class: "ds-row" }, h("span", { class: "k" }, tag), ...[0, 1, 2].map((i) => h("label", { class: "ds-f inline" }, "xyz"[i], h("input", { type: "number", step: "any", value: arr[i], style: "width:6em", oninput: (ev) => { arr[i] = parseFloat(ev.target.value) || 0; rbChanged(); } }))));
    const body = [
      h("div", { class: "ds-row" },
        f("Name", h("input", { type: "text", value: L.name, style: "width:9em", onchange: (ev) => { const old = L.name; L.name = ev.target.value.replace(/[^\w-]/g, "_") || old; RB.links.forEach((x) => { if (x.parent === old) x.parent = L.name; }); rbChanged(); rbRender(); } })),
        k ? f("On (parent)", dsSelect([{ value: "", label: "choose" }, ...linkNames.filter((n) => n !== L.name).map((n) => ({ value: n, label: n }))], L.parent, { onchange: (ev) => { L.parent = ev.target.value; rbChanged(); rbRender(); } })) : null),
      rbPartsBox(L, k, subs, scount),
      h("div", { class: "ds-row" },
        f("Material", dsSelect(Object.keys(PRT.mats).map((m) => ({ value: m, label: m })), L.material, { onchange: (ev) => { L.material = ev.target.value; rbChanged(); rbRender(); } }), "mass = the parts' volume × its density"),
        f("Mass kg", h("input", { type: "number", step: "any", min: "0", value: L.mass, placeholder: est ? est.toFixed(3) : "", style: "width:6em", oninput: (ev) => { L.mass = ev.target.value; rbChanged(); } }), "typed (weighed, datasheets): the inertia is scaled to it")),
    ];
    if (k === 0) body.push(num3(RB.origin, "base origin mm"), h("div", { class: "hint" }, "the robot's frame: the CAD's axes (z up as drawn), its origin here."));
    else {
      body.push(h("div", { class: "rbl-sub" },
        h("div", { class: "ds-row" }, f("Joint", h("input", { type: "text", value: J.name, style: "width:7em", onchange: (ev) => { J.name = ev.target.value.replace(/[^\w-]/g, "_") || J.name; rbChanged(); } })),
          f("Type", dsSelect(["revolute", "continuous", "prismatic", "fixed"].map((v) => ({ value: v, label: v })), J.type, { onchange: (ev) => { J.type = ev.target.value; rbChanged(); rbRender(); } }))),
        J.type !== "fixed" ? rbAxisBox(J, k, inf) : null,
        J.type === "revolute" || J.type === "prismatic" ? h("div", { class: "ds-row" }, f(J.type === "revolute" ? "Lower °" : "Lower mm", num(J, "lower", 6.5)), f(J.type === "revolute" ? "Upper °" : "Upper mm", num(J, "upper", 6.5)),
          f(J.type === "prismatic" ? "Effort N" : "Effort N·m", num(J, "effort", 5), "the drive's peak: the simulator caps it there"), f(J.type === "prismatic" ? "Speed m/s" : "Speed rad/s", num(J, "velocity", 4))) : null,
        J.type === "continuous" ? h("div", { class: "ds-row" }, f("Effort N·m", num(J, "effort", 5)), f("Speed rad/s", num(J, "velocity", 4))) : null));
    }
    return h("div", { class: "rbl-link open" }, head, h("div", { class: "rbl-body" }, ...body.filter(Boolean)));
  });
  const c = RB.calc, o = RB.out, xj = RB.xjob;
  const proj = (st() && st().project) || {};
  const cr = rbCadRobot();
  el.replaceChildren(
    h("div", { class: "hint" }, "1. Links: the parts that move together (the base, then one a joint). 2. Each joint: its parent, its bore picked in the 3D view, its limits and effort. 3. Masses: a material or a typed mass a link. 4. Create and validate the URDF, save it over the project's placeholder. 5. Bind a simulator and move it."),
    h("div", { class: "ds-row" }, f("Robot name", h("input", { type: "text", value: RB.name, style: "width:12em", onchange: (ev) => { RB.name = ev.target.value.replace(/[^\w-]/g, "_") || "robot"; rbChanged(); rbRender(); } })),
      h("button", { class: "btn small", title: "one link a sub-assembly of the file, each on the one before", onclick: rbFromSubs }, "Links from the sub-assemblies"),
      h("label", { class: "ds-f inline" }, h("input", { type: "checkbox", checked: RB.skipSmall, onchange: (ev) => { RB.skipSmall = ev.target.checked; rbChanged(); } }), " leave out screws and nuts"),
      h("span", { class: "hint" }, "colours and arrows: the view bar above")),
    ...cards,
    h("div", { class: "ds-row" }, h("button", { class: "btn small", onclick: () => { const L = rbLink(RB.links.length); L.parent = RB.links[RB.links.length - 1].name; RB.links.push(L); RB.open = RB.links.length - 1; rbChanged(); rbRender(); } }, "+ Link"),
      loose.length ? h("button", { class: "btn small", title: "choose them in the 3D view, then add them to a link", onclick: async () => { const r = await act("design_cad_select", { ids: loose.map((p) => p.id), mode: "set" }); if (r.ok) { PRT.selected = r.view.selected; cadDraw(); rbRender(); } } }, `${loose.length} parts in no link: choose them`) : h("span", { class: "hint" }, "every part is in a link")),
    // masses and inertia
    h("div", { class: "rbl-step" }, h("b", {}, "Mass and inertia"),
      h("button", { class: "btn small", onclick: rbCalc }, "Calculate"),
      h("span", { class: "hint" }, "from the parts' meshes: the material's density, or scaled to the typed mass")),
    c ? h("table", { class: "ds-table cad-jtable" }, h("tr", {}, ...["link", "parts", "kg", "centre of mass mm", "Ixx Iyy Izz kg·m²"].map((t) => h("th", {}, t))),
      ...c.links.map((r) => h("tr", {}, h("td", { class: "mono" }, r.link), h("td", {}, r.parts), h("td", {}, r.mass_kg ?? "–"), h("td", {}, r.com_mm ? r.com_mm.join(", ") : ""),
        h("td", { title: r.inertia ? JSON.stringify(r.inertia) : "" }, r.inertia ? [0, 1, 2].map((i) => r.inertia[i][i]).join(", ") : ""))),
      h("tr", {}, h("td", {}, h("b", {}, "total")), h("td", {}), h("td", {}, h("b", {}, c.total_kg)), h("td", {}), h("td", {}))) : null,
    // create, validate, save over the placeholder
    h("div", { class: "rbl-step" }, h("b", {}, "URDF"), h("span", { class: "hint" }, cr ? `the project's robot ${cr.name || ""}: ${cr.placeholder ? "a placeholder until one is saved" : "made from the CAD"}` : "")),
    !cr ? h("div", { class: "hint warn-text" }, "The project has no CAD robot yet: use this file as the project's CAD model (the button at the top of the card) first: it gets a placeholder URDF.") : null,
    h("div", { class: "ds-row" },
      f("Collision shapes", dsSelect([["parts", "a convex hull a part"], ["hull", "one hull a link"], ["decompose", "decomposed (V-HACD)"]].map(([v, l]) => ({ value: v, label: l })), RB.collision, { onchange: (ev) => { RB.collision = ev.target.value; rbChanged(); } })),
      h("button", { class: "btn small primary", disabled: RB.busy || !cr, onclick: rbValidate }, RB.busy ? `building and checking… ${xj ? Math.round(xj.elapsed) + " s" : ""}` : "Create and validate"),
      o ? h("button", { class: "btn small" + (o.validation.ok ? " primary" : ""), disabled: RB.saving, title: "the URDF and its meshes over the robot's (the placeholder), its config's joints and drives; the project opens again", onclick: rbSave }, RB.saving ? "saving…" : "Save to the project") : null),
    o ? h("div", { class: "rb-out" },
      h("div", { class: "st-verdict " + (o.validation.ok ? "ok" : "bad") }, `${o.validation.ok ? "✓ every check passed" : "✗ some checks failed"} · ${o.links.length} links · ${o.total_mass_kg} kg from the parts · compiled in MuJoCo: ${o.validation.compiled_mass_kg ?? "–"} kg`),
      h("table", { class: "ds-table cad-jtable" }, ...o.validation.checks.map((c) => h("tr", {}, h("td", { class: c.ok ? "ok" : "bad" }, c.ok ? "✓" : "✗"), h("td", {}, c.check), h("td", { class: "hint" }, c.detail)))),
      ...(o.warnings || []).slice(0, 4).map((w) => h("div", { class: "hint" }, w)),
      h("table", { class: "ds-table st-sum" }, h("thead", {}, h("tr", {}, ...["link", "parts", "kg", "COM mm", "Ixx Iyy Izz kg·m²", "tris vis/col"].map((t) => h("th", {}, t)))),
        h("tbody", {}, ...o.links.map((r) => h("tr", {}, h("td", {}, r.link), h("td", {}, r.parts), h("td", {}, r.mass_kg), h("td", {}, r.com_mm.map((x) => x.toFixed(0)).join(", ")), h("td", {}, r.inertia_diag.join(", ")), h("td", {}, `${r.visual_tris}/${r.collision_tris}`))))),
      h("details", {}, h("summary", { class: "hint" }, "the URDF"), h("pre", { class: "ds-log" }, o.urdf_text || ""))) : null,
    // the simulator bound to the robot
    cr ? h("div", { class: "rbl-step" }, h("b", {}, "Simulator"),
      h("span", { class: "seg" }, ...[["none", "none"], ["mujoco", "MuJoCo"], ["steel", "Steel"], ["isaac", "Isaac Sim"]].map(([k, l]) =>
        h("button", { class: cr.runner === k ? "on" : "", disabled: RB.saving, title: k === "none" ? "no simulator: no runner or controller" : `runner.kind: ${k}: its runner and controller start`, onclick: () => (cr.runner === k ? null : rbBind(k)) }, l))),
      h("span", { class: "hint" }, cr.runner === "none" ? "not bound: the robot does not move" : "bound: move it with Explore's sliders and Go, or Control")) : null);
  rbAxes(); rbTint();
}
