// A simplified URDF from the CAD parts: when a robot is only a STEP or STL file. The parts are grouped into links (chosen in the
// 3D view or by their group in the file), each link's joint is placed by picking its bore or flange (the axis and its centre are
// fitted from the faces), and the server works out each link's mass, centre of mass and inertia from the meshes, writes visual and
// collision meshes and the URDF (urdf_builder.py). The definition is kept with the CAD file; the URDF is written to robots/<name>/
// of the workspace, where the strength study's "Loads from a robot" finds it.

const RB = { path: null, name: "robot", origin: [0, 0, 0], links: [], open: 0, out: null, busy: false, skipSmall: true, group: "" };
const rbLink = (k) => ({ name: k === 0 ? "base" : `link${k}`, parts: [], material: "aluminium 6061-T6", mass: "", parent: k === 0 ? "" : "", joint: k === 0 ? null : rbJoint(k) });
const rbJoint = (k) => ({ name: `joint${k}`, type: "revolute", axisMode: "faces", axis: [0, 0, 1], originMode: "faces", origin: [0, 0, 0], lower: -180, upper: 180, effort: 100, velocity: 3 });

async function rbOpen() {   // the definition kept with this CAD file, once per file
  if (!PRT.path || RB.path === PRT.path) return;
  RB.path = PRT.path;
  RB.out = null;
  const r = await act("design_robot_spec_load", { path: PRT.path });
  const s = r.ok ? r.spec : null;
  if (s && s.ui) { Object.assign(RB, s.ui); RB.path = PRT.path; }
  else { RB.name = "robot"; RB.origin = [0, 0, 0]; RB.links = [rbLink(0)]; RB.open = 0; }
  rbRender();
}

let rbSaveT = null;
function rbChanged() {
  clearTimeout(rbSaveT);
  rbSaveT = setTimeout(() => act("design_robot_spec_save", { path: RB.path, spec: { name: RB.name, links: [], ui: { name: RB.name, origin: RB.origin, links: RB.links, open: RB.open, skipSmall: RB.skipSmall } } }), 800);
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
        const axis = J.axisMode === "faces" && inf && inf.axis ? inf.axis : J.axis;
        const origin = J.originMode === "faces" && inf && inf.axis_centre ? inf.axis_centre.map((c) => c * 1000) : J.origin;
        o.joint = { name: J.name, type: J.type, axis, origin_mm: origin.map((x) => +Number(x).toFixed(3)), lower: J.lower, upper: J.upper, effort: J.effort, velocity: J.velocity };
      }
      return o;
    }),
  };
}

async function rbPick(k) {
  const key = `jax${k}`, on = PRT.mode === key;
  const r = await act("design_cad_pick", { mode: on ? null : key });
  if (r.ok) { PRT.mode = r.view.mode; PRT.jinfo = r.view.jinfo; PRT.jpicks = r.view.jpicks; rbRender(); }
}

async function rbAssign(k) {
  const ids = PRT.selected.filter((id) => { const p = PRT.parts.find((x) => x.id === id); return p && (!RB.skipSmall || p.kind !== "small"); });
  RB.links.forEach((L, i) => { L.parts = L.parts.filter((id) => !ids.includes(id)); });
  RB.links[k].parts = [...new Set([...RB.links[k].parts, ...ids])];
  rbChanged(); rbRender();
}

function rbAssignGroup(k, group) {
  const ids = PRT.parts.filter((p) => p.group === group && (!RB.skipSmall || p.kind !== "small")).map((p) => p.id);
  RB.links.forEach((L) => { L.parts = L.parts.filter((id) => !ids.includes(id)); });
  RB.links[k].parts = [...new Set([...RB.links[k].parts, ...ids])];
  rbChanged(); rbRender();
}

async function rbShowLink(k) {
  const ids = RB.links[k].parts;
  await cadShow(PRT.parts.filter((p) => p.meshed !== false).map((p) => p.id).filter((id) => RB.links.some((L) => L.parts.includes(id))), true);
  const r = await act("design_cad_select", { ids, mode: "set" });
  if (r.ok) { PRT.selected = r.view.selected; cadDraw(); }
}

async function rbBuild() {
  RB.busy = true; RB.out = null; rbRender();
  const r = await act("design_robot_build", { path: PRT.path, spec: { ...rbResolve(), ui: { name: RB.name, origin: RB.origin, links: RB.links, open: RB.open, skipSmall: RB.skipSmall } } });
  RB.busy = false;
  if (r.ok) { RB.out = r; await cadRefresh(); }
  rbRender();
}

function rbRender() {
  const el = $("#ds-rb");
  if (!el) return;
  if (!PRT.path || !PRT.parts || !PRT.parts.length) { el.replaceChildren(h("div", { class: "hint" }, "Load all the parts of a robot's STEP or STL file first (the CAD parts card above).")); return; }
  const groups = [...new Map(PRT.parts.filter((p) => p.group).map((p) => [p.group, 0])).keys()];
  const gcount = (g) => PRT.parts.filter((p) => p.group === g).length;
  const linkNames = RB.links.map((L) => L.name);
  const cards = RB.links.map((L, k) => {
    const open = RB.open === k, inf = rbInfo(k), J = L.joint;
    const est = rbPartMass(L);
    const head = h("div", { class: "rb-head" + (open ? " on" : ""), onclick: () => { RB.open = open ? -1 : k; rbRender(); } },
      h("b", {}, L.name), h("span", { class: "hint" }, `${L.parts.length} parts${est ? ` · ${est.toFixed(2)} kg solid` : ""}${L.parent ? ` · on ${L.parent}` : " · base"}`),
      h("span", { class: "grow" }), RB.links.length > 1 ? h("button", { class: "st-x", title: "remove this link", onclick: (ev) => { ev.stopPropagation(); RB.links.splice(k, 1); RB.links.forEach((x) => { if (x.parent === L.name) x.parent = ""; }); RB.open = 0; rbChanged(); rbRender(); } }, "×") : null);
    if (!open) return h("div", { class: "rb-link" }, head);
    const f = (label, inp, hint) => dsField(label, inp, hint);
    const num = (obj, key, w, step) => h("input", { type: "number", step: step || "any", value: obj[key], style: `width:${w || 5.5}em`, oninput: (ev) => { obj[key] = parseFloat(ev.target.value) || 0; rbChanged(); } });
    const num3 = (arr, tag) => h("div", { class: "ds-row" }, h("span", { class: "k" }, tag), ...[0, 1, 2].map((i) => h("label", { class: "ds-f inline" }, "xyz"[i], h("input", { type: "number", step: "any", value: arr[i], style: "width:6em", oninput: (ev) => { arr[i] = parseFloat(ev.target.value) || 0; rbChanged(); } }))));
    const body = [
      f("Name", h("input", { type: "text", value: L.name, onchange: (ev) => { const old = L.name; L.name = ev.target.value.replace(/[^\w-]/g, "_") || old; RB.links.forEach((x) => { if (x.parent === old) x.parent = L.name; }); rbChanged(); rbRender(); } })),
      h("div", { class: "ds-row" },
        h("button", { class: "btn small primary", disabled: !PRT.selected.length, onclick: () => rbAssign(k) }, `Assign the ${PRT.selected.length} chosen part${PRT.selected.length === 1 ? "" : "s"}`),
        h("button", { class: "btn small", disabled: !L.parts.length, onclick: () => rbShowLink(k) }, "Choose its parts in the view"),
        h("button", { class: "btn small", disabled: !L.parts.length, onclick: () => { L.parts = []; rbChanged(); rbRender(); } }, "Empty it")),
      groups.length ? f("or all the parts of a group", dsSelect([{ value: "", label: "choose a group" }, ...groups.map((g) => ({ value: g, label: `${g.split(" / ").slice(-2).join(" / ")} (${gcount(g)})` }))], RB.group, { onchange: (ev) => { if (ev.target.value) rbAssignGroup(k, ev.target.value); RB.group = ""; } }), "the file's own grouping: a joint's parts are often one group") : null,
      h("div", { class: "ds-row" },
        f("Material", dsSelect(Object.keys(PRT.mats).map((m) => ({ value: m, label: m })), L.material, { onchange: (ev) => { L.material = ev.target.value; rbChanged(); rbRender(); } }), "the density: mass = volume × density"),
        f("Mass kg (if known)", h("input", { type: "number", step: "any", min: "0", value: L.mass, placeholder: est ? est.toFixed(2) : "", style: "width:6em", oninput: (ev) => { L.mass = ev.target.value; rbChanged(); } }), "a real link is hollow and has motors: the datasheet's mass scales the inertia too")),
    ];
    if (k === 0) body.push(num3(RB.origin, "base origin mm"), h("div", { class: "hint" }, "the base's frame: its axes are the CAD's, its origin here (0 0 0 is the CAD's origin)."));
    else {
      body.push(h("div", { class: "rb-sub" },
        h("div", { class: "hint" }, `The joint that holds ${L.name} to its parent, at its bore or flange.`),
        f("Parent link", dsSelect([{ value: "", label: "choose" }, ...linkNames.filter((n) => n !== L.name).map((n) => ({ value: n, label: n }))], L.parent, { onchange: (ev) => { L.parent = ev.target.value; rbChanged(); rbRender(); } })),
        h("div", { class: "ds-row" }, f("Joint name", h("input", { type: "text", value: J.name, style: "width:9em", onchange: (ev) => { J.name = ev.target.value.replace(/[^\w-]/g, "_") || J.name; rbChanged(); } })),
          f("Type", dsSelect(["revolute", "continuous", "prismatic", "fixed"].map((v) => ({ value: v, label: v })), J.type, { onchange: (ev) => { J.type = ev.target.value; rbChanged(); rbRender(); } }))),
        h("div", { class: "ds-row" },
          h("button", { class: "btn small" + (PRT.mode === `jax${k}` ? " primary" : ""), onclick: () => rbPick(k) }, PRT.mode === `jax${k}` ? "● click the bore or flange faces in the 3D view — click to stop" : "Pick the joint's bore or flange in the 3D view"),
          h("button", { class: "btn small", disabled: !inf, onclick: async () => { const r = await act("design_robot_jclear", { key: `jax${k}` }); if (r.ok) { PRT.jinfo = r.view.jinfo; PRT.jpicks = r.view.jpicks; rbRender(); } } }, "Clear")),
        inf ? h("div", { class: "hint" }, `${inf.kind === "cylinder" ? `a bore or shaft, Ø ${(inf.radius_mm * 2).toFixed(1)} mm` : inf.kind === "plane" ? "a flat flange: its normal is the axis" : "no cylinder or plane found: type the axis"}${inf.axis ? ` · axis (${inf.axis.map((x) => x.toFixed(2)).join(", ")}) through (${inf.axis_centre.map((x) => (x * 1000).toFixed(1)).join(", ")}) mm` : ""}`) : h("div", { class: "hint" }, "Click the faces of the bore (all its patches) or the flange: the axis and its centre are fitted from them."),
        J.type !== "fixed" ? h("div", { class: "ds-row" },
          f("Axis from", dsSelect([{ value: "faces", label: "the picked faces" }, { value: "custom", label: "typed" }], J.axisMode, { onchange: (ev) => { J.axisMode = ev.target.value; rbChanged(); rbRender(); } })),
          f("Origin from", dsSelect([{ value: "faces", label: "the picked faces" }, { value: "custom", label: "typed" }], J.originMode, { onchange: (ev) => { J.originMode = ev.target.value; rbChanged(); rbRender(); } }))) : null,
        J.type !== "fixed" && (J.axisMode === "custom" || !(inf && inf.axis)) ? num3(J.axis, "axis x y z") : null,
        J.originMode === "custom" || !(inf && inf.axis_centre) ? num3(J.origin, "origin mm") : null,
        J.type === "revolute" || J.type === "prismatic" ? h("div", { class: "ds-row" }, f(J.type === "revolute" ? "Lower °" : "Lower mm", num(J, "lower", 5.5)), f(J.type === "revolute" ? "Upper °" : "Upper mm", num(J, "upper", 5.5))) : null,
        J.type !== "fixed" ? h("div", { class: "ds-row" }, f("Effort N·m", num(J, "effort", 5.5), "the motor's peak torque"), f("Speed rad/s", num(J, "velocity", 5.5))) : null));
    }
    return h("div", { class: "rb-link open" }, head, h("div", { class: "rb-body" }, ...body.filter(Boolean)));
  });
  const o = RB.out;
  el.replaceChildren(
    h("div", { class: "hint" }, "No URDF? Build a simplified one from the parts: group them into links, place each joint by picking its bore, and the mass, centre of mass and inertia come from the meshes."),
    h("div", { class: "ds-row" }, f2("Robot name", h("input", { type: "text", value: RB.name, style: "width:10em", onchange: (ev) => { RB.name = ev.target.value.replace(/[^\w-]/g, "_") || "robot"; rbChanged(); } })),
      h("label", { class: "ds-f inline" }, h("input", { type: "checkbox", checked: RB.skipSmall, onchange: (ev) => { RB.skipSmall = ev.target.checked; rbChanged(); } }), " leave out screws and nuts")),
    ...cards,
    h("div", { class: "ds-row" }, h("button", { class: "btn small", onclick: () => { RB.links.push(rbLink(RB.links.length)); RB.open = RB.links.length - 1; rbChanged(); rbRender(); } }, "+ Link"),
      h("button", { class: "btn small primary", disabled: RB.busy, onclick: rbBuild }, RB.busy ? "Building…" : "Build the URDF")),
    o ? h("div", { class: "rb-out" },
      h("div", { class: "st-verdict ok" }, `✓ ${o.urdf.split(/[\\/]/).slice(-3).join("/")}: ${o.links.length} links, ${o.joints ? o.joints.length : "?"} joints, ${o.total_mass_kg} kg`),
      ...(o.warnings || []).map((w) => h("div", { class: "hint warn-text" }, w)),
      h("table", { class: "ds-table st-sum" }, h("thead", {}, h("tr", {}, ...["link", "parts", "kg", "COM mm", "Ixx Iyy Izz kg·m²", "tris"].map((t) => h("th", {}, t)))),
        h("tbody", {}, ...o.links.map((r) => h("tr", {}, h("td", {}, r.link), h("td", {}, r.parts), h("td", {}, r.mass_kg), h("td", {}, r.com_mm.map((x) => x.toFixed(0)).join(", ")), h("td", {}, r.inertia_diag.join(", ")), h("td", {}, `${r.visual_tris}/${r.collision_tris}`))))),
      h("div", { class: "ds-row" },
        h("button", { class: "btn small", onclick: () => { ST.robot.urdf = o.urdf; ST.robot.info = null; ST.robot.link = ""; ST.robot.res = null; ST.sel = "robot"; if (typeof studyRender === "function") { robotLoad().then(() => studyRender()); } } }, "Use it in the strength study"),
        h("a", { class: "btn small", href: URL.createObjectURL(new Blob([o.urdf_text], { type: "text/xml" })), download: o.urdf.split(/[\\/]/).pop() }, "Download the URDF")),
      h("details", {}, h("summary", { class: "hint" }, "the URDF"), h("pre", { class: "ds-log" }, o.urdf_text))) : null);
}
const f2 = (label, inp) => dsField(label, inp);
