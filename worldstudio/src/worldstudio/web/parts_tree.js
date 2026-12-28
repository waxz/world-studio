// The CAD model card's assembly viewer, as a CAD program has it:
//  - the view bar (above the card's tabs, the one place for the 3D view's display): isolate, hide, show all, zoom, see-through,
//    colours (by kind or by robot link), the joints' arrows, the scene (robots, floor) and the simulator's view;
//  - 1 · Parts: the assembly tree (same-named parts in one assembly are instances <1>, <2>...), or the axis viewer: the assembly's
//    bores and shafts found on its meshes, coaxial faces of several parts as one line (a joint's axis is usually one), to look at
//    in the 3D view, measure (angle, distance between two) and use for a robot joint;
//  - the keyboard: H hide, Shift + H show all, I isolate, F zoom, Esc clears the selection (or stops picking), Ctrl + A selects all.
// The selection is one with the 3D view's (a click there, Shift + drag a box) and the Robot tab's. design.js's PRT holds the file,
// the parts, the selection (PRT.selected) and the parts shown (PRT.shown); the server's step_parts.PartsView draws them.
"use strict";

const TREE = { path: null, root: null, open: new Set(), last: null, scroll: 0, sig: "", view: localStorage.getItem("ws.atview") || "parts" };
const AT_KIND = { part: ["◧", "part"], motor: ["⚙", "motor (a solid block)"], small: ["⊙", "screw, nut, pin"] };

function atBuild() {   // the tree of the parts' assembly paths, built once a file (and again when its parts change)
  const sig = `${PRT.path}|${PRT.parts.length}`;
  if (TREE.root && TREE.sig === sig) return TREE.root;
  TREE.sig = sig;
  const root = { key: "", name: "", kids: new Map(), parts: [], depth: -1 };
  const seen = new Map();
  for (const p of PRT.parts) {
    let n = root;
    const segs = (p.group || "").split("/").map((s) => s.trim()).filter(Boolean);
    segs.forEach((s, i) => {
      if (!n.kids.has(s)) n.kids.set(s, { key: segs.slice(0, i + 1).join(" / "), name: s, kids: new Map(), parts: [], depth: i });
      n = n.kids.get(s);
    });
    n.parts.push(p.id);
    const k = `${n.key}|${p.name}`;
    seen.set(k, (seen.get(k) || 0) + 1);
    p._inst = seen.get(k); p._nk = k;
  }
  for (const p of PRT.parts) p._many = seen.get(p._nk) > 1;
  const all = (n) => { n.all = [...n.parts]; for (const c of n.kids.values()) n.all.push(...all(c)); return n.all; };
  all(root);
  if (TREE.path !== PRT.path) {   // a new file: its top assembly and the next level open; its axes found again
    TREE.path = PRT.path; TREE.open = new Set(); TREE.last = null; TREE.scroll = 0;
    for (const c of root.kids.values()) TREE.open.add(c.key);
    AX.list = null; AX.shown = new Set(); AX.active = [];
  }
  TREE.root = root;
  return root;
}

const atPart = (id) => PRT.parts.find((p) => p.id === id);
const atLabel = (p) => (p._many ? `${p.name} <${p._inst}>` : p.name);
const atLinkOf = (id) => (typeof RB !== "undefined" && RB.path === PRT.path ? RB.links.findIndex((L) => L.parts.includes(id)) : -1);

// ---------- the 3D view: selection and visibility ----------
async function atSelect(ids, mode = "set") {
  const cur = PRT.selected;
  PRT.selected = mode === "set" ? [...new Set(ids)] : mode === "add" ? [...new Set([...cur, ...ids])]
    : ids.every((i) => cur.includes(i)) ? cur.filter((i) => !ids.includes(i)) : [...new Set([...cur, ...ids])];
  cadDraw();   // (the tree, the view bar, the header's STL buttons, the strength study and the Robot tab follow it)
  if (PRT.shown.length) { const r = await act("design_cad_select", { ids: PRT.selected, mode: "set" }); if (r.ok) PRT.selected = r.view.selected; }
}
async function atShowSet(ids, frame) {   // exactly these parts shown (meshed ones only; none: all hidden, the picks and colours kept)
  ids = [...new Set(ids)].filter((i) => PRT.meshed.includes(i));
  const r = await act("design_cad_show", { path: PRT.path, ids, isolate: PRT.isolate, selected: PRT.selected, frame: !!frame && ids.length > 0, allow_empty: true });
  if (r.ok) { PRT.shown = r.view.shown; PRT.selected = r.view.selected; viewSrcSync(r.view); cadPoll(true); cadList(); vbDraw(); if (typeof cadFea === "function") cadFea(); }
}
const atHide = (ids) => atShowSet(PRT.shown.filter((i) => !ids.includes(i)));
const atShow = (ids) => atShowSet([...PRT.shown, ...ids]);
const atIsolate = (ids) => atShowSet(ids, true);
const atShowAll = () => atShowSet(PRT.parts.filter(cadVisible).map((p) => p.id), true);
async function atZoom(ids) { if (ids.length) await act("design_cad_frame", { ids }); }

// ---------- the view bar: the one place for what the 3D view shows ----------
function vbDraw() {
  const el = document.getElementById("cad-viewbar");
  if (!el) return;
  if (!PRT.parts || !PRT.parts.length) { el.replaceChildren(); return; }
  const sel = PRT.selected, n = sel.length, rb = typeof RB !== "undefined" && RB.path === PRT.path;
  const b = (t, title, fn, dis, cls) => h("button", { class: "btn small" + (cls ? " " + cls : ""), title, disabled: !!dis, onclick: fn }, t);
  const seg = (opts, cur, fn, title) => h("span", { class: "seg", title }, ...opts.map(([v, t]) => h("button", { class: v === cur ? "on" : "", onclick: () => (v === cur ? null : fn(v)) }, t)));
  const sim = PRT.as === "sim";
  el.replaceChildren(
    h("span", { class: "vb-sel" + (n ? " on" : "") }, n ? `${n} selected` : "nothing selected", n ? h("button", { class: "st-x", title: "select nothing (Esc)", onclick: () => atSelect([]) }, "×") : null),
    h("span", { class: "vb-grp" },
      b("Isolate", "only the selected parts in the 3D view (I)", () => atIsolate(sel), !n || sim),
      b("Hide", "the selected parts out of the 3D view (H)", () => atHide(sel), !n || sim),
      b("Show all", "every listed part in the 3D view (Shift + H)", atShowAll, sim),
      b("Zoom to", "the camera on the selection, or on all shown (F)", () => atZoom(n ? sel : PRT.shown), (!n && !PRT.shown.length) || sim)),
    h("span", { class: "vb-grp" },
      h("label", { class: "at-chk", title: "the parts not selected drawn faint" }, h("input", { type: "checkbox", checked: !!PRT.seeThrough, onchange: async (ev) => { PRT.seeThrough = ev.target.checked; await act("design_cad_see_through", { on: PRT.seeThrough }); } }), "see-through"),
      rb ? seg([["kind", "by kind"], ["link", "by link"]], RB.tint ? "link" : "kind", (v) => { RB.tint = v === "link"; rbChanged(); rbTint(); vbDraw(); cadList(); }, "the parts' colours: by kind (part, motor, screw) or by robot link (the Robot tab's links)") : null,
      rb ? seg([["off", "no arrows"], ["open", "open joint"], ["all", "all joints"]], RB.jaxes || "open", (v) => { RB.jaxes = v; rbChanged(); rbAxes(); vbDraw(); }, "the robot joints' axes as arrows: the joint open in the Robot tab (while it is open), every joint, or none") : null),
    h("span", { class: "vb-grp" },
      h("label", { class: "at-chk", title: "the robots and the floor out of the 3D view while the parts are shown" }, h("input", { type: "checkbox", checked: PRT.isolate, onchange: async (ev) => { PRT.isolate = ev.target.checked; if (PRT.shown.length) await atShowSet(PRT.shown); } }), "hide the scene"),
      seg([["fea", "CAD parts"], ["sim", "simulator"]], sim ? "sim" : "fea", async (to) => {
        PRT.as = to; srcButton();
        const r = await act("design_cad_view", { path: PRT.path, mode: to });
        if (r.ok) viewSrcSync(r.view); else { PRT.as = to === "sim" ? "fea" : "sim"; srcButton(); }
      }, "the 3D view: the CAD parts, or the robot as its simulator runner has it (the parts kept for the way back)")));
}

// ---------- 1 · Parts: the switch (tree | axes), the filter, the list, the properties ----------
function atFilter() {
  const el = document.getElementById("at-filter");
  if (!el) return;
  const sw = h("span", { class: "seg at-switch" }, ...[["parts", `Parts ${PRT.parts.length}`], ["axes", `Axes${AX.list ? " " + AX.list.length : ""}`]].map(([v, t]) =>
    h("button", { class: TREE.view === v ? "on" : "", title: v === "parts" ? "the assembly tree" : "the assembly's axes: bores and shafts found on its meshes", onclick: () => { TREE.view = v; localStorage.setItem("ws.atview", v); TREE.scroll = 0; atFilter(); cadList(); axDraw3d(); } }, t)));
  if (TREE.view === "axes") {
    el.replaceChildren(sw,
      h("label", { class: "at-chk", title: "the smallest bore or shaft listed" }, "Ø ≥", h("input", { type: "number", min: "0", step: "1", value: AX.minD, style: "width:4em", onchange: (ev) => { AX.minD = Math.max(0, parseFloat(ev.target.value) || 0); axLoad(true); } }), "mm"),
      h("label", { class: "at-chk", title: "the axes of screws, nuts and pins too" }, h("input", { type: "checkbox", checked: AX.small, onchange: (ev) => { AX.small = ev.target.checked; axLoad(true); } }), "screws"),
      h("label", { class: "at-chk", title: "only the axes through the selected parts (select a motor or a link, in the tree or the 3D view)" }, h("input", { type: "checkbox", checked: AX.onSel, onchange: (ev) => { AX.onSel = ev.target.checked; cadList(); } }), "on the selection"),
      h("label", { class: "at-chk", title: "every listed axis as a line in the 3D view" }, h("input", { type: "checkbox", checked: AX.all, onchange: (ev) => { AX.all = ev.target.checked; axDraw3d(); cadList(); } }), "show all"));
    return;
  }
  const kinds = { part: "structural", motor: "motors", small: "screws, nuts" };
  const unmeshed = PRT.parts.filter((p) => !PRT.meshed.includes(p.id)).length;
  const running = PRT.scan && (PRT.scan.state === "running" || PRT.scan.state === "cancelling");
  el.replaceChildren(sw,
    h("input", { type: "search", class: "at-search", value: PRT.q, placeholder: "Search", oninput: (ev) => { PRT.q = ev.target.value; cadList(); } }),
    ...Object.entries(kinds).map(([k, t]) => h("button", { class: "at-chip" + (PRT.kinds[k] ? " on" : ""), title: `list the ${t} (Show all shows the listed ones)`, onclick: () => { PRT.kinds[k] = !PRT.kinds[k]; atFilter(); cadList(); } },
      `${t} ${PRT.parts.filter((p) => p.kind === k).length}`)),
    h("button", { class: "btn small", title: "open every assembly", onclick: () => { for (const k of atKeys(TREE.root)) TREE.open.add(k); cadList(); } }, "▾ all"),
    h("button", { class: "btn small", title: "close every assembly but the top one", onclick: () => { TREE.open = new Set([...TREE.root.kids.values()].map((c) => c.key)); cadList(); } }, "▸ all"),
    unmeshed ? h("button", { class: "btn small", disabled: running, title: "the parts without a mesh yet (a part that cannot be meshed is left out)", onclick: async () => { PRT.auto = "mesh"; const m = await act("design_cad_mesh", { path: PRT.path, all: true }); if (m.ok) { PRT.scan = m.scan; cadDraw(); cadPoll(true); } else PRT.auto = null; } }, `Mesh the other ${unmeshed}`) : null);
}
const atKeys = (n) => [...n.kids.values()].flatMap((c) => [c.key, ...atKeys(c)]);

function cadList() {   // the tree or the axes (kept scrolled where it was), and the properties
  const el = $("#ds-cad-list");
  if (!el) return;
  const root = atBuild();
  el.replaceChildren(...(TREE.view === "axes" ? axRows() : atRows(root)));
  el.scrollTop = TREE.scroll;
  el.onscroll = () => { TREE.scroll = el.scrollTop; };
  cadSel();
  vbDraw();
}

function atRows(root) {
  const q = !!PRT.q, out = [], flat = [];
  const visIds = new Set(PRT.parts.filter(cadVisible).map((p) => p.id));
  const shown = new Set(PRT.shown), sel = new Set(PRT.selected);
  const state = (ids, set) => { const n = ids.filter((i) => set.has(i)).length; return n === 0 ? "off" : n === ids.length ? "on" : "some"; };
  const eye = (ids) => {
    const s = state(ids.filter((i) => PRT.meshed.includes(i)), shown);
    return h("span", { class: `at-eye ${s}`, title: s === "off" ? "show" : "hide", onclick: (ev) => { ev.stopPropagation(); (s === "off" ? atShow : atHide)(ids); } }, s === "off" ? "◌" : s === "some" ? "◐" : "●");
  };
  const partRow = (p, depth) => {
    flat.push(p.id);
    const k = atLinkOf(p.id), meshed = PRT.meshed.includes(p.id), [ic, kt] = AT_KIND[p.kind] || AT_KIND.part;
    out.push(h("div", { class: `at-row part${sel.has(p.id) ? " sel" : ""}${meshed ? "" : " unmeshed"}`, style: `--d:${depth}`, "data-id": p.id,
      title: `${p.name} · ${kt} · ${p.vol_cm3.toFixed(2)} cm³ · ${p.ext_mm.map(Math.round).join(" × ")} mm${meshed ? "" : " · not meshed yet"}`,
      onclick: (ev) => atClickPart(ev, p.id), ondblclick: () => atZoom([p.id]), oncontextmenu: (ev) => atMenu(ev, [p.id], atLabel(p)) },
      h("span", { class: "at-caret" }), meshed ? eye([p.id]) : h("span", { class: "at-eye off", title: "not meshed yet" }, "·"),
      h("span", { class: `at-ic ${p.kind}` }, ic), h("span", { class: "at-name" }, atLabel(p)),
      k >= 0 ? h("span", { class: "at-link", style: `--c:${rbCss(k)}`, title: `in the robot's link ${RB.links[k].name}` }, RB.links[k].name) : null,
      h("span", { class: "at-meta" }, p.vol_cm3 >= 1 ? `${p.vol_cm3.toFixed(1)} cm³` : `${(p.vol_cm3 * 1000).toFixed(0)} mm³`)));
  };
  const walk = (n) => {
    for (const c of n.kids.values()) {
      const ids = c.all.filter((i) => visIds.has(i));
      if (!ids.length) continue;
      const open = q || TREE.open.has(c.key);
      const s = state(ids, sel);
      out.push(h("div", { class: `at-row asm ${s === "on" ? "sel" : s === "some" ? "half" : ""}`, style: `--d:${c.depth}`, "data-key": c.key,
        onclick: (ev) => atSelect(ids, ev.ctrlKey || ev.metaKey ? "toggle" : ev.shiftKey ? "add" : "set"), ondblclick: () => atZoom(ids), oncontextmenu: (ev) => atMenu(ev, ids, c.name) },
        h("span", { class: "at-caret", onclick: (ev) => { ev.stopPropagation(); if (TREE.open.has(c.key)) TREE.open.delete(c.key); else TREE.open.add(c.key); cadList(); } }, open ? "▾" : "▸"),
        eye(ids), h("span", { class: "at-ic asm" }, "▤"), h("span", { class: "at-name" }, c.name), h("span", { class: "at-meta" }, String(ids.length))));
      if (open) { walk(c); for (const id of c.parts) if (visIds.has(id)) partRow(atPart(id), c.depth + 1); }
    }
  };
  for (const id of root.parts) if (visIds.has(id)) partRow(atPart(id), 0);
  walk(root);
  TREE.flat = flat;
  return out;
}

function atClickPart(ev, id) {
  if (ev.shiftKey && TREE.last != null && TREE.flat.includes(TREE.last)) {
    const a = TREE.flat.indexOf(TREE.last), b = TREE.flat.indexOf(id);
    atSelect(TREE.flat.slice(Math.min(a, b), Math.max(a, b) + 1), ev.ctrlKey || ev.metaKey ? "add" : "set");
    return;
  }
  TREE.last = id;
  atSelect([id], ev.ctrlKey || ev.metaKey ? "toggle" : "set");
}

function atReveal(id) {   // a part chosen in the 3D view: its assemblies opened, its row scrolled to
  if (TREE.view !== "parts") return;
  const p = atPart(id); if (!p) return;
  const segs = (p.group || "").split("/").map((s) => s.trim()).filter(Boolean);
  segs.forEach((_, i) => TREE.open.add(segs.slice(0, i + 1).join(" / ")));
  cadList();
  const row = document.querySelector(`#ds-cad-list .at-row[data-id="${id}"]`);
  if (row) { row.scrollIntoView({ block: "nearest" }); TREE.scroll = $("#ds-cad-list").scrollTop; }
}

// ---------- the axis viewer ----------
const AX = { list: null, busy: false, minD: 4, small: false, onSel: false, all: false, shown: new Set(), active: [], err: "" };
async function axLoad(force) {
  if (AX.busy || (AX.list && !force) || !PRT.path || !PRT.meshed.length) return AX.list;
  AX.busy = true; AX.err = ""; if (TREE.view === "axes") cadList();
  const r = await act("design_cad_axes", { path: PRT.path, min_d_mm: AX.minD, small: AX.small });
  AX.busy = false;
  if (r.ok) { AX.list = r.axes.map((a, i) => ({ ...a, i })); AX.faces = r.faces; AX.active = AX.active.filter((i) => i < AX.list.length); AX.shown = new Set([...AX.shown].filter((i) => i < AX.list.length)); }
  else AX.err = r.error || "the axes could not be found";
  atFilter(); if (TREE.view === "axes") cadList();
  axDraw3d();
  if (typeof rbRender === "function" && typeof CC !== "undefined" && CC.tab === "robot") rbRender();
  return AX.list;
}
const axDirLabel = (a) => a.along || `(${a.axis.map((x) => x.toFixed(2)).join(", ")})`;
const axDiam = (a) => (a.diameters_mm.length > 1 ? `Ø ${a.diameters_mm[0]}–${a.diameters_mm[a.diameters_mm.length - 1]}` : `Ø ${a.diameters_mm[0]}`);
function axListed() {
  if (!AX.list) return [];
  const sel = new Set(PRT.selected);
  return AX.onSel && sel.size ? AX.list.filter((a) => a.parts.some((p) => sel.has(p))) : AX.list;
}
function axJoints(a) {   // the robot joints on this axis (same line: within 2 degrees and 1.5 mm)
  if (typeof RB === "undefined" || RB.path !== PRT.path) return [];
  const spec = rbResolve(), out = [];
  spec.links.forEach((o) => { if (o.joint && axOnLine(a, o.joint.axis, o.joint.origin_mm)) out.push(o.joint.name); });
  return out;
}
function axOnLine(a, axis, origin) {
  const n = Math.hypot(...axis); if (!n) return false;
  const u = axis.map((x) => x / n), dot = Math.abs(u[0] * a.axis[0] + u[1] * a.axis[1] + u[2] * a.axis[2]);
  if (dot < Math.cos((2 * Math.PI) / 180)) return false;
  const d = origin.map((x, i) => x - a.origin_mm[i]), t = d[0] * a.axis[0] + d[1] * a.axis[1] + d[2] * a.axis[2];
  return Math.hypot(...d.map((x, i) => x - t * a.axis[i])) < 1.5;
}
function axRows() {
  if (!PRT.meshed.length) return [h("div", { class: "hint at-pad" }, "Mesh the parts first: the axes are found on their meshes.")];
  if (!AX.list) { axLoad(); return [h("div", { class: "hint at-pad" }, AX.err || "finding the bores and shafts… (a few seconds the first time, kept after)")]; }
  if (AX.busy) return [h("div", { class: "hint at-pad" }, "finding the bores and shafts…")];
  const list = axListed(), act_ = new Set(AX.active);
  if (!list.length) return [h("div", { class: "hint at-pad" }, AX.onSel ? "no axis through the selected parts: select others, or untick on the selection" : "no axis found at this diameter")];
  const links = typeof RB !== "undefined" && RB.path === PRT.path ? RB.links.map((L, k) => [L, k]).filter(([L]) => L.joint && L.parent) : [];
  return list.map((a) => {
    const js = axJoints(a), on = AX.all || AX.shown.has(a.i);
    const names = a.parts.slice(0, 3).map((id) => { const p = atPart(id); return p ? atLabel(p) : id; }).join(", ") + (a.parts.length > 3 ? ` +${a.parts.length - 3}` : "");
    return h("div", { class: "at-row ax" + (act_.has(a.i) ? " sel" : ""), title: `${axDiam(a)} mm · along ${axDirLabel(a)} · through (${a.origin_mm.join(", ")}) mm · ${a.length_mm} mm long · ${a.faces.length} faces on ${a.parts.length} parts`,
      onclick: (ev) => axClick(ev, a.i), ondblclick: () => atZoom(a.parts), oncontextmenu: (ev) => axMenu(ev, a, links) },
      h("span", { class: `at-eye ${on ? "on" : "off"}`, title: on ? "hide its line" : "show its line in the 3D view", onclick: (ev) => { ev.stopPropagation(); if (AX.shown.has(a.i)) AX.shown.delete(a.i); else AX.shown.add(a.i); axDraw3d(); cadList(); } }, on ? "●" : "◌"),
      h("span", { class: "at-ic ax" }, "⌀"),
      h("span", { class: "ax-d" }, axDiam(a)), h("span", { class: "ax-dir" }, axDirLabel(a)),
      h("span", { class: "at-name hint" }, names),
      ...js.map((j) => h("span", { class: "at-link", style: "--c:rgb(235,90,30)", title: `the robot's joint ${j} is on this axis` }, j)),
      h("span", { class: "at-meta" }, `${a.parts.length} parts`));
  });
}
function axClick(ev, i) {   // a click: this axis (Ctrl: one more, to measure between two); its parts selected
  AX.active = ev.ctrlKey || ev.metaKey ? (AX.active.includes(i) ? AX.active.filter((x) => x !== i) : [...AX.active, i].slice(-2)) : [i];
  axDraw3d();
  const parts = [...new Set(AX.active.flatMap((k) => AX.list[k].parts))];
  if (parts.length && !AX.onSel) atSelect(parts); else cadList();
}
let axSig = "";
function axDraw3d() {   // the axis viewer's lines: the shown ones and the active ones (while the Parts tab shows the axes)
  const on = AX.list && typeof CC !== "undefined" && CC.tab === "parts" && TREE.view === "axes";
  const idx = on ? [...new Set([...(AX.all ? axListed().map((a) => a.i) : AX.shown), ...AX.active])] : [];
  const items = idx.filter((i) => AX.list[i]).map((i) => { const a = AX.list[i]; return { axis: a.axis, origin_mm: a.origin_mm, length_mm: a.length_mm, active: AX.active.includes(i), label: AX.active.includes(i) ? `${axDiam(a)} ${axDirLabel(a)}` : "" }; });
  const sig = JSON.stringify(items);
  if (sig !== axSig) { axSig = sig; act("design_cad_axes_show", { axes: items }); }
}
function axMeasure(a, b) {   // the angle between two axes and their closest distance (mm)
  const dot = Math.min(1, Math.abs(a.axis.reduce((s, x, i) => s + x * b.axis[i], 0)));
  const ang = (Math.acos(dot) * 180) / Math.PI;
  const w = a.origin_mm.map((x, i) => b.origin_mm[i] - x);
  const c = [a.axis[1] * b.axis[2] - a.axis[2] * b.axis[1], a.axis[2] * b.axis[0] - a.axis[0] * b.axis[2], a.axis[0] * b.axis[1] - a.axis[1] * b.axis[0]];
  const cn = Math.hypot(...c);
  let dist;
  if (cn < 1e-6) { const t = w.reduce((s, x, i) => s + x * a.axis[i], 0); dist = Math.hypot(...w.map((x, i) => x - t * a.axis[i])); }
  else dist = Math.abs(w.reduce((s, x, i) => s + x * c[i], 0)) / cn;
  return { ang, dist, along: Math.abs(w.reduce((s, x, i) => s + x * a.axis[i], 0)) };
}
function axUse(a, k) {   // this axis for the robot's joint of link k: its direction and its point
  const J = RB.links[k].joint;
  J.axisMode = "custom"; J.axis = a.axis.map((x) => +x.toFixed(6)); J.typed = !a.along; J.originMode = "custom"; J.origin = a.origin_mm.map((x) => +x.toFixed(2)); J.flip = false;
  rbChanged(); rbRender();
  toast("ok", `${J.name}: ${axDiam(a)} mm along ${axDirLabel(a)} through (${a.origin_mm.join(", ")}) mm (⇄ Flip in the Robot tab turns it round)`);
}
function axMenu(ev, a, links) {
  ev.preventDefault(); atMenuClose();
  const item = (t, fn) => h("button", { class: "at-mi", onclick: () => { atMenuClose(); fn(); } }, t);
  atMenuOpen(ev, h("div", {},
    h("div", { class: "at-mt" }, `${axDiam(a)} mm along ${axDirLabel(a)}`),
    item("Select its parts", () => atSelect(a.parts)), item("Isolate its parts", () => atIsolate(a.parts)), item("Zoom to", () => atZoom(a.parts)),
    links.length ? h("div", { class: "at-mt" }, "Use for the robot's joint") : h("div", { class: "at-mt" }, "(the Robot tab's joints: none yet)"),
    ...links.map(([L, k]) => item(`→ ${L.joint.name} (${L.name})`, () => axUse(a, k)))));
}

// ---------- the right click menu ----------
function atMenuClose() { const m = document.getElementById("at-menu"); if (m) m.remove(); }
function atMenuOpen(ev, body) {
  const m = h("div", { id: "at-menu", class: "at-menu", style: `left:${ev.clientX}px;top:${ev.clientY}px` }, body);
  document.body.append(m);
  const r = m.getBoundingClientRect();   // (kept inside the window)
  if (r.bottom > innerHeight) m.style.top = `${Math.max(4, innerHeight - r.height - 4)}px`;
  if (r.right > innerWidth) m.style.left = `${Math.max(4, innerWidth - r.width - 4)}px`;
}
function atMenu(ev, ids, title) {
  ev.preventDefault();
  atMenuClose();
  if (!ids.every((i) => PRT.selected.includes(i))) atSelect(ids);
  const item = (t, fn, dis, key) => h("button", { class: "at-mi", disabled: !!dis, onclick: () => { atMenuClose(); fn(); } }, t, key ? h("span", { class: "at-key" }, key) : null);
  const links = typeof RB !== "undefined" && RB.path === PRT.path ? RB.links : [];
  const inLinks = ids.some((i) => atLinkOf(i) >= 0);
  atMenuOpen(ev, h("div", {},
    h("div", { class: "at-mt" }, `${title}${ids.length > 1 ? ` (${ids.length} parts)` : ""}`),
    item("Isolate", () => atIsolate(ids), false, "I"), item("Hide", () => atHide(ids), false, "H"), item("Show", () => atShow(ids)), item("Zoom to", () => atZoom(ids), false, "F"),
    item("Select only these", () => atSelect(ids)),
    item("Their axes", () => { TREE.view = "axes"; AX.onSel = true; localStorage.setItem("ws.atview", "axes"); atFilter(); cadList(); axDraw3d(); }),
    links.length ? h("div", { class: "at-mt" }, "Add to the robot's link") : null,
    ...links.map((L, k) => item(`→ ${L.name}`, () => { rbTake(k, ids); cadList(); })),
    links.length ? item("Take out of its link", () => { rbDrop(ids); cadList(); }, !inLinks) : null));
}
document.addEventListener("click", (ev) => { if (!ev.target.closest("#at-menu")) atMenuClose(); });

// ---------- the keyboard (the Design tab, not while typing) ----------
document.addEventListener("keydown", (ev) => {
  if (ev.key === "Escape") atMenuClose();
  if (typeof S === "undefined" || S.tab !== "design" || !PRT.parts || !PRT.parts.length) return;
  const t = ev.target, typing = t && (t.isContentEditable || /^(INPUT|SELECT|TEXTAREA)$/.test(t.tagName));
  if (typing || ev.altKey) return;
  const sel = PRT.selected, k = ev.key.toLowerCase();
  if (k === "escape") {
    if (PRT.mode && PRT.mode.startsWith("jax")) { act("design_cad_pick", { mode: null }).then((r) => { if (r.ok) { PRT.mode = r.view.mode; if (typeof rbRender === "function") rbRender(); } }); return; }
    if (sel.length) atSelect([]);
    return;
  }
  if (ev.ctrlKey || ev.metaKey) {
    if (k === "a" && t && t.closest && t.closest("#ds-cad-list")) { ev.preventDefault(); atSelect(PRT.parts.filter(cadVisible).map((p) => p.id)); }
    return;
  }
  if (k === "h" && ev.shiftKey) { ev.preventDefault(); atShowAll(); }
  else if (k === "h" && sel.length) { ev.preventDefault(); atHide(sel); }
  else if (k === "i" && sel.length) { ev.preventDefault(); atIsolate(sel); }
  else if (k === "f") { ev.preventDefault(); atZoom(sel.length ? sel : PRT.shown); }
});

// ---------- the properties, under the list ----------
function cadSel() {
  const el = $("#ds-cad-sel");
  if (!el) return;
  const kv = (k, v) => h("tr", {}, h("th", {}, k), h("td", {}, v));
  if (TREE.view === "axes" && AX.list && AX.active.length) {   // the active axis, or the measure between two
    const A = AX.active.map((i) => AX.list[i]).filter(Boolean);
    if (A.length === 2) {
      const m = axMeasure(A[0], A[1]);
      el.replaceChildren(h("table", { class: "at-props" }, kv("Measure", h("b", {}, "between the two axes")),
        kv("Angle", `${m.ang.toFixed(2)}°${m.ang < 0.5 ? " (parallel)" : Math.abs(m.ang - 90) < 0.5 ? " (square)" : ""}`),
        kv("Distance", `${m.dist.toFixed(2)} mm${m.ang < 0.5 ? " between the lines" : " (closest)"}`), m.ang < 0.5 ? null : kv("Along the first", `${m.along.toFixed(2)} mm from its point to the second's`)));
      return;
    }
    const a = A[0], js = axJoints(a);
    el.replaceChildren(h("table", { class: "at-props" },
      kv("Axis", h("b", {}, `${axDiam(a)} mm, along ${axDirLabel(a)}`)), kv("Direction", `(${a.axis.join(", ")})`), kv("Through", `(${a.origin_mm.join(", ")}) mm (the middle of its faces)`),
      kv("Length", `${a.length_mm} mm of bores and shafts`), kv("Diameters", a.diameters_mm.join(", ") + " mm"),
      kv("Parts", a.parts.map((id) => { const p = atPart(id); return p ? atLabel(p) : id; }).join(", ")), kv("Faces", String(a.faces.length)),
      js.length ? kv("Robot joint", js.join(", ")) : null));
    return;
  }
  if (TREE.view === "axes" && AX.list) { el.replaceChildren(h("div", { class: "hint" }, `${axListed().length} axes${AX.faces ? ` from ${AX.faces} cylinder faces` : ""} · click one (Ctrl + click a second to measure between them), right click to use it for a robot joint`)); return; }
  const sel = PRT.selected.map(atPart).filter(Boolean);
  const al = PRT.mats["aluminium 6061-T6"], g = (v) => (al ? `${(v * al.rho / 1000).toFixed(v * al.rho > 10000 ? 0 : 1)} g in aluminium` : "");
  if (!sel.length) { el.replaceChildren(h("div", { class: "hint" }, `${PRT.parts.length} parts · ${PRT.shown.length} shown · nothing selected: click a row or a part in the 3D view`)); return; }
  if (sel.length === 1) {
    const p = sel[0], k = atLinkOf(p.id), bb = p.bbox_mm;
    el.replaceChildren(h("table", { class: "at-props" },
      kv("Part", h("b", {}, atLabel(p))), kv("Assembly", p.group || "(top)"), kv("Type", (AT_KIND[p.kind] || AT_KIND.part)[1]),
      kv("Volume", `${p.vol_cm3.toFixed(2)} cm³ · ${g(p.vol_cm3)}`), kv("Size", `${p.ext_mm.map((x) => x.toFixed(1)).join(" × ")} mm`),
      kv("Box", `(${bb.slice(0, 3).map((x) => x.toFixed(0)).join(", ")}) → (${bb.slice(3).map((x) => x.toFixed(0)).join(", ")}) mm`),
      kv("Mesh", PRT.meshed.includes(p.id) ? `${p.tris || "–"} triangles, ${p.faces || "–"} faces` : "not meshed yet"),
      k >= 0 ? kv("Robot link", RB.links[k].name) : null));
    return;
  }
  const vol = sel.reduce((a, p) => a + p.vol_cm3, 0), by = {};
  for (const p of sel) { const s = (p.group || "").split("/").map((x) => x.trim()).filter(Boolean); const k = s[1] || s[0] || "(top)"; by[k] = (by[k] || 0) + 1; }
  const kinds = {}; for (const p of sel) kinds[p.kind] = (kinds[p.kind] || 0) + 1;
  el.replaceChildren(h("table", { class: "at-props" },
    kv("Selected", h("b", {}, `${sel.length} parts`)), kv("Volume", `${vol.toFixed(1)} cm³ · ${g(vol)}`),
    kv("Types", Object.entries(kinds).map(([k, n]) => `${n} ${(AT_KIND[k] || AT_KIND.part)[1]}`).join(" · ")),
    kv("In", Object.entries(by).map(([k, n]) => `${k} (${n})`).join(" · "))));
}
