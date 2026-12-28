// The Design tab's CAD model card, all in the studio's one 3D view: the project's CAD model (cad.file in its project.yaml, and the
// robot it becomes: a placeholder URDF until the URDF made from the CAD is saved over it), and its tabs: 1 · Parts (design.js,
// study.js), 2 · Explode (here), 3 · Robot (links, joints, masses; create, validate, save; the simulator: robot_builder.js),
// 4 · BOM check (bom.js).
const CAD_TABS = ["parts", "explode", "robot", "bom"];
const CC = { tab: localStorage.getItem("ws.cadtab") || "parts", ex: { amount: 0, parts: 0, by: "subs" }, own: {}, dir: "+z", mm: 50,
  custom: [0, 0, 1], gif: { frames: 24, width: 640, height: 480, job: null }, busy: false };
if (!CAD_TABS.includes(CC.tab)) CC.tab = "parts";

const ccProject = () => (st() && st().project) || {};
const ccCadFile = () => (ccProject().cad || {}).file || "";
const ccIsCadFile = (p) => /\.(step|stp|stl)$/i.test(p || "");

function cadCardOpen() {
  for (const b of document.querySelectorAll("#cad-tabs .cad-tab")) b.onclick = () => cadTab(b.dataset.cadtab);
  cadModeDraw();
  cadTab(CC.tab);
}
function cadTab(t) {
  CC.tab = CAD_TABS.includes(t) ? t : "parts"; localStorage.setItem("ws.cadtab", CC.tab);
  for (const b of document.querySelectorAll("#cad-tabs .cad-tab")) { b.classList.toggle("active", b.dataset.cadtab === CC.tab); b.setAttribute("aria-selected", b.dataset.cadtab === CC.tab); }
  for (const p of document.querySelectorAll(".cad-panel")) p.hidden = p.dataset.cadpanel !== CC.tab;
  if (CC.tab === "explode") cadExplodeOpen();
  if (CC.tab === "robot" && typeof rbOpen === "function") { rbOpen(); rbRender(); }
  if (CC.tab === "bom" && typeof bomDraw === "function") bomDraw();
  if (typeof rbAxes === "function") rbAxes();   // (the open joint's arrow only while the Robot tab is open)
  if (typeof axDraw3d === "function") axDraw3d();   // (the axis viewer's lines only while the Parts tab shows them)
}
async function cadFileChanged() {   // the header's CAD file changed: the BOM tab follows; the explosion starts as built
  if (typeof BOMC !== "undefined") {
    BOMC.step = PRT.path;
    if (/\.(step|stp)$/i.test(PRT.path)) await bomCandidates();
    bomDraw();
  }
  CC.ex.amount = CC.ex.parts = 0; CC.ownPath = null;
  cadModeDraw();
  if (CC.tab === "explode") cadExplodeOpen();
}

// ---------- the project's CAD model: cad.file, and its robot (a placeholder until the URDF from the CAD is saved) ----------
function cadModeDraw() {
  const box = $("#cad-head-mode"); if (!box) return;
  const p = ccProject(), file = ccCadFile(), mine = file && file === PRT.path;
  const setIt = async () => {
    const name = (PRT.path.split("/").pop() || "robot").replace(/\.[^.]+$/, "").replace(/[^\w-]/g, "_").toLowerCase().slice(0, 40);
    CC.busy = true; cadModeDraw();
    const r = await act("workspace_cad_setup", { file: PRT.path, name });
    CC.busy = false; cadModeDraw();
    if (r.ok) toast("ok", "the project's CAD model: its robot is a placeholder URDF until 3 · Robot saves the one made from the CAD");
  };
  box.replaceChildren(
    mine ? h("span", { class: "pill good", title: file }, "the project's CAD model") : null,
    !mine && ccIsCadFile(PRT.path) ? h("button", { class: "btn small", disabled: !p.file || CC.busy, title: "cad.file in project.yaml, and a robot for it (a placeholder URDF, no simulator bound) in its robots:", onclick: setIt },
      CC.busy ? "setting it…" : file ? "Make this the project's CAD model" : "Use as the project's CAD model") : null,
    h("span", { class: "hint", title: file }, file ? (mine ? "" : `the project's: ${file.split("/").pop()}`) : "the project has no CAD model yet"));
}

// ---------- 2 · Explode: the parts pulled apart in the 3D view ----------
const ccLinks = () => (typeof RB === "undefined" ? [] : RB.links.map((L, k) => {
  const o = { name: L.name, parts: L.parts, parent: L.parent || null };
  if (L.parent && L.joint && typeof rbResolve === "function") { const j = rbResolve().links[k].joint; if (j) { o.axis = j.axis; o.origin_mm = j.origin_mm; } }
  return o;
}));
let ccExT = null;
function cadExplode() {
  clearTimeout(ccExT);
  ccExT = setTimeout(async () => {
    const r = await act("design_cad_explode", { path: PRT.path, amount: CC.ex.amount, parts: CC.ex.parts, by: CC.ex.by, links: ccLinks() });
    if (!r.ok) { CC.ex.amount = CC.ex.parts = 0; cadExplodeDraw(); }
  }, 80);
}
async function cadExplodeOpen() {
  if (PRT.path && CC.ownPath !== PRT.path && PRT.parts.length) {
    const r = await act("design_cad_explode_dirs", { path: PRT.path });
    CC.own = r.ok ? r.own : {}; CC.ownPath = PRT.path;
  }
  cadExplodeDraw();
}
const CC_DIRS = { "+x": [1, 0, 0], "-x": [-1, 0, 0], "+y": [0, 1, 0], "-y": [0, -1, 0], "+z": [0, 0, 1], "-z": [0, 0, -1] };
async function cadOwnSet(ids, dir, mm) {   // ids: the parts; dir null: back to out from their group's middle
  const own = { ...CC.own };
  for (const id of ids) { if (dir) own[id] = { dir, mm }; else delete own[id]; }
  const r = await act("design_cad_explode_dirs", { path: PRT.path, own });
  if (r.ok) { CC.own = r.own; cadExplodeDraw(); if (CC.ex.amount || CC.ex.parts) cadExplode(); }
}
async function cadGif() {
  const r = await act("design_cad_gif", { path: PRT.path, amount: CC.ex.amount, parts: CC.ex.parts, by: CC.ex.by, links: ccLinks(), frames: CC.gif.frames, width: CC.gif.width, height: CC.gif.height });
  if (!r.ok) return;
  CC.gif.job = r.gjob; cadExplodeDraw();
  for (;;) {
    await new Promise((ok) => setTimeout(ok, 800));
    const x = await act("design_cad_gif_status");
    if (!x.ok) break;
    CC.gif.job = x.gjob; cadExplodeDraw();
    if (x.gjob.state !== "running") { if (x.gjob.state === "failed") toast("error", x.gjob.error); break; }
  }
}
function cadExplodeDraw() {
  const box = $("#cad-explode"); if (!box) return;
  if (!PRT.parts.length) { box.replaceChildren(h("div", { class: "hint" }, "Load the parts first (1 · Parts: Load all parts).")); return; }
  if (!PRT.shown.length) {
    box.replaceChildren(h("div", { class: "hint" }, "No part is in the 3D view."),
      h("button", { class: "btn small primary", onclick: async () => { await cadShow(PRT.parts.filter((p) => PRT.meshed.includes(p.id)).map((p) => p.id), true); cadExplodeDraw(); } }, "Show all parts"));
    return;
  }
  const haveLinks = typeof RB !== "undefined" && RB.links.some((L) => L.parts.length);
  if (CC.ex.by === "links" && !haveLinks) CC.ex.by = "subs";
  const slider = (key, label, title) => {
    const val = h("span", { class: "mono", style: "width:3.4em;text-align:right" }, `${CC.ex[key].toFixed(2)}×`);
    const rng = h("input", { type: "range", min: 0, max: 2, step: 0.02, value: CC.ex[key], style: "flex:1",
      oninput: () => { CC.ex[key] = +rng.value; val.textContent = `${CC.ex[key].toFixed(2)}×`; cadExplode(); },
      onchange: () => cadExplodeDraw() });   // (released: the buttons that depend on it, the GIF's, follow)
    return h("div", { class: "ds-row", style: "align-items:center", title }, h("span", { class: "k", style: "width:9em" }, label), rng, val);
  };
  const sel = PRT.selected.filter((i) => PRT.meshed.includes(i)), nOwn = Object.keys(CC.own).length;
  const selOwn = sel.filter((i) => CC.own[i]);
  const dirNow = () => (CC.dir === "custom" ? CC.custom.map(Number) : CC_DIRS[CC.dir]);
  const gj = CC.gif.job;
  box.replaceChildren(
    h("div", { class: "hint" }, "The parts pulled apart in the 3D view at two levels: the groups from each other, then each part from its group. Picking a joint's faces (3 · Robot) puts them back as built."),
    h("div", { class: "ds-row" }, h("span", { class: "k", style: "width:9em" }, "groups"),
      h("span", { class: "seg" },
        h("button", { class: CC.ex.by === "subs" ? "on" : "", onclick: () => { CC.ex.by = "subs"; cadExplodeDraw(); cadExplode(); } }, "sub-assemblies"),
        h("button", { class: CC.ex.by === "links" ? "on" : "", disabled: !haveLinks, title: haveLinks ? "each link out from its parent, along its joint's axis (out of its bearing) when the joint has one" : "make links in 3 · Robot first",
          onclick: () => { CC.ex.by = "links"; cadExplodeDraw(); cadExplode(); } }, "robot links (along joints)"))),
    slider("amount", CC.ex.by === "links" ? "links apart" : "sub-assemblies apart", "the groups out from the assembly's middle (links: from their parents)"),
    slider("parts", "parts apart", "each part out from its group's middle (a part with a direction of its own: along it)"),
    h("div", { class: "ds-row" }, h("button", { class: "btn small", onclick: () => { CC.ex.amount = CC.ex.parts = 0; cadExplodeDraw(); cadExplode(); } }, "As built")),
    // a direction of their own for the chosen parts
    h("div", { class: "rbl-step" }, h("b", {}, "A part's own direction"),
      h("span", { class: "hint" }, sel.length ? `${sel.length} chosen in the 3D view` : "choose parts in the 3D view (a click, Shift + drag)")),
    h("div", { class: "ds-row" },
      h("span", { class: "seg" }, ...[...Object.keys(CC_DIRS), "custom"].map((d) => h("button", { class: CC.dir === d ? "on" : "", onclick: () => { CC.dir = d; cadExplodeDraw(); } }, d))),
      CC.dir === "custom" ? h("span", {}, ...[0, 1, 2].map((i) => h("input", { type: "number", step: "any", value: CC.custom[i], style: "width:4.2em", title: "xyz"[i], oninput: (ev) => { CC.custom[i] = parseFloat(ev.target.value) || 0; } }))) : null),
    h("div", { class: "ds-row", style: "align-items:center" },
      dsField("distance mm", h("input", { type: "number", min: 0, step: 5, value: CC.mm, style: "width:6em", oninput: (ev) => { CC.mm = Math.max(0, parseFloat(ev.target.value) || 0); } }), "at amount 1"),
      h("button", { class: "btn small primary", disabled: !sel.length, onclick: () => cadOwnSet(sel, dirNow(), CC.mm) }, `Set for the ${sel.length} chosen`),
      h("button", { class: "btn small", disabled: !selOwn.length, onclick: () => cadOwnSet(selOwn, null) }, "Clear theirs"),
      h("button", { class: "btn small", disabled: !nOwn, onclick: () => { if (confirm(`Clear the directions of all ${nOwn} parts?`)) cadOwnSet(Object.keys(CC.own).map(Number), null); } }, "Clear all"),
      h("span", { class: "hint" }, nOwn ? `${nOwn} parts have their own direction` : "")),
    // the GIF
    h("div", { class: "rbl-step" }, h("b", {}, "Animated GIF"), h("span", { class: "hint" }, "as built to the explosion above and back, from the 3D view's camera as it is")),
    h("div", { class: "ds-row", style: "align-items:center" },
      dsField("frames", h("input", { type: "number", min: 4, max: 80, value: CC.gif.frames, style: "width:4.5em", oninput: (ev) => { CC.gif.frames = +ev.target.value || 24; } })),
      dsField("size px", h("span", {}, h("input", { type: "number", min: 160, max: 1600, value: CC.gif.width, style: "width:5em", oninput: (ev) => { CC.gif.width = +ev.target.value || 640; } }), " × ",
        h("input", { type: "number", min: 120, max: 1200, value: CC.gif.height, style: "width:5em", oninput: (ev) => { CC.gif.height = +ev.target.value || 480; } }))),
      h("button", { class: "btn small primary", disabled: (gj && gj.state === "running") || !(CC.ex.amount || CC.ex.parts), title: CC.ex.amount || CC.ex.parts ? "" : "set the explosion first", onclick: cadGif },
        gj && gj.state === "running" ? `rendering ${gj.frame}/${gj.frames}…` : "Export GIF"),
      gj && gj.state === "done" && gj.result ? h("a", { class: "btn small", href: gj.result.url + "?t=" + Math.round(gj.t1), download: gj.result.name }, `Download (${gj.result.mb} MB)`) : null),
    gj && gj.state === "done" && gj.result ? h("img", { src: gj.result.url + "?t=" + Math.round(gj.t1), style: "max-width:100%;border:1px solid var(--line,#ddd);border-radius:6px", alt: "the explosion" }) : null);
}
