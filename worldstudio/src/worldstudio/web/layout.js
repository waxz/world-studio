// World Studio: the Layout tab (worldstudio/layout.py), drawn and driven the way CAD is (AutoCAD's habits):
//   - the command bar: the tool, its prompt, a command line (x,y · @dx,dy · length<angle · a length towards the
//     pointer · a radius), Done, Undo (U), Close (C), Cancel (Esc)
//   - the status bar: SNAP (F3), GRID (F9), ORTHO (F8), POLAR (F10), TRACK (F11), the object snaps
//   - the plan editor (plan.js): the 2D view where the pointer snaps and the tool previews, live; typing a number
//     goes to the command line (a length: towards the pointer)
//   - keys in the panel and in the 3D view: L R C A T X E M P start a tool, Enter or Space ends (no tool: the last
//     one again), Esc drops the piece then the tool, U, C, F3 F8 F9 F10 F11; Ctrl+Z, Ctrl+Shift+Z, Delete, Ctrl+D
//   - drawings: imported, then cropped and placed in a dialog (the whole drawing, a rectangle dragged), or placed by
//     a click in the 3D view
"use strict";

const LY_OSNAPS = ["endpoint", "midpoint", "center", "intersection", "nearest"];
const LY_KEYS = { l: "line", r: "rect", c: "circle", a: "arc", t: "trim", x: "extend", e: "erase", m: "point", p: "place" };
const LY = { wired: null, robots: null, robot: null };   // robots: the ones that can be added; robot: the one chosen (else the part in #ly-asset)
const lyState = () => st() && st().layout;
const lyTool = () => curTool();
const lyPost = (name, body) => fetch("/api/" + name, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) })
  .then((r) => r.json()).catch(() => null);   // the pointer's traffic: no toasts

function renderLayout() {
  const L = lyState(), s = st();
  if (!L) return;
  const lib = s.world.library || [], sel = $("#ly-asset");
  if (lib.length && !lib.some((x) => x.name === sel.value)) sel.value = lib[0].name;
  if (LY.robots === null && S.tab === "layout" && s.studio && s.project.file) {
    LY.robots = [];
    act("workspace_robots").then((r) => { if (r.ok) { LY.robots = r.robots; renderLayout(); } });
  }
  const bots = LY.robots || [];
  const grid = $("#ly-assets"), asig = lib.map((x) => x.name).join() + "|" + bots.map((x) => x.config + x.ok).join();
  if (grid.dataset.sig !== asig) {
    grid.dataset.sig = asig;
    const cats = [...new Set(lib.map((x) => x.category))];
    const title = (x) => bots.some((o) => o !== x && o.name === x.name) ? x.file.split("/").pop().replace(/\.yaml$/, "") : x.name;
    grid.replaceChildren(...(bots.length ? [h("div", { class: "ag-cat" }, h("span", { class: "cat-dot cat-robot" }), "robot"),
      ...bots.map((x) => h("button", { class: "ag-tile", "data-robot": x.config, disabled: !x.ok, title: x.ok ? `${x.name}: ${x.joints} joints, from ${x.file}` : x.help,
        onclick: () => { LY.robot = x; lyAssetChosen(); lyStartKey("place"); } }, partIcon("robot", "", "robot"), h("span", {}, title(x).replace(/_/g, " "))))] : []), ...cats.flatMap((c) => [h("div", { class: "ag-cat" }, h("span", { class: `cat-dot cat-${c}` }), c),
      ...lib.filter((x) => x.category === c).map((x) => h("button", { class: "ag-tile", "data-asset": x.name, title: `${x.name}: ${x.description}`,
        onclick: () => { LY.robot = null; sel.value = x.name; lyAssetChosen(); lyStartKey("place"); } }, partIcon(x.name, x.kind, x.category), h("span", {}, x.name.replace(/_/g, " "))))]));
  }
  lyThingCard();
  lyAssetChosen();
  renderLayoutTool();
  const flag = { on: L.on, grid: L.snaps.includes("grid"), ortho: L.ortho, polar: L.snaps.includes("polar"), align: L.snaps.includes("align") };
  for (const b of $$("#ly-status button")) b.classList.toggle("on", !!flag[b.dataset.s]);
  $("#ly-snaps").replaceChildren(...LY_OSNAPS.map((k) => h("span", { class: "chip" + (L.snaps.includes(k) ? " active" : "") + (L.on ? "" : " off"), title: `snap to ${k}s`,
    onclick: () => lySnaps({ snaps: L.snaps.includes(k) ? L.snaps.filter((x) => x !== k) : [...L.snaps, k] }) }, k)));
  if (document.activeElement !== $("#ly-grid")) $("#ly-grid").value = L.grid;
  const gc = $("#ly-grid-chips");
  if (!gc.children.length) gc.replaceChildren(...[0.01, 0.05, 0.1, 0.5, 1].map((v) => h("span", { class: "chip", "data-g": v, onclick: () => lySnaps({ grid: v }) }, String(v))));
  for (const c of gc.children) c.classList.toggle("active", Math.abs(+c.dataset.g - L.grid) < 1e-9);
  const sig = JSON.stringify(L.drawings);
  if ($("#ly-drawings").dataset.sig !== sig) {
    $("#ly-drawings").dataset.sig = sig;
    $("#ly-drawings").replaceChildren(...(L.drawings.length ? L.drawings.map(lyDrawingCard) : [h("div", { class: "empty" }, "No drawing: Import DXF / DWG… above.")]));
  }
  $("#btn-undo").disabled = !s.undo && !SK.undo.length;
  $("#btn-redo").disabled = !s.redo && !SK.redo.length;
  lyWireViewer();
  renderSketches();
  if (S.tab === "layout") planSync();
}
function lyThingCard() {   // what is chosen in the plan (a robot, equipment, an object): where it stands and its numbers
  const s = st(), box = $("#ly-thing"), sel = s.selection, k = sel && sel.kind;
  const x = k === "robot" ? robotCard(sel.name) : k === "asset" ? s.world.assets.find((v) => v.name === sel.name) : k === "object" ? s.world.objects.find((v) => v.name === sel.name) : null;
  box.classList.toggle("hidden", !x);
  if (!x) { box.dataset.sig = ""; return; }
  const sig = JSON.stringify([k, x.name, x.base_pos || x, x.moved, s.mode, k !== "robot" && s.project.dirty]);
  if (box.dataset.sig === sig) return;
  box.dataset.sig = sig;
  box.replaceChildren(h("div", { class: "card-title" }, x.name, h("span", { class: "hint" }, s.mode === "edit" ? "drag it in the plan, or type its numbers" : "Play: choose Edit to drag it, or type its numbers")),
    k === "robot" ? baseEditor(x) : k === "asset" ? assetEditor(x) : objectEditor(x),
    k !== "robot" && s.project.dirty && s.studio ? h("div", { class: "hint warn-text" }, "a running simulation has the world as last saved, until its nodes start again ", saveRestart()) : null);
}
function lyAssetChosen() {   // the chosen part: its tile lit, its words
  const cur = (st().world.library || []).find((x) => x.name === $("#ly-asset").value);
  const bot = LY.robot;
  $("#ly-asset-desc").textContent = bot ? `${bot.name} · ${bot.joints} joints · ${bot.file}` : cur ? `${cur.name} · ${cur.description}` : "";
  for (const b of $$("#ly-assets .ag-tile")) b.classList.toggle("on", bot ? b.dataset.robot === bot.config : !!cur && b.dataset.asset === cur.name);
  $("#ly-along").disabled = !!bot;
}
function renderLayoutTool() {   // the command bar: the browser's tool (a sketch's) or the server's (placing)
  const t = curTool();
  $("#ly-toolbar").classList.toggle("hidden", !t);
  if (t) {
    const name = t.mode === "robot" ? `ADD ROBOT ${LY.robot ? LY.robot.name : ""}` : t.mode === "place" || t.mode === "along" ? `${t.mode === "along" ? "ALONG" : "PLACE"} ${t.asset}` : t.mode === "point" ? "MEASURE" : t.mode === "angle" ? "MEASURE ANGLE" : t.mode === "length" ? "MEASURE LENGTH"
      : t.mode === "drawing" ? "PLACE DRAWING" : t.mode === "rect3" ? "RECT BY 3 POINTS" : t.mode === "rect" && t.angle ? `RECT ${t.angle}°` : t.mode.toUpperCase();
    $("#ly-mode").textContent = name;
    $("#ly-hint").textContent = (typeof plcHint === "function" && plcHint()) || t.hint;
    $("#ly-plc-opts").classList.toggle("hidden", !(typeof PLC !== "undefined" && PLC.pos));
    const res = $("#ly-result"), r = CT && CT.result;
    res.classList.toggle("hidden", !r);
    if (r) { res.textContent = r.value; res.title = r.label; res.dataset.label = r.label; }
    $("#ly-note").textContent = [t.note, t.last ? `last point ${t.last.point.map((v) => v.toFixed(3)).join(", ")} (${t.last.snap})` : ""].filter(Boolean).join(" · ");
    $("#ly-rect-opts").classList.toggle("hidden", t.mode !== "rect");
    $("#ly-close").classList.toggle("hidden", t.mode !== "line");
    $("#ly-close").disabled = !(t.segments >= 2);
    $("#ly-undo-pt").disabled = !(t.points.length || t.segments);
    const n = t.sel ? t.sel.size : 0;
    $("#ly-finish").textContent = t.mode === "robot" ? "Add it here ⏎" : t.mode === "erase" ? `Erase ${n} ⏎` : typeof PLC !== "undefined" && PLC.fixed ? "Place it ⏎" : "Done ⏎";
    $("#ly-finish").classList.toggle("danger", t.mode === "erase");
    $("#ly-finish").disabled = (t.mode === "erase" && !n) || (t.mode === "robot" && !t.points.length);
    $("#ly-finish").classList.toggle("primary", t.mode === "robot" && !!t.points.length);
  }
  for (const b of $$("#ly-sketch button")) b.classList.toggle("active", !!t && t.mode === b.dataset.m);
  $("#ly-place").classList.toggle("active", !!t && (t.mode === "place" || t.mode === "robot"));
  const tc = $("#tab-ly");
  tc.textContent = t ? "✎" : ""; tc.className = "count" + (t ? " warn" : "");
  const s = st();
  if (s) { $("#btn-undo").disabled = !s.undo && !SK.undo.length; $("#btn-redo").disabled = !s.redo && !SK.redo.length; }
}

const LY_MAX_UPLOAD = 29 * 2 ** 20;   // bytes: a drawing comes base64 in one request (web.py MAX_JSON, 40 MB: 4/3 of this and a margin)

function lyDrawingCard(d) {
  const set = (fields) => act("layout_drawing", { index: d.index, fields });
  return h("div", { class: "ly-dr" },
    h("div", { class: "tp-run" }, h("b", {}, d.file.split("/").pop()),
      d.error ? h("span", { class: "pill bad" }, "cannot read") : h("span", { class: "hint" },
        `${d.size.map((v) => v.toFixed(1)).join(" × ")} m · ${d.segments} lines · ${d.units_found}${d.crop ? " · cropped" : ""}`),
      h("button", { class: "btn small danger", style: "margin-left:auto", onclick: () => { if (confirm(`Remove ${d.file.split("/").pop()}? Undo brings it back.`)) act("layout_drawing_remove", { index: d.index }); } }, "Remove")),
    d.error ? h("div", { class: "issue error" }, h("b", {}, "error"), d.error) : null,
    ...(d.error ? [] : (d.warnings || []).map((w) => h("div", { class: "issue warning" }, w))),   // left out, units to check
    d.error ? null : h("div", { class: "row-actions" },
      h("button", { class: "btn small primary", title: "the whole drawing: drag a rectangle to keep part of it; units; where it goes and its turn", onclick: () => lyCropOpen(d.index, false) }, "✂ Crop & place…"),
      h("button", { class: "btn small", title: "click in the 3D view where its anchor goes (it snaps)", onclick: () => lyStart("drawing", { index: d.index }) }, "⌖ Pick position"),
      h("span", { class: "hint" }, "at"),
      ...[0, 1].map((i) => h("input", { class: "num tiny", type: "number", step: "0.1", value: d.pos[i], onchange: (ev) => { const p = [...d.pos]; p[i] = +ev.target.value; set({ pos: p }); } })),
      h("span", { class: "hint" }, "m ·"), h("input", { class: "num tiny", type: "number", step: "15", value: d.yaw_deg, onchange: (ev) => set({ yaw_deg: +ev.target.value }) }), h("span", { class: "hint" }, "° · z"),
      h("input", { class: "num tiny", type: "number", step: "0.1", value: d.z || 0, title: "its height (m): the floor it is the plan of", onchange: (ev) => set({ z: +ev.target.value || 0 }) }), h("span", { class: "hint" }, "m")),
    d.layers ? h("details", { open: LY.layersOpen && LY.layersOpen.has(d.file), ontoggle: (ev) => { LY.layersOpen = LY.layersOpen || new Set(); ev.target.open ? LY.layersOpen.add(d.file) : LY.layersOpen.delete(d.file); } },
      h("summary", {}, `layers (${d.layers.length}, ${d.layers.filter((l) => l.hidden).length} hidden)`),
      h("div", { class: "layers" }, ...d.layers.map((l) => h("label", { title: `${l.count} lines` },
      h("input", { type: "checkbox", checked: !l.hidden, onchange: (ev) => {
        const hid = new Set(d.hidden_layers || []); ev.target.checked ? hid.delete(l.name) : hid.add(l.name);
        set({ hidden_layers: [...hid] }); } }),
      h("span", { class: "sw", style: `background:rgb(${l.color.join(",")})` }), l.name)))) : null);
}

// ---------- the tools ----------
async function lyStart(mode, extra = {}) {   // a sketch's tool: in the browser (the 2D plan shown); placing: the server's
  $("#ly-input").value = "";
  if (SK_MODES.has(mode)) {
    LY.last = mode; ctStart(mode);
    if (S.tab === "layout" && !PL.on) { PL.on = true; planShow(); }
    lyFocusInput(); return { ok: true };
  }
  if (CT) ctStop();
  LY.last = null;
  const r = await act("layout_tool", { mode, ...extra });
  if (r.ok) lyFocusInput();
  return r;
}
// the sketch library: kept in the workspace's sketches/ (every project of it)
async function lyLibLoad() {
  const r = await act("layout_lib_list");
  if (!r.ok) return;
  $("#ly-lib-count").textContent = r.items.length ? String(r.items.length) : "";
  $("#ly-lib-dir").textContent = r.dir;
  $("#ly-lib").replaceChildren(...(r.items.length ? r.items.map((x) => h("div", { class: "sk-row" },
    h("span", { class: "sk-libname", title: `${x.name} (z ${x.z})` }, x.name), h("span", { class: "hint sk-count" }, `${x.lines} lines · ${x.arcs} arcs`),
    h("button", { class: "btn small", title: "add it to this project as a new sketch (where it was drawn)", onclick: () => lyLibInsert(x.name) }, "Insert"),
    h("button", { class: "btn small ghost", title: "remove it from the library", onclick: async () => { if (confirm(`Remove ${x.name} from the library?`)) { await act("layout_lib_delete", { name: x.name }); lyLibLoad(); } } }, "✕")))
    : [h("div", { class: "hint" }, "Empty: draw a sketch, then Save active sketch.")]));
}
async function lyLoadFiles(files) {   // sketch files: {name, z, lines, arcs} (or a list of them, or {sketches: [...]})
  let n = 0;
  for (const f of files) {
    let x;
    try { x = JSON.parse(await f.text()); } catch (e) { toast("error", `${f.name}: not a JSON file`); continue; }
    const list = Array.isArray(x) ? x : x.sketches ? x.sketches : [x];
    for (const k of list) {
      if (!Array.isArray(k.lines) && !Array.isArray(k.arcs)) { toast("error", `${f.name}: no lines or arcs in it`); continue; }
      let name = k.name || f.name.replace(/\.json$/i, ""), j = 2;
      const base = name;
      while (SK.list.some((o) => o.name === name)) name = `${base}_${j++}`;
      skCommit(() => { SK.list.push({ name, z: +k.z || 0, visible: true, lines: (k.lines || []).filter((l) => l.length === 4), arcs: (k.arcs || []).filter((a) => a.length === 5) }); SK.active = SK.list.length - 1; });
      n++;
    }
  }
  if (n) { if (typeof planFit === "function") planFit(); toast("info", `loaded ${n} sketch${n === 1 ? "" : "es"}`); }
}
function lyExportActive() {
  const x = skActive();
  if (!x) return;
  const blob = new Blob([JSON.stringify({ name: x.name, z: x.z, lines: x.lines, arcs: x.arcs }, null, 1)], { type: "application/json" });
  const a = h("a", { href: URL.createObjectURL(blob), download: `${x.name}.json` });
  document.body.append(a); a.click(); a.remove(); setTimeout(() => URL.revokeObjectURL(a.href), 1000);
}
async function lyLibSave() {
  const x = skActive();
  if (!x || (!x.lines.length && !x.arcs.length)) { toast("error", "the active sketch is empty"); return; }
  const name = prompt("Keep the sketch in the library as:", x.name);
  if (!name) return;
  const r = await act("layout_lib_save", { name, sketch: x });
  if (r.ok) { toast("info", `kept: ${r.name}`); lyLibLoad(); }
}
async function lyLibInsert(name) {
  const r = await act("layout_lib_get", { name });
  if (!r.ok) return;
  const x = r.sketch;
  let n = x.name, k = 2;
  while (SK.list.some((o) => o.name === n)) n = `${x.name}_${k++}`;
  skCommit(() => { SK.list.push({ name: n, z: x.z || 0, visible: true, lines: x.lines, arcs: x.arcs }); SK.active = SK.list.length - 1; });
  if (typeof planFit === "function") planFit();
  toast("info", `inserted: ${n}`);
}
function lyRepeat() { if (LY.last) lyStart(LY.last); else act("layout_repeat"); }
function lyUndo(redo = false) {   // the sketches' own steps first (made here); then the server's
  if (skUndo(redo)) { renderLayout(); return; }
  act(redo ? "redo" : "undo");
}
async function lyRobotAdd() {   // the chosen robot at the place clicked: the server finds the height, writes the project and opens it again
  const t = serverTool(), bot = LY.robot;
  if (!t || t.mode !== "robot" || !t.points.length || !bot) return;
  const [x, y] = t.points[t.points.length - 1];
  await robotChange("workspace_robot_add", { config: bot.config, pos: [x, y] }, `Add ${bot.name} at ${x.toFixed(2)}, ${y.toFixed(2)} m?`);
}
const lyStartKey = (mode) => mode === "place" && LY.robot ? lyStart("robot", { asset: LY.robot.name }) : mode === "place" ? lyStart("place", { asset: $("#ly-asset").value, yaw_deg: 0 }) : lyStart(mode);
const lySnaps = (body) => act("layout_snaps", body);
function lyFocusInput() { if (S.tab === "layout") $("#ly-input").focus(); }
function lyToggle(which) {
  const L = lyState();
  if (!L) return;
  if (which === "on") lySnaps({ on: !L.on });
  else if (which === "ortho") lySnaps({ ortho: !L.ortho });
  else lySnaps({ snaps: L.snaps.includes(which) ? L.snaps.filter((x) => x !== which) : [...L.snaps, which] });
}

// ---------- keys: the panel's and the 3D view's (after a click in the 3D view its window has them) ----------
function lyKeys(ev) {
  if (!st() || document.querySelector(".modal-back")) return;
  const tag = ((ev.target && ev.target.tagName) || "").toUpperCase(), typing = ["INPUT", "TEXTAREA", "SELECT"].includes(tag);
  const inCmd = ev.target && ev.target.id === "ly-input", t = lyTool(), onLayout = S.tab === "layout";
  const fkeys = { F3: "on", F8: "ortho", F9: "grid", F10: "polar", F11: "align" };
  if (fkeys[ev.key] && (t || onLayout)) { ev.preventDefault(); lyToggle(fkeys[ev.key]); return; }
  if (ev.key === "Escape" && PL.drag) { ev.preventDefault(); plDragEnd(false); return; }
  if (ev.key === "Escape" && t) { ev.preventDefault(); toolEsc(); return; }
  if (onLayout && !typing && (ev.key === "ArrowLeft" || ev.key === "ArrowRight") && typeof plcActive === "function" && plcActive() && PLC.pos) { ev.preventDefault(); plcTurn(ev.key === "ArrowLeft" ? 15 : -15); return; }
  const mod = ev.ctrlKey || ev.metaKey || ev.altKey;
  if (typing && !inCmd) return;
  if (inCmd) {
    if (ev.key === "Enter" || (ev.key === " " && !ev.target.value.trim())) {
      ev.preventDefault();
      const text = ev.target.value.trim();
      if (!text) { toolEnter(); return; }
      if (!t) { ev.target.value = ""; return; }
      if (CT) { if (ctInput(text)) ev.target.value = ""; return; }
      act("layout_input", { text, toward: plCursor() }).then((r) => { if (r.ok) ev.target.value = ""; });
      return;
    }
    if (!ev.target.value && !mod && t && (ev.key === "u" || ev.key === "U")) { ev.preventDefault(); toolUndoPoint(); return; }
    if (!ev.target.value && !mod && t && t.mode === "line" && (ev.key === "c" || ev.key === "C")) { ev.preventDefault(); toolClose(); return; }
    if (!ev.target.value && !mod && t && t.mode === "erase" && ev.key === "Delete") { ev.preventDefault(); ctEraseChosen(); return; }
    if (!ev.target.value && (ev.ctrlKey || ev.metaKey) && (ev.key === "z" || ev.key === "Z")) { ev.preventDefault(); lyUndo(ev.shiftKey); return; }
    return;
  }
  if (mod) {
    const k = ev.key.toLowerCase(), sel = st().selection;
    if (k === "z") { ev.preventDefault(); lyUndo(ev.shiftKey); }
    else if (k === "y") { ev.preventDefault(); lyUndo(true); }
    else if (k === "d" && sel) {
      ev.preventDefault();
      if (sel.kind === "asset") act("asset_duplicate", { name: sel.name });
      else if (sel.kind === "object") act("world_duplicate", { name: sel.name });
    }
    return;
  }
  if ((ev.key === "Delete" || ev.key === "Backspace") && t && t.mode === "erase") { ev.preventDefault(); ctEraseChosen(); return; }
  if ((ev.key === "Delete" || ev.key === "Backspace") && st().selection && !t) {
    const sel = st().selection;
    if (sel.kind === "asset") { ev.preventDefault(); act("asset_remove", { name: sel.name }); }
    else if (sel.kind === "object") { ev.preventDefault(); act("world_remove", { name: sel.name }); }
    return;
  }
  if (!onLayout && !t) return;
  if (ev.key === "Enter" || ev.key === " ") { ev.preventDefault(); toolEnter(); return; }
  if (t && (ev.key === "u" || ev.key === "U")) { ev.preventDefault(); toolUndoPoint(); return; }
  if (t && t.mode === "line" && (ev.key === "c" || ev.key === "C") && t.segments >= 2) { ev.preventDefault(); toolClose(); return; }
  if (t && (/^[0-9@.,<\-]$/.test(ev.key) || (t.local && t.mode === "rect" && ev.key === "a" && !t.points.length))) {   // CAD's dynamic input: typing goes to the command line
    ev.preventDefault();
    if (S.tab !== "layout") openTab("layout");
    const inp = $("#ly-input");
    inp.focus(); inp.value += ev.key;
    return;
  }
  const tool = LY_KEYS[ev.key.toLowerCase()];
  if (tool && onLayout) { ev.preventDefault(); lyStartKey(tool); }
}

function lyWireViewer() {   // the 3D view's window: the keys (after a click in the 3D view its window has them)
  const f = $("#viser"), w = f && f.contentWindow;
  if (!w || LY.wired === w) return;
  try { if (!w.document || !w.document.body) return; } catch (_) { return; }
  LY.wired = w;
  w.addEventListener("keydown", lyKeys, true);
}

// ---------- a drawing's crop and placement (the old studio's dialog) ----------
const LS = { open: false };
const SVG_NS = "http://www.w3.org/2000/svg";
const svgEl = (tag, attrs = {}) => { const e = document.createElementNS(SVG_NS, tag); for (const [k, v] of Object.entries(attrs)) e.setAttribute(k, v); return e; };
async function lyCropOpen(index, first, units) {
  const r = await act("layout_drawing_preview", units ? { index, units } : { index });
  if (!r.ok) return;
  const keep = LS.open && LS.index === index;
  Object.assign(LS, { open: true, index, first, data: r, units: r.units_setting,
    crop: keep && !units ? LS.crop : r.crop, pos: keep ? LS.pos : [...r.pos], yaw: keep ? LS.yaw : r.yaw_deg, pick: keep ? LS.pick : first });
  if (units) LS.crop = null;
  if (!keep || units) { LS.zoom = null; LS.center = null; }
  lyCropRender();
}
function lyCropClose() { LS.open = false; const m = $("#layout-setup"); if (m) m.remove(); }
async function lyCropApply() {
  const crop = LS.crop ? LS.crop.map((v) => +Number(v).toFixed(4)) : null;
  const r = await act("layout_drawing", { index: LS.index, fields: { crop, units: LS.units, pos: [+LS.pos[0], +LS.pos[1]], yaw_deg: +LS.yaw || 0 } });
  const pick = LS.pick, index = LS.index;
  lyCropClose();
  if (r.ok) {
    act("view", { view: "top", robot: "*" });
    if (pick) lyStart("drawing", { index });
  }
}
function lyCropRender() {
  const d = LS.data, [bx0, by0, bx1, by1] = d.bounds;
  const W = Math.max(bx1 - bx0, 1e-3), H = Math.max(by1 - by0, 1e-3), m = 0.03 * Math.max(W, H);
  const view = [bx0 - m, -(by1 + m), W + 2 * m, H + 2 * m];
  const el = svgEl("svg", { viewBox: view.join(" "), class: "ls-svg", preserveAspectRatio: "xMidYMid meet" });
  if (!LS.zoom || !LS.center) { LS.zoom = 1; LS.center = [view[0] + view[2] / 2, view[1] + view[3] / 2]; }
  const ZMAX = 40;
  const zoomLabel = h("span", { class: "hint mono", style: "width:44px;text-align:right" });
  const slider = h("input", { type: "range", min: 0, max: Math.log2(ZMAX), step: 0.01, value: Math.log2(LS.zoom), style: "flex:1",
    oninput: (ev) => { LS.zoom = 2 ** Number(ev.target.value); applyView(); } });
  const applyView = () => {
    LS.zoom = Math.min(Math.max(LS.zoom, 1), ZMAX);
    const w = view[2] / LS.zoom, hh = view[3] / LS.zoom;
    LS.center = [Math.min(Math.max(LS.center[0], view[0] + w / 2), view[0] + view[2] - w / 2), Math.min(Math.max(LS.center[1], view[1] + hh / 2), view[1] + view[3] - hh / 2)];
    el.setAttribute("viewBox", `${LS.center[0] - w / 2} ${LS.center[1] - hh / 2} ${w} ${hh}`);
    slider.value = Math.log2(LS.zoom);
    zoomLabel.textContent = `${LS.zoom < 10 ? LS.zoom.toFixed(1) : Math.round(LS.zoom)}×`;
    markSize();
  };
  const zoomTo = (box) => {
    const [x0, x1] = [Math.min(box[0], box[2]), Math.max(box[0], box[2])], [y0, y1] = [Math.min(box[1], box[3]), Math.max(box[1], box[3])];
    LS.center = [(x0 + x1) / 2, -(y0 + y1) / 2];
    LS.zoom = 0.85 * Math.min(view[2] / Math.max(x1 - x0, 1e-6), view[3] / Math.max(y1 - y0, 1e-6));
    applyView();
  };
  const svgPoint = (ev) => { const pt = el.createSVGPoint(); pt.x = ev.clientX; pt.y = ev.clientY; return pt.matrixTransform(el.getScreenCTM().inverse()); };
  el.addEventListener("wheel", (ev) => {
    ev.preventDefault();
    const q = svgPoint(ev), z0 = LS.zoom;
    LS.zoom = Math.min(Math.max(z0 * Math.exp(-ev.deltaY * 0.0015), 1), ZMAX);
    const k = z0 / LS.zoom;
    LS.center = [q.x + (LS.center[0] - q.x) * k, q.y + (LS.center[1] - q.y) * k];
    applyView();
  }, { passive: false });
  el.addEventListener("contextmenu", (ev) => ev.preventDefault());
  const byColor = {};
  d.segments.forEach((q, k) => { const c = d.colors[d.layer[k]] || [90, 90, 90]; (byColor[c.join(",")] = byColor[c.join(",")] || []).push(`M${q[0]} ${-q[1]}L${q[2]} ${-q[3]}`); });
  for (const [c, parts] of Object.entries(byColor)) {
    const [r, g, b] = c.split(",").map(Number);
    el.append(svgEl("path", { d: parts.join(""), stroke: `rgb(${r + g + b > 600 ? "90,90,90" : c})`, "stroke-width": 1.2, fill: "none", "vector-effect": "non-scaling-stroke" }));
  }
  const shade = svgEl("path", { fill: "rgba(15,23,42,0.28)", "fill-rule": "evenodd" });
  const rect = svgEl("rect", { fill: "rgba(37,99,235,0.06)", stroke: "#2563eb", "stroke-width": 2, "stroke-dasharray": "6 4", "vector-effect": "non-scaling-stroke" });
  const anchorMark = svgEl("circle", { r: 0.006 * Math.max(W, H), fill: "#16a34a", stroke: "#fff", "stroke-width": 1.5, "vector-effect": "non-scaling-stroke" });
  const markSize = () => {   // 5 px, whatever the zoom
    const px = el.getBoundingClientRect().width || 800;
    anchorMark.setAttribute("r", (5 * view[2]) / (LS.zoom * px));
  };
  el.append(shade, rect, anchorMark);
  const draw = () => {
    const c = LS.crop;
    rect.style.display = c ? "" : "none";
    if (!c) shade.setAttribute("d", "");
    else {
      const [x0, x1] = [Math.min(c[0], c[2]), Math.max(c[0], c[2])], [y0, y1] = [Math.min(c[1], c[3]), Math.max(c[1], c[3])];
      rect.setAttribute("x", x0); rect.setAttribute("y", -y1); rect.setAttribute("width", x1 - x0); rect.setAttribute("height", y1 - y0);
      const [vx, vy, vw, vh] = view;
      shade.setAttribute("d", `M${vx} ${vy}h${vw}v${vh}h${-vw}Z M${x0} ${-y1}v${y1 - y0}h${x1 - x0}v${-(y1 - y0)}Z`);
    }
    const ax = c ? Math.min(c[0], c[2]) : bx0, ay = c ? Math.min(c[1], c[3]) : by0;
    anchorMark.setAttribute("cx", d.origin === "lower_left" ? ax : 0); anchorMark.setAttribute("cy", -(d.origin === "lower_left" ? ay : 0));
    const info = $("#ls-crop-info");
    if (info) info.textContent = c ? `${Math.abs(c[2] - c[0]).toFixed(2)} × ${Math.abs(c[3] - c[1]).toFixed(2)} m kept` : `all: ${W.toFixed(2)} × ${H.toFixed(2)} m`;
    $$("#ls-crop input").forEach((inp, k) => { if (document.activeElement !== inp) inp.value = c ? Number(c[k]).toFixed(3) : ""; });
  };
  const toDrawing = (ev) => { const q = svgPoint(ev); return [q.x, -q.y]; };
  const clamp = (p) => [Math.min(Math.max(p[0], bx0 - m), bx1 + m), Math.min(Math.max(p[1], by0 - m), by1 + m)];
  el.addEventListener("pointerdown", (ev) => {
    el.setPointerCapture(ev.pointerId);
    if (ev.button === 2 || ev.button === 1 || ev.shiftKey) { LS.pan = { x: ev.clientX, y: ev.clientY, c: [...LS.center], s: el.getScreenCTM().a }; el.style.cursor = "grabbing"; return; }
    const a = clamp(toDrawing(ev)); LS.drag = a; LS.crop = [...a, ...a]; draw();
  });
  el.addEventListener("pointermove", (ev) => {
    if (LS.pan) { LS.center = [LS.pan.c[0] - (ev.clientX - LS.pan.x) / LS.pan.s, LS.pan.c[1] - (ev.clientY - LS.pan.y) / LS.pan.s]; applyView(); return; }
    if (!LS.drag) return;
    const b = clamp(toDrawing(ev));
    LS.crop = [Math.min(LS.drag[0], b[0]), Math.min(LS.drag[1], b[1]), Math.max(LS.drag[0], b[0]), Math.max(LS.drag[1], b[1])]; draw();
  });
  el.addEventListener("pointerup", () => {
    if (LS.pan) { LS.pan = null; el.style.cursor = ""; return; }
    LS.drag = null;
    if (LS.crop && (LS.crop[2] - LS.crop[0] < 0.01 * W || LS.crop[3] - LS.crop[1] < 0.01 * H)) LS.crop = null;
    draw();
  });
  const num = (v, on, step = 0.1) => h("input", { type: "number", class: "num", step, value: v === null || v === undefined ? "" : Number(v).toFixed(3), onchange: (ev) => on(Number(ev.target.value)) });
  const cropIn = (k) => num(LS.crop ? LS.crop[k] : null, (v) => { if (!Number.isFinite(v)) return; LS.crop = LS.crop ? [...LS.crop] : [bx0, by0, bx1, by1]; LS.crop[k] = v; draw(); });
  const unitSeg = h("span", { class: "seg small" }, ...["auto", "mm", "cm", "m", "inch", "ft"].map((u) => h("button", { class: u === LS.units ? "active" : "", onclick: () => lyCropOpen(LS.index, LS.first, u) }, u)));
  const anchor = d.origin === "lower_left" ? "the crop's lower-left corner (green; the drawing's, uncropped)" : "the drawing's own 0,0 (green)";
  const modal = h("div", { class: "modal-back", id: "layout-setup" },
    h("div", { class: "modal ls-modal", role: "dialog" },
      h("div", { class: "modal-title" }, LS.first ? `Imported ${d.file.split("/").pop()}: crop it and place it` : `${d.file.split("/").pop()}: crop and placement`),
      h("div", { class: "hint" }, `${d.count} line pieces${d.shown < d.count ? ` (the ${d.shown} longest shown)` : ""} · ${d.inserts} block references · units ${d.units}. Drag a rectangle over the part to keep; the rest is left out.`),
      h("div", { class: "ls-body" }, h("div", { class: "ls-left" },
        h("div", { class: "ls-zoom" }, h("span", { class: "hint" }, "zoom"), h("button", { class: "btn small", onclick: () => { LS.zoom /= 1.5; applyView(); } }, "−"),
          slider, h("button", { class: "btn small", onclick: () => { LS.zoom *= 1.5; applyView(); } }, "+"), zoomLabel,
          h("button", { class: "btn small", onclick: () => { LS.zoom = 1; applyView(); } }, "Fit"),
          h("button", { class: "btn small", onclick: () => (LS.crop ? zoomTo(LS.crop) : toast("info", "No crop yet: drag a rectangle")) }, "Zoom to crop")),
        h("div", { class: "ls-view" }, el),
        h("div", { class: "hint" }, "left-drag: the crop · wheel: zoom at the pointer · right-drag or Shift+drag: pan")),
        h("div", { class: "ls-form" },
          h("div", { class: "h" }, "Crop"),
          h("div", { id: "ls-crop", class: "ls-grid" }, h("span", { class: "ax" }, "x0"), cropIn(0), h("span", { class: "ax" }, "y0"), cropIn(1),
            h("span", { class: "ax" }, "x1"), cropIn(2), h("span", { class: "ax" }, "y1"), cropIn(3)),
          h("div", { class: "xyz" }, h("span", { id: "ls-crop-info", class: "hint" }), h("span", { style: "flex:1" }),
            h("button", { class: "btn small", onclick: () => { LS.crop = null; draw(); } }, "Whole drawing")),
          h("div", { class: "h" }, "Units"), unitSeg,
          h("div", { class: "h" }, "Placement"),
          h("div", { class: "hint" }, `where ${anchor} goes on the floor, and its turn`),
          h("div", { class: "ls-grid" }, h("span", { class: "ax" }, "x"), num(LS.pos[0], (v) => { LS.pos[0] = v; }), h("span", { class: "ax" }, "y"), num(LS.pos[1], (v) => { LS.pos[1] = v; }),
            h("span", { class: "ax" }, "turn °"), num(LS.yaw, (v) => { LS.yaw = v; }, 15)),
          h("label", { class: "chk" }, h("input", { type: "checkbox", checked: LS.pick, onchange: (ev) => { LS.pick = ev.target.checked; } }), " then pick its position in the 3D view"))),
      h("div", { class: "modal-actions" }, h("span", { class: "hint", style: "margin-right:auto" }, "Both can change later: the drawing's ✂ Crop & place."),
        h("button", { class: "btn small", onclick: lyCropClose }, LS.first ? "Keep it whole, here" : "Cancel"),
        h("button", { class: "btn small primary", onclick: lyCropApply }, "Apply"))));
  const old = $("#layout-setup");
  if (old) old.replaceWith(modal); else document.body.append(modal);
  applyView();
  draw();
}

function wireLayout() {
  $("#ly-place").addEventListener("click", () => lyStartKey("place"));
  $("#ly-lib-save").addEventListener("click", lyLibSave);
  $("#ly-sk-load").addEventListener("click", () => $("#ly-sk-file").click());
  $("#ly-sk-file").addEventListener("change", async (ev) => { await lyLoadFiles([...ev.target.files]); ev.target.value = ""; });
  $("#ly-sk-export").addEventListener("click", lyExportActive);
  $("#ly-plc-l").addEventListener("click", () => plcTurn(15));
  $("#ly-plc-r").addEventListener("click", () => plcTurn(-15));
  $("#ly-plc-flip").addEventListener("click", () => plcTurn(180));
  $("#ly-lib-box").addEventListener("toggle", (ev) => { if (ev.target.open) lyLibLoad(); });
  $("#ly-along").addEventListener("click", () => lyStart("along", { asset: $("#ly-asset").value }));
  $$("#ly-sketch button").forEach((b) => b.addEventListener("click", () => lyStart(b.dataset.m)));
  $("#ly-rect-chips").replaceChildren(...[0, 15, 30, 45, 90].map((a) => h("span", { class: "chip", onclick: () => { $("#ly-rect-angle").value = a; $("#ly-rect-angle").dispatchEvent(new Event("change")); } }, `${a}°`)));
  $("#ly-rect-angle").addEventListener("change", (ev) => { if (CT && CT.mode === "rect") { CT.angle = +ev.target.value || 0; renderLayoutTool(); planDraw(); } });
  $$("#ly-status button").forEach((b) => b.addEventListener("click", () => lyToggle(b.dataset.s)));
  $("#ly-walls").addEventListener("click", () => act("walls_from_sketch", { index: SK.active }).then((r) => { if (r.ok) toast("info", `${r.walls} walls`); }));
  $("#ly-sk-clear").addEventListener("click", () => {
    const x = skActive();
    if (x && confirm(`Clear the sketch ${x.name} (${x.lines.length} lines, ${x.arcs.length} arcs)? Ctrl+Z brings them back.`)) skCommit(() => { x.lines = []; x.arcs = []; });
  });
  $("#ly-stop").addEventListener("click", () => (CT ? ctStop() : act("layout_stop")));
  $("#ly-finish").addEventListener("click", toolEnter);
  $("#ly-undo-pt").addEventListener("click", toolUndoPoint);
  $("#ly-close").addEventListener("click", toolClose);
  $("#ly-grid").addEventListener("change", (ev) => lySnaps({ grid: +ev.target.value }));
  $("#ly-file").addEventListener("change", async (ev) => {
    const f = ev.target.files[0];
    if (!f) return;
    ev.target.value = "";
    // what happens shown in the panel while the studio reads it (a large DWG: converted, then read, a minute or two), and an error
    // kept there (the toast goes after 7 s; an import that failed after two minutes must not pass unseen)
    const box = $("#ly-file-status"), btn = $("label[for=ly-file]");
    const id = `${Date.now().toString(36)}-${Math.random().toString(36).slice(2, 8)}`;   // this upload, for its Cancel
    let cancelled = false;
    const cancelBtn = h("button", { class: "btn small danger", style: "margin-left:auto", title: "stop this import: the converter now, the reading at its next step",
      onclick: () => { cancelled = true; cancelBtn.disabled = true; cancelBtn.textContent = "Cancelling…"; api("/api/layout_upload_cancel", { id }); } }, "Cancel");
    const show = (kind, text, extra) => { box.className = kind ? `issue ${kind}` : "hidden"; box.replaceChildren(...(text ? [h("span", {}, text)] : []), ...(extra ? [extra] : [])); };
    const MB = (f.size / 2 ** 20).toFixed(1);
    if (f.size > LY_MAX_UPLOAD) return show("error", `${f.name} (${MB} MB) not imported: the studio takes drawings up to ${(LY_MAX_UPLOAD / 2 ** 20).toFixed(0)} MB. Save a smaller part of it, or as a DXF of its layout only.`);
    const t0 = Date.now(), dwg = /\.dwg$/i.test(f.name);
    const tick = () => show("info", cancelled ? `Cancelling ${f.name}… ${Math.round((Date.now() - t0) / 1000)} s (stops at the reading's next step)`
      : `Reading ${f.name} (${MB} MB)${dwg ? ": converting the DWG, then reading it" : ""}… ${Math.round((Date.now() - t0) / 1000)} s (a large drawing takes a minute or two)`, cancelBtn);
    tick();
    const timer = setInterval(tick, 1000);
    btn.classList.add("disabled"); btn.setAttribute("aria-disabled", "true");
    try {
      const buf = new Uint8Array(await f.arrayBuffer());
      let bin = "";
      for (let i = 0; i < buf.length; i += 0x8000) bin += String.fromCharCode(...buf.subarray(i, i + 0x8000));
      if (cancelled) { clearInterval(timer); return show("info", `${f.name}: import cancelled`); }   // (before it was sent)
      const res = await act("layout_upload", { name: f.name, data: btoa(bin), units: $("#ly-units").value, id }, true);   // (its refusal shown here, in the panel)
      clearInterval(timer);
      if (res.ok && cancelled) show("info", `${f.name}: done before the cancel reached it (imported; Remove takes it away)`);
      if (res.ok) { if (!cancelled) show(null); lyCropOpen(res.index, true); }   // first: crop it and place it
      else if (cancelled && /cancelled/.test(res.error || "")) show("info", `${f.name}: import cancelled`);
      else show("error", `${f.name} not imported: ${res.error || "failed"}`);
    } catch (e) {
      clearInterval(timer);
      show("error", `${f.name} not imported: ${e.message || e}`);
    } finally {
      btn.classList.remove("disabled"); btn.removeAttribute("aria-disabled");
    }
  });
  $("#btn-undo").addEventListener("click", () => lyUndo());
  $("#btn-redo").addEventListener("click", () => lyUndo(true));
  window.addEventListener("keydown", lyKeys, true);
  $("#viser").addEventListener("load", () => { LY.wired = null; setTimeout(lyWireViewer, 500); });
  setInterval(lyWireViewer, 2000);   // (viser's page loads after ours; wire it when it is there)
}

wireLayout();
if (st()) renderLayout();
