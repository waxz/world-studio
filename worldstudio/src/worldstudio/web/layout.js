// World Studio: the Layout tab (worldstudio/layout.py). Drawings (DXF) on the floor, a sketch drawn like CAD, the
// asset library placed by clicks in the 3D view (each click snapped), typed points; and the keys every tab has:
// Ctrl+Z / Ctrl+Shift+Z undo and redo, Delete removes the selected object or asset, Esc stops a tool.
"use strict";

const LY_SNAPS = ["endpoint", "midpoint", "center", "intersection", "nearest", "grid"];
const lyState = () => st() && st().layout;
const lyTool = () => lyState() && lyState().tool;

function renderLayout() {
  const L = lyState(), s = st();
  if (!L) return;
  // the asset picker: the library by category
  const lib = s.world.library || [], sel = $("#ly-asset");
  if (sel.dataset.sig !== lib.map((x) => x.name).join()) {
    sel.dataset.sig = lib.map((x) => x.name).join();
    const cats = [...new Set(lib.map((x) => x.category))];
    sel.replaceChildren(...cats.map((c) => h("optgroup", { label: c }, ...lib.filter((x) => x.category === c).map((x) => h("option", { value: x.name, title: x.description }, x.name)))));
  }
  $("#ly-sk-count").textContent = `${L.sketch.lines} lines, ${L.sketch.arcs} arcs`;
  const t = L.tool;
  $("#ly-toolbar").classList.toggle("hidden", !t);
  if (t) {
    $("#ly-mode").textContent = t.mode === "place" || t.mode === "along" ? `${t.mode === "along" ? "Along a line" : "Place"}: ${t.asset}` : t.mode[0].toUpperCase() + t.mode.slice(1);
    $("#ly-hint").textContent = t.hint;
    $("#ly-note").textContent = [t.note, t.last ? `snapped: ${t.last.snap} ${t.last.point.map((v) => v.toFixed(3)).join(", ")}` : ""].filter(Boolean).join(" · ");
  }
  for (const b of $$("#ly-sketch button")) b.classList.toggle("active", !!t && t.mode === b.dataset.m);
  $("#ly-snaps").replaceChildren(...LY_SNAPS.map((k) => h("span", { class: "chip" + (L.snaps.includes(k) ? " active" : ""),
    onclick: () => act("layout_snaps", { snaps: L.snaps.includes(k) ? L.snaps.filter((x) => x !== k) : [...L.snaps, k] }) }, k)));
  if (document.activeElement !== $("#ly-grid")) $("#ly-grid").value = L.grid;
  // the drawings
  $("#ly-drawings").replaceChildren(...(L.drawings.length ? L.drawings.map((d) => h("div", { class: "ly-dr" },
    h("div", { class: "tp-run" }, h("b", {}, d.file.split("/").pop()),
      d.error ? h("span", { class: "pill bad" }, "cannot read") : h("span", { class: "hint" }, `${d.size.map((v) => v.toFixed(1)).join(" × ")} m · ${d.segments} lines · ${d.units_found}`),
      h("button", { class: "btn small danger", style: "margin-left:auto", onclick: () => act("layout_drawing_remove", { index: d.index }) }, "Remove")),
    d.error ? h("div", { class: "issue error" }, h("b", {}, "error"), d.error) : null,
    h("div", { class: "row-actions" }, h("span", { class: "hint" }, "at"),
      ...[0, 1].map((i) => h("input", { class: "num tiny", type: "number", step: "0.1", value: d.pos[i],
        onchange: (ev) => { const p = [...d.pos]; p[i] = +ev.target.value; act("layout_drawing", { index: d.index, fields: { pos: p } }); } })),
      h("span", { class: "hint" }, "m, turned"), h("input", { class: "num tiny", type: "number", step: "15", value: d.yaw_deg,
        onchange: (ev) => act("layout_drawing", { index: d.index, fields: { yaw_deg: +ev.target.value } }) }), h("span", { class: "hint" }, "°"),
      h("select", { title: "its units", onchange: (ev) => act("layout_drawing", { index: d.index, fields: { units: ev.target.value } }) },
        ...["auto", "m", "cm", "mm", "inch", "ft"].map((u) => h("option", { value: u, selected: u === d.units ? true : null }, u))),
      h("select", { title: "its origin: the lower-left corner at the position, or the drawing's own 0,0", onchange: (ev) => act("layout_drawing", { index: d.index, fields: { origin: ev.target.value } }) },
        ...["lower_left", "drawing"].map((u) => h("option", { value: u, selected: u === d.origin ? true : null }, u.replace("_", " "))))),
    d.layers ? h("div", { class: "layers" }, ...d.layers.map((l) => h("label", { title: `${l.count} lines` },
      h("input", { type: "checkbox", checked: !l.hidden, onchange: (ev) => {
        const hid = new Set(d.hidden_layers || []); ev.target.checked ? hid.delete(l.name) : hid.add(l.name);
        act("layout_drawing", { index: d.index, fields: { hidden_layers: [...hid] } }); } }),
      h("span", { class: "sw", style: `background:rgb(${l.color.join(",")})` }), l.name))) : null))
    : [h("div", { class: "empty" }, "No drawing: a DXF floor plan above.")]));
  const tc = $("#tab-ly");
  tc.textContent = t ? "●" : ""; tc.className = "count" + (t ? " warn" : "");
  $("#btn-undo").disabled = !s.undo;
  $("#btn-redo").disabled = !s.redo;
}

const lyStart = (mode, extra = {}) => act("layout_tool", { mode, ...extra }).then((r) => { if (r.ok) { $("#ly-input").value = ""; $("#ly-input").focus(); } });

function wireLayout() {
  $("#ly-place").addEventListener("click", () => lyStart("place", { asset: $("#ly-asset").value, yaw_deg: +$("#ly-yaw").value || 0 }));
  $("#ly-along").addEventListener("click", () => lyStart("along", { asset: $("#ly-asset").value }));
  $("#ly-point").addEventListener("click", () => lyStart("point"));
  $$("#ly-sketch button").forEach((b) => b.addEventListener("click", () => lyStart(b.dataset.m)));
  $("#ly-walls").addEventListener("click", () => act("walls_from_sketch", {}).then((r) => { if (r.ok) toast("info", `${r.walls} walls`); }));
  $("#ly-sk-clear").addEventListener("click", () => { if (confirm("Clear the sketch (every line and arc)?")) act("layout_sketch_clear"); });
  $("#ly-stop").addEventListener("click", () => act("layout_stop"));
  $("#ly-finish").addEventListener("click", () => act("layout_finish"));
  $("#ly-input").addEventListener("keydown", (ev) => {
    if (ev.key !== "Enter") return;
    const text = ev.target.value.trim();
    if (!text) return act("layout_finish");
    act("layout_input", { text }).then((r) => { if (r.ok) ev.target.value = ""; });
  });
  $("#ly-grid").addEventListener("change", (ev) => act("layout_snaps", { grid: +ev.target.value }));
  $("#ly-file").addEventListener("change", async (ev) => {
    const f = ev.target.files[0];
    if (!f) return;
    const buf = new Uint8Array(await f.arrayBuffer());
    let bin = "";
    for (let i = 0; i < buf.length; i += 0x8000) bin += String.fromCharCode(...buf.subarray(i, i + 0x8000));
    const res = await act("layout_upload", { name: f.name, data: btoa(bin), units: $("#ly-units").value });
    ev.target.value = "";
    if (res.ok) toast("info", `${f.name} on the floor`);
  });
  $("#btn-undo").addEventListener("click", () => act("undo"));
  $("#btn-redo").addEventListener("click", () => act("redo"));
  // the keys, on every tab (not while typing in a field, but Esc)
  window.addEventListener("keydown", (ev) => {
    const typing = ["INPUT", "TEXTAREA", "SELECT"].includes(document.activeElement && document.activeElement.tagName);
    if (ev.key === "Escape" && lyTool()) { act("layout_stop"); return; }
    if (typing) return;
    const mod = ev.ctrlKey || ev.metaKey;
    if (mod && ev.key.toLowerCase() === "z") { ev.preventDefault(); act(ev.shiftKey ? "redo" : "undo"); }
    else if (mod && ev.key.toLowerCase() === "y") { ev.preventDefault(); act("redo"); }
    else if (mod && ev.key.toLowerCase() === "d" && st() && st().selection) {
      const sel = st().selection;
      ev.preventDefault();
      if (sel.kind === "asset") act("asset_duplicate", { name: sel.name });
      else if (sel.kind === "object") act("world_duplicate", { name: sel.name });
    }
    else if ((ev.key === "Delete" || ev.key === "Backspace") && st() && st().selection) {
      const sel = st().selection;
      if (sel.kind === "asset") { ev.preventDefault(); act("asset_remove", { name: sel.name }); }
      else if (sel.kind === "object") { ev.preventDefault(); act("world_remove", { name: sel.name }); }
    } else if (ev.key === "Enter" && lyTool()) act("layout_finish");
  });
}

wireLayout();
if (st()) renderLayout();
