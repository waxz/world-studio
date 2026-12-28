// World Studio: the Fieldbus tab (worldstudio/fieldbus.py, robotnode/fieldbus/editor.py). The project's line on a PLC's
// fieldbus: its channels (a TCP port of the gateway each) edited here — a channel's port, node, watchdog and PLC
// stand-in program, and the line's signals it reads (inputs) and writes (outputs), picked device by device — checked
// as you go (the images' sizes, layouts and IEC addresses, the findings), saved as the config beside the project with
// the project's line: fieldbus: to match; the PLC's side generated (SIMATIC AX structured text, Siemens TIA Portal .udt and .scl, their tests) from what
// is here, saved or not; the inner controller's log from the line's state. (The editor is robot_studio's Fieldbus tab.)
"use strict";

const FB = { data: null, model: null, file: "fieldbus.yaml", ch: 0, open: new Set(), dirty: false, preview: null,
  gen: "ax", ns: {}, showFile: false, timer: null, project: null, loading: false };
const fbState = () => st() && st().fieldbus;
const fbCh = () => FB.model && FB.model.channels[FB.ch];
const fbName = (v) => v.trim().replace(/[^A-Za-z0-9_]/g, "_");

function fbDownload(name, text, type = "text/plain") {
  const a = h("a", { href: URL.createObjectURL(new Blob([text], { type })), download: name });
  document.body.append(a); a.click(); a.remove();
}

async function fbLoad() {
  FB.loading = true;
  const r = await act("fieldbus_load");
  FB.loading = false;
  FB.project = st() && st().project && st().project.path;
  if (!r.ok) { FB.data = { error: r.error || "no fieldbus", devices: [], types: [], generators: [] }; FB.model = null; renderFieldbusEditor(); return; }
  Object.assign(FB, { data: r, model: r.model, file: r.file, ch: 0, dirty: false, preview: null });
  if (!FB.model.channels.length) fbAddChannel(false);
  renderFieldbusEditor();
  fbPreview();
}

function fbChanged() {
  FB.dirty = true;
  renderFieldbusEditor();
  clearTimeout(FB.timer);
  FB.timer = setTimeout(fbPreview, 250);
}

async function fbPreview() {
  if (!FB.model) return;
  const r = await act("fieldbus_preview", { model: FB.model, file: FB.file });
  if (r.ok) { FB.preview = r; renderFieldbusOut(); renderFieldbusChannels(); }
}

function fbAddChannel(changed = true) {
  const used = new Set(FB.model.channels.map((c) => c.name)), ports = FB.model.channels.map((c) => c.port);
  let n = FB.model.channels.length + 1, name = n === 1 ? "plc" : `plc_${n}`;
  while (used.has(name)) name = `plc_${++n}`;
  FB.model.channels.push({ name, port: ports.length ? Math.max(...ports) + 1 : 5101, node: FB.model.channels.length + 1,
    watchdog: 0.5, program: "", inputs: [], outputs: [] });
  FB.ch = FB.model.channels.length - 1;
  if (changed) fbChanged();
}

const fbDevIndex = (id) => FB.data.devices.findIndex((d) => d.id === id);
const fbEntry = (ch, side, devId) => (ch[side] || []).find((d) => d.from === devId);
const fbField = (ch, side, devId, name) => { const d = fbEntry(ch, side, devId); return d ? d.fields.find((f) => (f.src || f.name) === name) : null; };
const fbCount = (ch, side) => (ch[side] || []).reduce((n, d) => n + d.fields.length, 0);

function fbOwners() {   // the line's commands another channel writes: "dev/field" -> that channel (an output has one writer)
  const own = {};
  FB.model.channels.forEach((c, i) => {
    if (i === FB.ch) return;
    for (const d of c.outputs || []) for (const f of d.fields) own[`${d.from}/${f.src || f.name}`] = c.name;
  });
  return own;
}

function fbToggle(side, dev, spec, on) {
  const ch = fbCh(), list = ch[side] = ch[side] || [];
  let d = fbEntry(ch, side, dev.id);
  if (on) {
    if (!d) {
      const other = fbEntry(ch, side === "inputs" ? "outputs" : "inputs", dev.id);   // its name on the channel: one
      d = { dev: other ? other.dev : dev.id, from: dev.id, fields: [] };
      list.push(d);
      list.sort((a, b) => fbDevIndex(a.from) - fbDevIndex(b.from));
    }
    if (!d.fields.some((f) => (f.src || f.name) === spec[1])) {
      d.fields.push({ type: spec[0], name: spec[1], count: spec[2], src: spec[1] });
      const order = dev[side].map((s) => s[1]);
      const at = (f) => { const i = order.indexOf(f.src || f.name); return i < 0 ? 1e6 : i; };
      d.fields.sort((a, b) => at(a) - at(b));
    }
  } else if (d) {
    d.fields = d.fields.filter((f) => (f.src || f.name) !== spec[1]);
    if (!d.fields.length) list.splice(list.indexOf(d), 1);
  }
}

// ---------- drawing ----------
function renderFieldbus() {   // from the state (every change): the head and the live log; the editor on its own
  const F = fbState();
  if (!F) return;
  const path = st().project && st().project.path;
  if (!F.line) {
    $("#fb-head").replaceChildren(h("div", { class: "hint" }, "no line in the project (line:): the fieldbus is the line's"));
    for (const id of ["#fb-edit", "#fb-signals", "#fb-out"]) $(id).replaceChildren();
    FB.data = FB.model = null;
    renderFieldbusLive();
    return;
  }
  $("#fb-head").replaceChildren(
    kv(["config", F.config || "none yet: make channels below and Save"],
      ["the line", F.whole ? `${F.whole.devices} devices · its whole image ${F.whole.inputs} B in, ${F.whole.outputs} B out` : "–"]),
    F.error ? h("div", { class: "issue error" }, h("b", {}, "config"), F.error) : null);
  if ((!FB.data || FB.project !== path) && !FB.loading && !FB.dirty) fbLoad();
  renderFieldbusLive();
  fbGatewayRender();
}

function renderFieldbusEditor() {
  const tc = $("#tab-fb");
  if (FB.dirty && tc) { tc.textContent = "•"; tc.className = "count"; }
  renderFieldbusChannels();
  renderFieldbusSignals();
  renderFieldbusOut();
}

function renderFieldbusChannels() {
  const box = $("#fb-edit");
  if (!FB.data) { box.replaceChildren(h("div", { class: "hint" }, "Loading…")); return; }
  if (!FB.model) { box.replaceChildren(h("div", { class: "issue error" }, h("b", {}, "fieldbus"), FB.data.error)); return; }
  const ch = fbCh(), pv = (FB.preview && FB.preview.channels || []).find((c) => ch && c.name === ch.name);
  const head = h("div", { class: "card-title" }, "Channels ",
    h("span", { class: "hint" }, `${FB.file}${FB.data.exists ? "" : " (new)"}`),
    FB.dirty ? h("span", { class: "pill mid" }, "not saved") : null, h("span", { style: "flex:1" }),
    h("button", { class: "btn small ghost", title: "read the config and the project again (drops what is not saved here)",
      onclick: () => { if (!FB.dirty || confirm("Drop the changes made here?")) { FB.dirty = false; fbLoad(); } } }, "↻ Reload"));
  const out = [head, FB.data.error ? h("div", { class: "issue error" }, h("b", {}, "config"), FB.data.error) : null,
    h("div", { class: "fb-chans" },
      ...FB.model.channels.map((c, i) => h("button", { class: "fb-chan" + (i === FB.ch ? " active" : ""), title: `TCP port ${c.port}, node ${c.node}`,
        onclick: () => { FB.ch = i; renderFieldbusEditor(); } }, c.name, h("span", { class: "hint" }, `:${c.port}`))),
      h("button", { class: "btn small", title: "a channel: a TCP port of the gateway with its own images", onclick: () => fbAddChannel() }, "+ Channel"))];
  if (ch) {
    const num = (k, min, max, step = 1) => h("input", { class: "num", type: "number", min, max, step, value: ch[k] ?? 0, onchange: (e) => {
      const v = step === 1 ? parseInt(e.target.value, 10) : parseFloat(e.target.value);
      ch[k] = Math.max(min, Math.min(max, Number.isFinite(v) ? v : min)); fbChanged(); } });
    out.push(h("div", { class: "ik-grid" },
      h("span", { class: "k" }, "name"),
      h("input", { class: "text", type: "text", value: ch.name, spellcheck: "false", title: "the channel's name (the PLC code's namespace: Fieldbus.<name>)", onchange: (e) => {
        const v = fbName(e.target.value);
        if (v && !FB.model.channels.some((c) => c !== ch && c.name === v)) ch.name = v; else toast("error", "a channel needs a name of its own");
        fbChanged(); } }),
      h("span", { class: "k", title: "the gateway listens on it; the PLC connects to it" }, "TCP port"), num("port", 1, 65535),
      h("span", { class: "k", title: "the PLC's node id in its frames" }, "node"), num("node", 0, 255),
      h("span", { class: "k", title: "seconds without an output image (or the PLC gone) before the channel's outputs go to the safe state: conveyors and sources stopped; 0: off" }, "watchdog s"),
      num("watchdog", 0, 60, 0.1),
      h("span", { class: "k", title: "a PLC program (step(plc)) robotnode's PLC stand-in (plc_mock) runs on this channel; empty: a PLC or device of your own connects" }, "program"),
      h("span", { class: "row-actions" },
        h("input", { class: "text", type: "text", value: ch.program || "", placeholder: "plc.py, or empty: your own PLC connects", spellcheck: "false", style: "flex:1",
          onchange: (e) => { ch.program = e.target.value.trim(); fbChanged(); } }),
        h("button", { class: "btn small danger", title: "remove this channel (nothing is written until you save)", onclick: () => {
          if (!confirm(`Remove the channel ${ch.name}?`)) return;
          FB.model.channels.splice(FB.ch, 1); FB.ch = Math.max(0, FB.ch - 1); fbChanged(); } }, "Remove"))));
    const size = (side) => pv && pv[side] ? ` · ${pv[side].size} B · layout ${pv[side].fingerprint}` : "";
    out.push(h("div", { class: "fb-sizes hint" },
      h("span", {}, `inputs (the line → the PLC): ${fbCount(ch, "inputs")} signals${size("inputs")}`),
      h("span", {}, `outputs (the PLC → the line): ${fbCount(ch, "outputs")} signals${size("outputs")}`)));
  }
  box.replaceChildren(...out);
}

function renderFieldbusSignals() {
  const box = $("#fb-signals"), ch = fbCh();
  $("#fb-sig-title").textContent = ch ? `Signals of ${ch.name}` : "Signals";
  if (!FB.model) { box.replaceChildren(); return; }
  if (!ch) { box.replaceChildren(h("div", { class: "hint" }, "Add a channel.")); return; }
  const q = ($("#fb-search").value || "").trim().toLowerCase(), only = $("#fb-only").checked, taken = fbOwners();
  const rows = [];
  const assets = st().world.assets || [], lines = assetLines(assets), lineOf = new Map(), typeOf = new Map(assets.map((a) => [a.name, assetType(a)]));
  for (const l of lines) for (const a of l.assets) lineOf.set(a.name, l.name);
  const sel = st().selection && st().selection.kind === "asset" ? st().selection.name : null;
  const sl = $("#fb-line");
  if (sl.dataset.sig !== lines.map((l) => l.name).join()) {
    sl.dataset.sig = lines.map((l) => l.name).join();
    sl.replaceChildren(h("option", { value: "" }, "all lines"), ...lines.map((l) => h("option", { value: l.name }, l.name)));
  }
  sl.value = FB.line || "";
  for (const b of $$("#fb-scope button")) b.classList.toggle("active", b.dataset.s === (FB.scope || "all"));
  for (const b of $$("#fb-type button")) b.classList.toggle("active", b.dataset.t === (FB.type || "all"));
  let lastGroup = null;
  const li = (d) => { const i = lines.findIndex((l) => l.name === lineOf.get(d.id)); return i < 0 ? 1e6 : i; };
  const devs = [...FB.data.devices].sort((x, y) => li(x) - li(y));
  for (const dev of devs) {
    if (FB.scope === "selected" && dev.id !== sel) continue;
    if (FB.line && lineOf.get(dev.id) !== FB.line) continue;
    if (FB.type && FB.type !== "all" && typeOf.get(dev.id) !== FB.type) continue;
    const nin = (fbEntry(ch, "inputs", dev.id) || { fields: [] }).fields.length, nout = (fbEntry(ch, "outputs", dev.id) || { fields: [] }).fields.length;
    if (q && !dev.id.toLowerCase().includes(q) && !dev.kind.toLowerCase().includes(q) && !(dev.equipment || "").toLowerCase().includes(q)) continue;
    if (only && !nin && !nout) continue;
    const open = FB.open.has(dev.id);
    const parts = [h("div", { class: "fb-dev-row", onclick: () => { open ? FB.open.delete(dev.id) : FB.open.add(dev.id); renderFieldbusSignals(); } },
      h("span", { class: "tw" }, open ? "▾" : "▸"), h("span", { class: "id" }, dev.id),
      h("span", { class: "hint", title: dev.doc || "" }, dev.kind + (dev.equipment ? ` · ${dev.equipment.replace(/_/g, " ")}` : "")),
      h("span", { class: "cnt" },
        h("span", { class: "pill " + (nin ? "good" : "neutral"), title: "inputs chosen (the PLC reads them)" }, `in ${nin}/${dev.inputs.length}`),
        dev.outputs.length ? h("span", { class: "pill " + (nout ? "good" : "neutral"), title: "outputs chosen (the PLC writes them)" }, `out ${nout}/${dev.outputs.length}`) : null))];
    if (open) {
      const body = [];
      if (dev.doc) body.push(h("div", { class: "hint fb-doc" }, dev.doc));
      const entry = fbEntry(ch, "inputs", dev.id) || fbEntry(ch, "outputs", dev.id);
      if (entry) body.push(h("div", { class: "fb-alias" },
        h("span", { class: "hint", title: `its name on the channel (its STRUCT member in the PLC); the simulation's stays ${dev.id}` }, "name on the channel"),
        h("input", { class: "text", type: "text", value: entry.dev, spellcheck: "false", onchange: (e) => {
          const v = fbName(e.target.value) || dev.id;
          for (const s of ["inputs", "outputs"]) { const d = fbEntry(ch, s, dev.id); if (d) d.dev = v; }
          fbChanged(); } })));
      for (const side of ["inputs", "outputs"]) {
        if (!dev[side].length) continue;
        body.push(h("div", { class: "fb-grp" }, side === "inputs" ? "inputs · the PLC reads" : "outputs · the PLC writes",
          h("button", { class: "btn small", onclick: () => { for (const s of dev[side]) if (!(side === "outputs" && taken[`${dev.id}/${s[1]}`])) fbToggle(side, dev, s, true); fbChanged(); } }, "all"),
          h("button", { class: "btn small", onclick: () => { for (const s of dev[side]) fbToggle(side, dev, s, false); fbChanged(); } }, "none")));
        for (const s of dev[side]) {
          const f = fbField(ch, side, dev.id, s[1]), other = side === "outputs" ? taken[`${dev.id}/${s[1]}`] : null;
          const label = `${s[1]}${s[2] ? `[${s[2]}]` : ""}`;
          body.push(h("div", { class: "fb-sig" + (other && !f ? " taken" : ""), title: other ? `channel ${other} writes it: an output has one writer` : `${dev.id}/${label}, ${s[0]}${s[3] ? ": " + s[3] : ""}` },
            h("input", { type: "checkbox", checked: !!f, disabled: !!other && !f, onchange: (e) => { fbToggle(side, dev, s, e.target.checked); fbChanged(); } }),
            h("span", { class: "nm" }, label, other && !f ? h("span", { class: "hint" }, ` · ${other}`) : null),
            f ? h("select", { title: "its type on the channel (the value is converted: a REAL into a WORD is rounded)", onchange: (e) => { f.type = e.target.value; fbChanged(); } },
              ...FB.data.types.map((t) => h("option", { value: t, selected: t === f.type }, t))) : h("span", { class: "hint" }, s[0]),
            f ? h("input", { class: "text", type: "text", value: f.name, spellcheck: "false", title: "its name on the channel",
              onchange: (e) => { f.name = fbName(e.target.value) || s[1]; fbChanged(); } }) : h("span", { class: "hint fb-what" }, s[3] || "")));
        }
      }
      if (dev.id === "debug") body.push(...fbDebugCustom(ch, dev, "inputs"), ...fbDebugCustom(ch, dev, "outputs"));
      parts.push(h("div", { class: "fb-dev-body" }, ...body));
    }
    const group = lineOf.get(dev.id) || "other";
    if (group !== lastGroup) { lastGroup = group; rows.push(h("div", { class: "grp-head" }, h("span", {}, group))); }
    rows.push(h("div", { class: "fb-dev" + (dev.id === sel ? " selected" : "") }, ...parts));
  }
  box.replaceChildren(...(rows.length ? rows : [h("div", { class: "hint" }, FB.scope === "selected" && !sel ? "Choose a device in Explore, the 3D view or the plan." : "No device matches.")]));
}

// The debug device is the PLC's own, so its fields are the user's: any name and type (a count makes an array), added
// here beyond the suggested ones, on either side: outputs (the PLC writes them: the gateway shows them) and inputs (the
// PLC reads them: the gateway sends `pong`; any other input field of its own is sent as 0, a place for a value the
// PLC's code and the gateway agree on later).
function fbDebugCustom(ch, dev, side) {
  const known = new Set(dev[side].map((s) => s[1])), entry = fbEntry(ch, side, dev.id);
  const mine = entry ? entry.fields.filter((f) => !known.has(f.src || f.name)) : [];
  FB.debugDraft = FB.debugDraft || {};
  const draft = FB.debugDraft[side] = FB.debugDraft[side] || { type: "DWORD", name: "", count: 0 };
  const rows = mine.map((f) => h("div", { class: "fb-sig" },
    h("span", { class: "nm" }, "custom"),
    h("select", { title: "its type", onchange: (e) => { f.type = e.target.value; fbChanged(); } },
      ...FB.data.types.map((t) => h("option", { value: t, selected: t === f.type }, t))),
    h("input", { class: "text", type: "text", value: f.name, spellcheck: "false", title: "its name (the STRUCT member in the PLC code)",
      onchange: (e) => { const v = fbName(e.target.value); if (v) { f.name = v; f.src = v; fbChanged(); } else renderFieldbusSignals(); } }),
    h("input", { class: "text", type: "number", min: "0", value: f.count || 0, style: "width:60px", title: "0: a single value; n: an array of n",
      onchange: (e) => { f.count = Math.max(0, Math.floor(+e.target.value || 0)) || null; fbChanged(); } }),
    h("button", { class: "btn small ghost", title: "remove the field", onclick: () => { fbToggle(side, dev, [f.type, f.src || f.name, f.count, ""], false); fbChanged(); } }, "remove")));
  const add = () => {
    const name = fbName(draft.name);
    if (!name) { toast("error", "give the field a name (letters, digits, _)"); return; }
    if (entry && entry.fields.some((f) => (f.src || f.name) === name)) { toast("error", `${name} is already a ${side === "inputs" ? "input" : "output"} field of debug`); return; }
    fbToggle(side, dev, [draft.type, name, draft.count || null, ""], true);
    draft.name = ""; fbChanged();
  };
  return [h("div", { class: "fb-grp" }, side === "inputs" ? "your own input fields · the PLC reads them (sent as 0 unless the gateway fills them)" : "your own output fields · the PLC writes them"), ...rows,
    h("div", { class: "fb-sig" }, h("span", { class: "nm" }, "new"),
      h("select", { onchange: (e) => { draft.type = e.target.value; } }, ...FB.data.types.map((t) => h("option", { value: t, selected: t === draft.type }, t))),
      h("input", { class: "text", type: "text", placeholder: "name", value: draft.name, spellcheck: "false", oninput: (e) => { draft.name = e.target.value; },
        onkeydown: (e) => { if (e.key === "Enter") add(); } }),
      h("input", { class: "text", type: "number", min: "0", value: draft.count, style: "width:60px", title: "0: a single value; n: an array of n", oninput: (e) => { draft.count = Math.max(0, Math.floor(+e.target.value || 0)); } }),
      h("button", { class: "btn small", onclick: add }, "add"))];
}

function fbTable(side, img) {
  if (!img || !img.fields.length) return null;
  return h("details", {},
    h("summary", { class: "section-title" }, `${side === "inputs" ? "inputs: the line → the PLC" : "outputs: the PLC → the line"} `,
      h("span", { class: "hint" }, `${img.size} bytes · layout ${img.fingerprint} · ${img.fields.length} fields`)),
    h("table", { class: "t" }, h("tr", {}, ...["offset", "address", "type", "field"].map((x) => h("th", {}, x))),
      ...img.fields.map((f) => h("tr", {}, h("td", { class: "mono" }, f.bit === null ? `${f.byte}` : `${f.byte}.${f.bit}`),
        h("td", { class: "mono" }, f.address), h("td", { class: "mono" }, f.type), h("td", { class: "mono" }, f.path)))));
}

function renderFieldbusOut() {
  const box = $("#fb-out");
  if (!FB.model) { box.replaceChildren(); return; }
  const p = FB.preview || {}, issues = (p.issues || []).filter((i) => i[0] !== "info"), errs = issues.filter((i) => i[0] === "error").length;
  const ch = fbCh(), pv = (p.channels || []).find((c) => ch && c.name === ch.name);
  const gens = FB.data.generators || [], g = gens.find((x) => x.id === FB.gen) || gens[0];
  const bad = !!p.error || errs > 0;
  box.replaceChildren(
    h("div", { class: "card-title" }, "Check, save, generate"),
    !FB.preview ? h("div", { class: "hint" }, "checking…")
      : p.error ? h("div", { class: "issue error" }, h("b", {}, "config"), p.error)
        : h("div", { class: "issue " + (errs ? "error" : issues.length ? "warning" : "info") }, h("b", {}, errs ? "errors" : issues.length ? "warnings" : "ok"),
          errs ? `${errs}: they must go before saving` : issues.length ? `${issues.length}` : "every signal maps to the line"),
    ...issues.slice(0, 12).map(([lvl, w, t]) => h("div", { class: `issue ${lvl === "error" ? "error" : "warning"}` }, h("b", {}, w), t)),
    p.held && Object.keys(p.held).length ? h("div", { class: "hint" }, `${Object.keys(p.held).length} devices have commands no channel writes: the gateway holds them as the line has them.`) : null,
    h("div", { class: "row-actions", style: "margin:6px 0" },
      h("button", { class: "btn small primary", disabled: bad || !FB.dirty, title: `write ${FB.file} beside the project and the project's line: fieldbus: to match`, onclick: fbSave }, FB.dirty ? "Save" : "Saved"),
      h("button", { class: "btn small", disabled: bad, title: "the bit map of each image, every variable's address and type, the findings: a page of its own", onclick: fbReport }, "I/O map"),
      h("button", { class: "btn small ghost", onclick: () => { FB.showFile = !FB.showFile; renderFieldbusOut(); } }, FB.showFile ? "Hide the file" : `Show ${FB.file}`)),
    FB.showFile && p.text ? h("pre", { class: "fb-file mono" }, p.text) : null,
    ch ? fbTable("inputs", pv && pv.inputs) : null, ch ? fbTable("outputs", pv && pv.outputs) : null,
    ch && g ? h("div", { class: "fb-grp", style: "margin-top:10px" }, `PLC code · channel ${ch.name}`) : null,
    ch && g ? h("div", { class: "row-actions" },
      h("select", { title: "the generator", onchange: (e) => { FB.gen = e.target.value; FB.code = null; renderFieldbusOut(); } },
        ...gens.map((x) => h("option", { value: x.id, selected: x.id === g.id }, x.label))),
      h("input", { class: "text", type: "text", value: FB.ns[ch.name] || "", placeholder: g.id.startsWith("tia") ? `name prefix (Fieldbus_${ch.name})` : `namespace (Fieldbus.${ch.name})`, style: "width:170px",
        onchange: (e) => { FB.ns[ch.name] = e.target.value.trim(); } }),
      h("button", { class: "btn small", disabled: bad, title: "the code of what is here (saved or not), shown below", onclick: () => fbCodePreview(ch.name, g.id) }, FB.code && FB.code.key === ch.name + g.id ? "Refresh" : "Preview"),
      h("button", { class: "btn small", disabled: bad, title: "the code to the clipboard", onclick: () => fbCopy(ch.name, g.id) }, "Copy"),
      h("button", { class: "btn small", disabled: bad, title: "the code of what is here (saved or not)", onclick: () => fbGenerate(ch.name, g.id) }, `Download ${ch.name}${g.suffix}`)) : null,
    ch && g ? h("div", { class: "hint" }, g.description) : null,
    ch && g && FB.code && FB.code.key === ch.name + g.id ? h("div", { class: "code-box" },
      h("div", { class: "code-head" }, h("span", { class: "hint" }, `${FB.code.name} · ${FB.code.text.split("\n").length} lines`), h("span", { style: "flex:1" }),
        h("button", { class: "btn small ghost", onclick: () => fbCopy(ch.name, g.id) }, "Copy"), h("button", { class: "btn small ghost", onclick: () => { FB.code = null; renderFieldbusOut(); } }, "Hide")),
      h("pre", { class: "fb-file mono code-pre" }, FB.code.text)) : null);
}

function renderFieldbusLive() {
  const L = st().line, c = L && (L.controllers || []).find((x) => x.file.endsWith("inner.py"));
  $("#fb-log").replaceChildren(!L || !L.up ? h("div", { class: "hint" }, "the line is not running (robotnode line, or cell)")
    : !c ? h("div", { class: "hint" }, "the line runs without its fieldbus (line: fieldbus: in the project)")
      : h("div", {}, h("div", { class: "tp-run" }, h("span", { class: "pill " + (c.error ? "bad" : "good") }, c.error ? "error" : `running · ${c.steps} scans`)),
        c.error ? h("div", { class: "issue error" }, h("b", {}, "error"), c.error) : null,
        (c.log || []).length ? h("div", { class: "ln-log" }, ...c.log.map((x) => h("div", {}, `${Number(x.t).toFixed(2)} ${x.level}: ${x.text}`))) : h("div", { class: "hint" }, "no log yet")));
  if (FB.dirty) return;   // the tab's mark: not saved, else the line's fieldbus running
  const tc = $("#tab-fb"), up = !!(c && L.up && !c.error);
  tc.textContent = up ? "●" : ""; tc.className = "count" + (up ? " ok" : "");
}

// ---------- actions ----------
async function fbSave() {
  const r = await act("fieldbus_save", { model: FB.model, file: FB.file });
  if (!r.ok) return;
  FB.dirty = false; FB.data.exists = true; FB.file = r.file;
  toast("info", `Saved ${r.file}` + (r.wired ? " and the project's line: fieldbus:" : "") + ". Restart the simulation for the gateway and the PLC to read it."
    + (r.missing.length ? ` Missing program: ${r.missing.join(", ")}` : ""));
  renderFieldbusEditor();
}

async function fbReport() {
  const r = await act("fieldbus_report", { model: FB.model, file: FB.file });
  if (r.ok) window.open(URL.createObjectURL(new Blob([r.html], { type: "text/html" })), "_blank");
}

async function fbCode(channel, generator) {   // the generated code of what is here: kept for the preview
  const r = await act("fieldbus_generate", { channel, generator, namespace: FB.ns[channel] || "", model: FB.model, file: FB.file });
  return r.ok ? r : null;
}
async function fbCodePreview(channel, generator) {   // (not fbPreview: that is the model's preview above, run on every change)
  const r = await fbCode(channel, generator);
  if (r) { FB.code = { key: channel + generator, name: r.name, text: r.text }; renderFieldbusOut(); }
}
async function fbCopy(channel, generator) {
  const r = FB.code && FB.code.key === channel + generator ? FB.code : await fbCode(channel, generator);   // the preview's own text: no wait before the copy
  if (!r) return;
  const n = `${r.name}: ${r.text.split("\n").length} lines copied`;
  try { await navigator.clipboard.writeText(r.text); toast("info", n); return; } catch (e) { /* no permission: the old way */ }
  const t = h("textarea", { style: "position:fixed;opacity:0" }, r.text);
  document.body.append(t); t.select();
  const ok = document.execCommand && document.execCommand("copy");
  t.remove();
  if (ok) toast("info", n); else toast("error", "the clipboard refused it: Preview, then select the code");
}

async function fbGenerate(channel, generator) {
  const r = await act("fieldbus_generate", { channel, generator, namespace: FB.ns[channel] || "", model: FB.model, file: FB.file });
  if (r.ok) { fbDownload(r.name, r.text); toast("info", `${r.name}: ${r.text.split("\n").length} lines`); }
}

// ---------- the gateway: its node and its clients' (▶ ■), its performance (the [stats] lines, nodes.py) ----------
const FBG = { hist: [], since: 0, timer: null, sig: "" };
const GW_COLORS = ["#2563eb", "#ea580c", "#16a34a", "#9333ea", "#0891b2", "#b45309"];
function fbGatewayNodes(N) {   // the gateway, then its clients the studio runs (PLC stand-ins, the project's tasks)
  const all = (N && N.nodes) || [];
  return { g: all.find((n) => n.name === "gateway"), clients: all.filter((n) => n.name.startsWith("plc ") || n.task) };
}
function fbGatewayRender(N) {
  const box = $("#fb-gw-body");
  if (!box) return;
  N = N || (S.live && S.live.nodes) || (st() && st().studio && st().studio.nodes);
  let { g, clients } = fbGatewayNodes(N);
  // A moment without the gateway in the data (a state read in between, a restart) must not blank the card and bring it
  // back: the last one stands for a few seconds.
  const now = Date.now();
  if (g) FBG.seen = { g, clients, at: now };
  else if (FBG.seen && now - FBG.seen.at < 8000) ({ g, clients } = FBG.seen);
  $("#fb-gw").classList.toggle("hidden", !g && !clients.length);
  if (!g) { box.replaceChildren(); FBG.sig = ""; FBG.stats = null; return; }
  const status = (n) => h("span", { class: "pill " + (n.running ? "good" : n.code !== null && n.code !== 0 ? "bad" : "neutral") },
    n.running ? "running" : n.code !== null ? `ended ${n.code}` : n.auto ? "waiting" : "by hand");
  const sig = [g, ...clients].map((n) => `${n.name}:${n.running}:${n.code}:${n.auto}`).join("|");
  if (FBG.sig !== sig || !box.firstChild) {   // the controls: only when a state changes (the buttons stay clickable)
    FBG.sig = sig;
    const perf = (g.command.match(/--perf-log (\S+)/) || [])[1];
    box.replaceChildren(
      h("div", { class: "hint" }, "the gateway and its clients start and stop in the Tasks tab (Nodes)"),
      h("div", { id: "fb-gw-table" }), h("div", { id: "fb-gw-demo", class: "gw-demo" }),
      h("div", { class: "gw-charts" },
        h("div", { class: "gw-chart" }, h("div", { class: "hint" }, "output images a second, per channel (3 min)"), h("canvas", { id: "fb-gw-c1" })),
        h("div", { class: "gw-chart" }, h("div", { class: "hint" }, "round trip p95 (ms), per channel: an input image out → the output that answers it"), h("canvas", { id: "fb-gw-c2" })),
        h("div", { class: "gw-chart" }, h("div", { class: "hint" }, "PLC cycle time (ms) as the PLC reports it: the channel's debug/cycle_us output"), h("canvas", { id: "fb-gw-c3" }))),
      perf ? h("div", { class: "hint", style: "margin-top:6px" }, "performance log (CSV, a row a channel a second): ", h("span", { class: "mono" }, perf)) : null);
  }
  // The performance line is fresh for 3 s (nodes.py); a late one (a busy moment, a stalled link) shows the last
  // numbers marked old, not an empty "starting" in place of the whole card.
  if (g.running && g.stats) FBG.stats = { r: g.stats, at: now };
  const old = g.running && !g.stats && FBG.stats && now - FBG.stats.at < 20000 ? FBG.stats : null;
  const r = g.running ? (g.stats || (old && old.r)) : null, tbl = $("#fb-gw-table");
  if (!r) {
    tbl.replaceChildren(h("div", { class: "hint" }, g.running ? "starting: no performance line yet" : "not running: ▶ Start gateway (its port(s) open, the simulation's images to its clients)"));
  } else {
    tbl.replaceChildren(
      old ? h("div", { class: "gw-old" }, `no new numbers for ${Math.round((now - old.at) / 1000)} s: these are the last ones`) : null,
      h("div", { class: "hint" }, `the simulation: ${r.sim_hz} images/s${r.sim_t_s !== null ? ` · t ${r.sim_t_s.toFixed(1)} s` : ""}${r.layout ? "" : " · no layout from it yet (is the line running?)"} · up ${Math.round(r.uptime_s)} s`,
        r.busy_pct !== undefined ? h("span", { title: "the share of the time the gateway spends handling frames and images: its own load (the rest it waits)" }, ` · gateway busy ${r.busy_pct}%`) : null),
      ...r.channels.map((c) => gwChannel(c, r, (N && N.stale) || [])));
  }
  const demo = clients.filter((n) => n.running && n.stats && n.stats.phase);
  $("#fb-gw-demo").replaceChildren(...demo.map((n) => {
    const d = n.stats, belts = Object.entries(d.belts || {}).map(([k, v]) => `${k} ${v.running ? "run" : "stop"} ${(v.speed || 0) >= 0 ? "+" : ""}${(v.speed || 0).toFixed(2)} m/s`).join(" · ");
    return h("div", {}, h("b", {}, n.name), ` phase `, h("b", {}, d.phase), ` · ${d.cycle_hz} cycles/s · ${d.images_hz} images/s`,
      d.latency_ms !== null ? ` · set point → feedback ${d.latency_ms} ms` : "", belts ? ` · ${belts}` : "",
      Object.keys(d.eyes || {}).length ? ` · ${Object.entries(d.eyes).map(([k, v]) => `${k} ${v}`).join(" · ")}` : "");
  }));
  fbGatewayPoll(g.running);
}
// ---------- a channel's card: its numbers in words, a verdict on what sets the pace, its live inputs and outputs ----------
FBG.open = FBG.open || new Set();
// "Clear" in the Problems panel: the counters count from the gateway's start, so a cleared counter is shown from the
// count it had then (a restart makes the count smaller than that: it starts again from 0). Kept for the tab's session.
FBG.base = (() => { try { return JSON.parse(sessionStorage.getItem("ws.gwBase") || "{}"); } catch (e) { return {}; } })();
FBG.pref = FBG.pref || new Map();   // the Problems panel's open / closed as the user left it
function gwCount(c, k) { const b = FBG.base[`${c.name}:${k}`] || 0, n = c[k] || 0; return n >= b ? n - b : n; }
function gwVerdict(c, r, stale) {   // {level: good | warn | bad | wait, text}: who sets the pace of the exchange
  const rt = c.rtt_ms, cycle = c.out_hz > 0 ? 1000 / c.out_hz : null, busy = r.busy_pct;
  const ck = c.check;
  if (c.clients && ck && !ck.ok) {   // the client's layout is not the channel's: no output image is taken
    const old = (stale || []).some((f) => /\.ya?ml$/.test(f));
    return { level: "bad", tag: "layout mismatch", text: `layout mismatch: the client was built for inputs ${ck.sent.inputs}, outputs ${ck.sent.outputs} (fingerprint/bytes); the channel has inputs ${ck.channel.inputs}, outputs ${ck.channel.outputs}. ` +
      (old ? `The config (${(stale || []).join(", ")}) changed after the gateway started: restart the gateway (↻ Restart all) and it will match a PLC built from the new layout.`
           : "Regenerate the PLC code from the channel's config and rebuild, or fix the config: one of the two is older than the other.") };
  }
  if (!c.clients) return { level: "wait", text: "no client connected: the PLC connects to this port, checks the layout, then writes" };
  if (c.writer === null) return { level: "warn", text: "a client is connected but is not writing: its layout check must match first (verdict 1), then it sends output images" };
  if (busy !== undefined && busy > 60) return { level: "bad", tag: "gateway limit", text: `the gateway is busy (${busy}% of its time handling frames): it is the limit` };
  if (cycle !== null && rt.n && rt.p50 !== null) {
    const slow = c.in_hz > 0 && c.out_hz < 0.5 * c.in_hz;
    const t = `the client answers about every ${cycle.toFixed(0)} ms (${c.out_hz}/s) while the simulation sends ${c.in_hz}/s, and the round trip is p50 ${rt.p50} ms, about ${(rt.p50 / cycle).toFixed(1)} client cycles; the gateway is busy ${busy ?? "?"}%`;
    if (slow && rt.p50 < 1.6 * cycle + 5) return { level: rt.p95 > 20 ? "warn" : "good", text: `the client's cycle sets the pace: ${t}. To go faster, shorten the PLC task's interval or the exchange's scans; the gateway is not the limit` };
    if (rt.p95 > 20) return { level: "warn", text: `round trip p95 ${rt.p95} ms: ${t}` };
  }
  return { level: "good", text: "steady" };
}
function gwTile(label, value, title, cls = "") {
  return h("div", { class: `gw-tile ${cls}`, title }, h("div", { class: "gw-k" }, label), h("div", { class: "gw-v" }, value));
}
function gwValue(v) {
  if (v === true) return h("span", { class: "gw-bit on" }, "●");
  if (v === false) return h("span", { class: "gw-bit" }, "○");
  if (v === null || v === undefined) return "–";
  return typeof v === "number" ? (Number.isInteger(v) ? String(v) : String(Math.round(v * 1000) / 1000)) : String(v);
}
function gwIo(title, meta, values, key) {   // one side of the channel's I/O: grouped by device, its fields and their newest values
  const groups = new Map();
  for (const [path, v] of Object.entries(values || {})) {
    const k = path.indexOf("/"), dev = k < 0 ? path : path.slice(0, k);
    if (!groups.has(dev)) groups.set(dev, []);
    groups.get(dev).push([k < 0 ? "" : path.slice(k + 1), v]);
  }
  const d = h("details", { class: "gw-io", ontoggle: () => { d.open ? FBG.open.add(key) : FBG.open.delete(key); } },
    h("summary", {}, h("b", {}, title), h("span", { class: "hint" }, ` ${meta}`)),
    values ? h("div", { class: "gw-io-body mono" }, ...[...groups].map(([dev, fs]) => h("div", { class: "gw-dev" }, h("span", { class: "gw-devname" }, dev),
      ...fs.map(([n, v]) => h("span", { class: "gw-field" }, `${n} `, gwValue(v)))))) : h("div", { class: "hint" }, "no image yet"));
  if (FBG.open.has(key)) d.open = true;
  return d;
}
const GW_DEBUG = { ping_rtt_us: ["ping-pong", "ms", 1000], ping_rtt_max_us: ["oldest echo read", "ms", 1000], cycle_us: ["PLC cycle", "ms", 1000], cycle_max_us: ["longest cycle", "ms", 1000], exchange_us: ["PLC round trip", "ms", 1000], send_us: ["TCP send job", "ms", 1000], send_max_us: ["longest send job", "ms", 1000], rx_wait_scans: ["receive wait", "scans", 1], rx_late_hits: ["late receive hits", "", 1], real0: ["control program runs", "ms", 1], real1: ["control cycle", "ms", 1] };
function gwDebug(out) {   // what the PLC writes into the channel's debug device (cycle time, counters, free fields), as it reports it
  const keys = Object.keys(out || {}).filter((k) => k.startsWith("debug/"));
  if (!keys.length) return null;
  const tiles = keys.map((k) => {
    const n = k.slice(6), v = out[k], d = GW_DEBUG[n];
    return gwTile(d ? d[0] : n, typeof v === "number" ? (d ? `${(v / d[2]).toFixed(2)} ${d[1]}` : gwValue(v)) : gwValue(v), `debug/${n}: ${d ? "microseconds in the image, shown in ms" : "as the PLC wrote it"}`);
  });
  return h("div", { class: "gw-debug" }, h("div", { class: "hint" }, "what the PLC reports (its debug device)"), h("div", { class: "gw-tiles" }, ...tiles));
}
// The round trip as a card. Two measures, both by the gateway: the wait of EVERY input image for the output that answers
// it or a newer one (what an event in the simulation waits for: the PLC reads only the newest image each scan, so the
// images it skips wait for the next read), and the named image alone (the newest the PLC had: always the freshest, so
// lower). Their difference is the skipped images' extra wait, measured. The rest of the bar splits the named image's
// round trip with the PLC's debug values; what nothing here can time (the send and the TCP stack) is what is left.
function gwRtt(c, r, io) {
  const rt = c.rtt_ms, ra = c.rtt_ack_ms && c.rtt_ack_ms.n ? c.rtt_ack_ms : null;
  if (!rt || !rt.n) return null;
  const out = (io && io.outputs) || {}, us = (k) => (typeof out[`debug/${k}`] === "number" ? out[`debug/${k}`] / 1000 : null);
  const cycle = us("cycle_us") || (c.out_hz > 0 ? 1000 / c.out_hz : null), exec = us("dbg0"), ploop = us("exchange_us");
  const E = rt.p50, A = ra ? ra.p50 : rt.p50, simGap = c.in_hz > 0 ? 1000 / c.in_hz : null;
  const gw = r.busy_pct !== undefined && simGap ? (r.busy_pct / 100) * simGap : null;
  const seg = [];
  if (E > A) seg.push({ k: "skipped images wait", ms: E - A, how: "measured", why: "the PLC reads only the newest image each scan: an event that is in an image it skips waits for the next read (the median of all images minus the median of the named ones)" });
  if (gw !== null) seg.push({ k: "gateway", ms: gw, how: "estimated", why: "the gateway handling an image: its busy share of one image interval" });
  if (simGap) seg.push({ k: "newest image waits for the scan", ms: simGap / 2, how: "estimated", why: "the image the PLC reads is the newest one: it came on average half an image interval before the scan" });
  if (exec !== null) seg.push({ k: "program runs", ms: exec, how: "measured", why: "the PLC's program from the first to the last line of its scan (the debug field dbg0)" });
  const pm = c.ping_ms && c.ping_ms.n ? c.ping_ms : null, pong = pm ? pm.p50 : us("ping_rtt_us");   // the median of the window, else the last one
  if (pong !== null && pong > 0) {   // the PLC timed its own loop: output out -> the gateway -> the next image back, on its own clock
    const loop = Math.max(0, pong - (pm && pm.echo_now ? 0 : (simGap || 0) / 2));   // (with the immediate echo there is no image wait in it)
    seg.push({ k: "send, gateway, TCP stack", ms: loop, how: "measured by ping-pong", why: "the PLC's ping index out and its echo back (debug/ping_rtt_us, the PLC's clock), minus half an image interval: the echo rides the next input image" });
  }
  const known = seg.reduce((a, x) => a + x.ms, 0), rest = Math.max(0, E - known);
  seg.push(pong !== null && pong > 0
    ? { k: "unexplained", ms: rest, how: "left over", why: "what neither the gateway's clock nor the PLC's ping-pong accounts for: the image's way in and its wait inside the CPU before the program reads it" }
    : { k: "send and TCP stack", ms: rest, how: "left over", why: "what the gateway cannot time: the CPU's communication sends the output (the OUC send takes scans), the TCP stack and the path between the PLC and the gateway, and the same for the image coming in. Add the ping/pong debug fields to measure it" });
  const sum = seg.reduce((a, x) => a + x.ms, 0) || 1, col = ["#f87171", "#94a3b8", "#60a5fa", "#34d399", "#a78bfa", "#f59e0b"];
  const scans = cycle ? E / cycle : null, stack = seg[seg.length - 1];
  const advice = !cycle ? null : pong !== null && pong > 0
    ? `The PLC's own ping-pong is ${pong.toFixed(1)} ms (${(pong / cycle).toFixed(1)} scans${pm ? `, least ${pm.min} ms` : ""}): that is the PLC → gateway → PLC loop, measured on the PLC's clock. One scan is the floor: the index leaves at the end of a scan and its echo is read at the start of a later one; anything over that is the send and receive handling of the CPU. The rest of the ${E} ms is the simulation's images waiting to be read (the PLC reads the newest each scan) and the program.`
    : stack.ms >= 0.5 * E
    ? `Most of it (${(stack.ms / E * 100).toFixed(0)}%) is the send and the TCP stack: about ${(stack.ms / cycle).toFixed(1)} PLC scans. With the OUC blocks that is typically 1 to 2 scans each way, so a shorter task interval shrinks it in proportion (5 ms halves it); on a real CPU the communication runs in its own slice and is much faster.`
    : `The biggest part is "${[...seg].sort((a, b) => b.ms - a.ms)[0].k}".`;
  const num = (k, v, t) => h("div", { class: "gw-rtt-n", title: t || "" }, h("div", { class: "gw-k" }, k), h("div", { class: "gw-v" }, v));
  return h("div", { class: "gw-rtt" },
    h("div", { class: "gw-rtt-head" }, h("b", {}, "Round trip"), h("span", { class: "hint" }, " an event in the simulation → an input image to the PLC → the PLC's output that includes it")),
    h("div", { class: "gw-rtt-nums" },
      num("p50", `${rt.p50} ms`, "every image's wait for an answer: the median"), num("p95", `${rt.p95} ms`), num("max", `${rt.max} ms`),
      ra ? num("newest only", `${ra.p50} ms`, "only the image each output names (the newest the PLC had): always the freshest, so lower; p95 " + ra.p95 + " ms") : null,
      scans ? num("in PLC scans", scans.toFixed(1), "the p50 in PLC cycles") : null,
      pong !== null && pong > 0 ? num("ping-pong", `${pong.toFixed(1)} ms`, "the PLC's ping index out, its echo (pong) back: the loop PLC → gateway → PLC on the PLC's own clock (debug/ping_rtt_us)" + (pm ? `\nmedian of ${pm.n} measurements: min ${pm.min}, p95 ${pm.p95}, max ${pm.max} ms` : "")) : null,
      pm ? num("ping-pong min", `${pm.min} ms`, "the least of the window: the floor of this path. One PLC cycle is the least it can be: the index goes out at the end of a scan and the echo is read at the start of a later one") : null,
      typeof out["debug/send_us"] === "number" ? num("TCP send job", `${(out["debug/send_us"] / 1000).toFixed(1)} ms`, "the PLC's TCP send job of the last output frame: started → reported done (seen at the scans, so a whole number of calls). What the CPU's send takes before the data leaves; longest " + (out["debug/send_max_us"] / 1000).toFixed(1) + " ms") : null,
      c.ping_ms && c.ping_ms.echo_now === false ? num("immediate echo", "off", "the gateway answers a ping with the next simulation image (0 to 4 ms later). To answer at once, in an extra image, start the gateway with --echo-ping: in the project's nodes: gateway: {autostart: true, args: [--echo-ping]}, then restart the gateway") : null,
      c.ping_ms && c.ping_ms.echo_now === undefined ? num("immediate echo", "n/a", "this gateway is older than the echo option: restart it (Tasks tab)") : null,
      typeof out["debug/rx_wait_scans"] === "number" ? num("receive wait", `${out["debug/rx_wait_scans"]} scans`, "scans from the PLC's receive job being started again (in the scan that took data) to its next data. 1: the data is read at the next scan; 2: it is handed over a scan late (PLCSIM / OUC)") : null,
      typeof out["debug/rx_late_hits"] === "number" ? num("late receive hits", String(out["debug/rx_late_hits"]), "how often a receive call at the END of the scan (after the program ran) found data that arrived during the scan. 0: the CPU hands received data over only at the scan's start (a scan boundary), so a fast receive task would help; more than 0 (about the program's share of the scan, 10 to 20%): data is handed over as it arrives, so the delay is on the send side") : null,
      pm && pm.echo_now ? num("immediate echo", "on", `the gateway answers each ping at once in an extra input image (${pm.echoes} so far), not with the next simulation image: the ping-pong above has no image wait in it. A measuring aid (gateway --echo-ping): the program sees one more image per ping`) : null,
      c.cycle_ms && c.cycle_ms.n && c.cycle_ms.max > 0 ? num("PLC scan period", `${c.cycle_ms.p50} ms`, `the communication program's own scan period (start to start, on the PLC's clock), over ${c.cycle_ms.n} images: min ${c.cycle_ms.min}, p50 ${c.cycle_ms.p50}, p95 ${c.cycle_ms.p95}, max ${c.cycle_ms.max} ms. The task's interval is what it should be; a min near 0 with a long max: the CPU runs late scans in a row (catching up)`) : null,
      c.ack_frames ? num("ack frames", c.ack_frames.on ? `on (${c.ack_frames.sent})` : "off", c.ack_frames.on
        ? "the gateway answers every output image with a 1-byte ACK frame at once, so the PLC's TCP stack gets data to acknowledge on and does not hold its next frame (Nagle). A measuring aid (gateway --ack-frames): the program counts it as an unknown frame"
        : "off: the PLC's TCP stack may hold a frame until the previous one is acknowledged, which comes with the gateway's next input image (every few ms): the frames then arrive in pairs ('arrival burst', 'frames per read'). To test: start the gateway with --ack-frames (the project's nodes: gateway: {autostart: true, args: [--ack-frames]}), restart it") : null,
      c.arrive_ms && c.arrive_ms.n ? num("arrival spacing", `${c.arrive_ms.p50} ms`,
        `the time between the PLC's output images as they reach the gateway (${c.arrive_ms.n} in this window): min ${c.arrive_ms.min}, p50 ${c.arrive_ms.p50}, p95 ${c.arrive_ms.p95}, max ${c.arrive_ms.max} ms. ` +
        `${Math.round(c.arrive_ms.short * 100)}% of the gaps are under a quarter of the median: images arriving back to back, in bursts. ` +
        "An even spacing near the PLC's scan: the PLC's TCP module sends each scan's image as it is handed over. A short min with a long max: it holds images and sends them together (the delay is in the module, not the program). Measured at the gateway, so its own scheduling adds a little") : null,
      (() => { const p = (c.peers || []).find((x) => x.writer); return p && p.reads > 50 ? num("frames per read", `${Math.round(100 * p.multi / p.reads)}% joined`,
        `of the ${p.reads} reads that brought frames from the PLC, ${p.multi} brought two or more at once (since it connected). Joined in one read: the PLC's TCP stack sent them in one segment (Nagle: a small segment is held until the previous one is acknowledged, and the acknowledgement waits for the gateway's next image) or they queued at the receiver. Near 0% while the arrival burst is high: the frames came as separate segments, close together`) : null; })(),
      c.arrive_ms && c.arrive_ms.n ? num("arrival burst", `${Math.round(c.arrive_ms.short * 100)}%`, "the share of output images that follow the previous one by less than a quarter of the median spacing: 0 is an even stream; a high share means the PLC's TCP module sends images together") : null,
      typeof out["debug/ping_skipped"] === "number" ? num("pings skipped", String(out["debug/ping_skipped"]), "indexes whose echo was never the newest one the program read (it reads only the newest image): matched from the history, counted here") : null,
      ploop !== null ? num("PLC's own loop", `${ploop.toFixed(1)} ms`, "the PLC's own measure: its output sent → the next input image back (debug/exchange_us). Not the scan period: see 'PLC scan period'") : null),
    h("div", { class: "gw-bar", title: "p50, split by stage" }, ...seg.map((x, i) => h("div", { class: "gw-seg", style: `width:${Math.max(1, x.ms / sum * 100)}%;background:${col[i % col.length]}`, title: `${x.k}: ${x.ms.toFixed(1)} ms (${x.how}): ${x.why}` }))),
    h("div", { class: "gw-legend" }, ...seg.map((x, i) => h("span", { title: x.why }, h("i", { style: `background:${col[i % col.length]}` }), `${x.k} ${x.ms.toFixed(1)} ms `, h("small", {}, x.how)))),
    advice ? h("div", { class: "hint gw-rtt-adv" }, advice) : null,
    rt.p95 > rt.p50 * 1.5 ? h("div", { class: "hint gw-rtt-adv" }, `The spread (p95 ${rt.p95}, max ${rt.max} ms) is jitter: PLCSIM runs on a Windows PC, so a scan can come late (the PLC's longest cycle is ${us("cycle_max_us") !== null ? us("cycle_max_us").toFixed(1) + " ms" : "in its debug device"}).`) : null);
}

// The problem counters of a channel, each with what it means, whether it is a real problem now, and what to do.
// A counter counts since the gateway started; "growing" is its change over the history (up to 3 minutes), so a count
// from a start-up or a restart (it stays) is told from one that keeps rising.
function gwGrowth(name, key) {
  const pts = FBG.hist.map(([t, s]) => { const ch = s.channels.find((x) => x.name === name); return ch ? [t, ch[key] || 0] : null; }).filter(Boolean);
  if (pts.length < 2) return { d: 0, s: 0 };
  return { d: pts[pts.length - 1][1] - pts[0][1], s: pts[pts.length - 1][0] - pts[0][0] };
}
const GW_PROBLEMS = {
  dropped: {
    what: "An input image was replaced by a newer one before the client's socket took it (latest wins: a slow client reads the newest, never a queue).",
    judge: (c, g) => {
      const sent = Math.max(1, (c.in_hz || 0) * g.s), share = g.d / sent;
      if (c.ping_ms && c.ping_ms.echo_now) return ["design", "the echo's extra images share the newest-image slot"];
      if (c.in_hz > 0 && c.out_hz > 0 && c.in_hz > c.out_hz * 1.05) return ["design", `images come at ${c.in_hz}/s, the client scans ${c.out_hz}/s: newest wins`];
      if (g.d === 0) return ["ok", "not growing: a one-off, usually the first seconds after the client connected, or one stall (a late scan, the network)."];
      if (share < 0.01) return ["ok", `${g.d} in ${Math.round(g.s)} s (${(share * 100).toFixed(2)}% of the images): harmless, a late scan now and then.`];
      return ["bad", `${g.d} in ${Math.round(g.s)} s (${(share * 100).toFixed(1)}% of the images): the client or the path to it cannot keep up.`];
    },
    steps: ["Watch it for a minute: does it keep rising? If not, ignore it.",
      "A PLC reads the newest image each scan (about 1 of every 2.5 at 10 ms), so the image rate being higher than the scan rate is not a problem; only a rising drop count is.",
      "Rising: look at the link pill (the studio's own path) and the PLC's 'longest cycle' (a scan that long stalls the reads); ping the PLC's address for gaps.",
      "Still rising with a clean link: the client's socket is not read (a program that does not call Receive each scan)."] },
  refused: {
    what: "An output image was not taken: the client has not passed the layout check, or another client is already the channel's writer.",
    judge: (c, g) => g.d > 0 ? ["bad", "still happening: the client keeps writing images the gateway refuses" + (c.refuse_why ? ` — ${c.refuse_why}` : ".")] : ["warn", "it happened before (a client wrote before its layout check, or two clients wrote); not now."],
    steps: ["The verdict line says whether the layout matches; a mismatch shows the fingerprints of both sides.", "Two writers: only one client may write a channel; stop the other (a test client left running, a second PLC).", "The gateway's log (Tasks tab) names the refusing client and why."] },
  rejected: {
    what: "An output image of the wrong size for the channel's layout.",
    judge: (c, g) => g.d > 0 ? ["bad", "still happening: the client's image is not the layout's size."] : ["warn", "it happened before (an older build of the client, or a skipped layout check); not now."],
    steps: ["The PLC was built from another layout: regenerate the PLC code from the channel's config, rebuild, load.", "Restart the gateway if the config changed after it started (↻ Restart all): its layout is the one in memory.", "Compare the outputs size under 'Outputs (from the PLC)' with the PLC's OUTPUTS_SIZE."] },
  watchdog: {
    what: "The channel's writer went silent for longer than the watchdog: the outputs went to the safe state (conveyors and sources stopped).",
    judge: (c, g) => g.d > 0 ? ["bad", "tripped just now: the PLC stopped writing for longer than the watchdog."] : ["warn", "it tripped before; not now."],
    steps: ["PLC in STOP, or its task blocked (a 'longest cycle' of seconds, an overrun count in dbg1).", "The watchdog (s) is shorter than the PLC's write interval: it must be well above the client cycle and the longest cycle.", "Network cut between the PLC and the gateway: ping, the portproxy and firewall rule."] },
  left: {
    what: "The channel's writer disconnected: the outputs went to the safe state, as when a client stops.",
    judge: (c, g) => g.d > 0 ? ["warn", "the writer disconnected just now: a PLC restart or a lost link."] : ["ok", "a client left earlier (a restart, a PLC stop): expected when you reload the PLC."],
    steps: ["Expected at a PLC download, STOP or a gateway restart.", "Unexpected: the PLC's 'fault' and 'state' (debug device) say why the link fell (NoConnection, InputTimeout); the PLC's TCP client reconnects by itself after a few seconds."] },
};
// dropped images are normal when the images come faster than the client scans (it reads the newest, never a queue):
// not a problem, so it is not counted in the problems tile
function gwByDesign(c, k) { return k === "dropped" && GW_PROBLEMS.dropped.judge(c, gwGrowth(c.name, k))[0] === "design"; }
function gwProblems(c) {
  const rows = Object.keys(GW_PROBLEMS).filter((k) => gwCount(c, k)).map((k) => {
    const d = GW_PROBLEMS[k], g = gwGrowth(c.name, k), [level, verdict] = d.judge(c, g);
    return { k, n: gwCount(c, k), level, verdict, d, g };
  });
  if (!rows.length) return null;
  const worst = rows.some((x) => x.level === "bad") ? "bad" : rows.some((x) => x.level === "warn") ? "warn" : "ok";   // "design" counts as ok
  const key = `${c.name}:problems`;
  const pill = (l) => h("span", { class: `pill ${l === "ok" || l === "design" ? "good" : l}` }, l === "ok" ? "fine" : l === "design" ? "by design" : l === "bad" ? "real" : "seen");
  const clear = h("button", { class: "mini", title: "count the problems from now on (the counters themselves keep counting since the gateway started); what grows again shows up again",
    onclick: (e) => {
      e.preventDefault(); e.stopPropagation();
      for (const k of Object.keys(GW_PROBLEMS)) FBG.base[`${c.name}:${k}`] = c[k] || 0;
      try { sessionStorage.setItem("ws.gwBase", JSON.stringify(FBG.base)); } catch (err) { /* private mode */ }
      FBG.sig = ""; fbGatewayRender();
    } }, "Clear");
  // the user's own open / closed wins over the automatic "open when real" (a click on the summary comes before the toggle)
  const det = h("details", { class: "gw-io gw-problems" },
    h("summary", { onclick: () => FBG.pref.set(key, !det.open) }, h("b", {}, "Problems "), pill(worst), h("span", { class: "hint" }, ` ${rows.map((x) => `${x.k} ${x.n}`).join(" · ")} `), clear),
    h("table", { class: "gw-ptable gw-compact" },
      h("tbody", {}, ...rows.map((x) => h("tr", { class: `gw-p-${x.level}`, title: x.d.what },
        h("td", {}, h("b", {}, x.k)), h("td", { class: "mono" }, String(x.n)), h("td", {}, pill(x.level)),
        h("td", {}, x.verdict,
          // the steps only for a counter that is not fine (a row stays one line otherwise); the meaning is the row's tooltip
          x.level === "ok" || x.level === "design" ? null : h("details", { class: "gw-steps" }, h("summary", {}, "what to check"), h("ol", {}, ...x.d.steps.map((t) => h("li", {}, t))))))))));
  det.open = FBG.pref.has(key) ? FBG.pref.get(key) : worst === "bad";
  return det;
}
function gwChannel(c, r, stale) {
  const rt = c.rtt_ms, v = gwVerdict(c, r, stale), peer = c.peers.find((p) => p.writer);
  const lay = c.layout || {}, io = c.io || {};
  const fmtLay = (x) => x ? `${x.bytes} B · ${x.fields} fields · ${x.fingerprint}` : "no layout yet";
  const issues = [["dropped", gwCount(c, "dropped"), "frames a slow client did not get (a newer one replaced them)"], ["refused", gwCount(c, "refused"), "output images refused: no layout check yet, or another writer"],
    ["rejected", gwCount(c, "rejected"), "output images of the wrong size"], ["watchdog", gwCount(c, "watchdog"), "trips: the writer went silent past the watchdog (the outputs went to the safe state)"],
    ["left", gwCount(c, "left"), "the writer disconnected: the outputs went to the safe state (as when a client stops)"]].filter(([k, n]) => n && !gwByDesign(c, k));
  return h("div", { class: "gw-chan" },
    h("div", { class: "gw-head" }, h("b", {}, `${c.name} :${c.port}`),
      h("span", { class: `pill ${c.clients ? "good" : "neutral"}` }, c.clients ? `${c.clients} client${c.clients > 1 ? "s" : ""}` : "no client"),
      peer ? h("span", { class: "hint mono" }, `writer ${peer.address}`) : null,
      h("span", { class: `pill ${v.level === "good" ? "good" : v.level === "bad" ? "bad" : v.level === "warn" ? "warn" : "neutral"}` }, v.tag || (v.level === "good" ? "steady" : v.level === "wait" ? "waiting" : v.level === "bad" ? "problem" : "slow"))),
    h("div", { class: "gw-tiles" },
      gwTile("to the client", `${c.in_hz} /s`, "input images sent to the clients a second: the simulation's scan rate"),
      gwTile("from the client", `${c.out_hz} /s`, "output images taken a second: how often the client writes; the client's own cycle"),
      gwTile("client cycle", c.out_hz > 0 ? `${(1000 / c.out_hz).toFixed(1)} ms` : "–", "1000 / output images a second: the time between the client's writes"),
      gwTile("round trip", rt.n ? `${rt.p50} / ${rt.p95} / ${rt.max} ms` : "–", "p50 / p95 / max: an input image sent → the output image that answers it (the client's clock/ack_ns)", rt.p95 > 20 || rt.max > 50 ? "warn" : ""),
      gwTile("newest output", c.writer === null || c.out_age_ms === null ? "–" : `${c.out_age_ms} ms ago`, "age of the newest output image", c.writer !== null && c.out_age_ms > 200 ? "warn" : ""),
      gwTile("problems", issues.length ? issues.map(([k, n]) => `${k} ${n}`).join(" · ") : "none", issues.map(([k, , t]) => `${k}: ${t}`).join("\n") || "no frame dropped, refused or rejected; no watchdog trip", issues.length ? "warn" : "")),
    h("div", { class: `gw-verdict ${v.level}` }, v.text),
    gwRtt(c, r, io),
    gwProblems(c),
    gwDebug(io.outputs),
    gwIo("Inputs (to the PLC)", fmtLay(lay.inputs), io.inputs, `${c.name}:in`),
    gwIo("Outputs (from the PLC)", fmtLay(lay.outputs), io.outputs, `${c.name}:out`));
}
function fbGatewayPoll(on) {   // the history for the charts, while the tab shows and the gateway runs
  if (!on || S.tab !== "fieldbus") { clearInterval(FBG.timer); FBG.timer = null; return; }
  if (FBG.timer) return;
  const pull = async () => {
    if (S.tab !== "fieldbus") { clearInterval(FBG.timer); FBG.timer = null; return; }
    const r = await fetch("/api/nodes_stats", { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ name: "gateway", since: FBG.since }) }).then((x) => x.json()).catch(() => null);
    if (!r || r.ok === false) return;
    for (const x of r.history) FBG.hist.push(x);
    if (r.history.length) FBG.since = r.history[r.history.length - 1][0];
    const cut = Date.now() / 1000 - 180;
    while (FBG.hist.length && FBG.hist[0][0] < cut) FBG.hist.shift();
    fbGatewayCharts();
  };
  pull();
  FBG.timer = setInterval(pull, 1000);
}
function fbGatewayCharts() {
  const names = [...new Set(FBG.hist.flatMap(([, s]) => s.channels.map((c) => c.name)))];
  const draw = (id, pick, unit) => {
    const c = $(id);
    if (!c) return;
    const W = c.clientWidth || 300, H = c.clientHeight || 70, dpr = window.devicePixelRatio || 1;
    c.width = W * dpr; c.height = H * dpr;
    const g = c.getContext("2d"); g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, W, H);
    const t1 = Date.now() / 1000, t0 = t1 - 180;
    let ymax = 0;
    for (const [, s] of FBG.hist) for (const ch of s.channels) { const v = pick(ch); if (v !== null && v > ymax) ymax = v; }
    ymax = ymax > 0 ? ymax * 1.15 : 1;
    g.strokeStyle = "#eef0f3"; g.lineWidth = 1;
    for (let k = 1; k < 4; k++) { const y = H - (k / 4) * (H - 12); g.beginPath(); g.moveTo(0, y); g.lineTo(W, y); g.stroke(); }
    g.fillStyle = "#64748b"; g.font = "10px ui-sans-serif, system-ui"; g.fillText(`${ymax.toFixed(ymax < 10 ? 1 : 0)} ${unit}`, 4, 10);
    names.forEach((name, k) => {
      g.strokeStyle = GW_COLORS[k % GW_COLORS.length]; g.lineWidth = 2; g.beginPath();
      let on = false;
      for (const [t, s] of FBG.hist) {
        const ch = s.channels.find((x) => x.name === name), v = ch ? pick(ch) : null;
        if (v === null) { on = false; continue; }
        const x = ((t - t0) / 180) * W, y = H - (v / ymax) * (H - 12);
        on ? g.lineTo(x, y) : g.moveTo(x, y); on = true;
      }
      g.stroke();
      g.fillStyle = GW_COLORS[k % GW_COLORS.length]; g.fillText(name, W - 60, 10 + 11 * k);
    });
  };
  draw("#fb-gw-c1", (ch) => ch.out_hz, "/s");
  draw("#fb-gw-c2", (ch) => ch.rtt_ms.p95, "ms");
  draw("#fb-gw-c3", (ch) => { const v = ch.io && ch.io.outputs && ch.io.outputs["debug/cycle_us"]; return typeof v === "number" ? v / 1000 : null; }, "ms");
}

function wireFieldbus() {
  $("#fb-write").addEventListener("click", async () => {
    const name = prompt("A config of every signal of the line, beside the project, as", "fieldbus_all.yaml");
    if (name) await act("fieldbus_write_config", { name });
  });
  $("#fb-search").addEventListener("input", renderFieldbusSignals);
  $("#fb-only").addEventListener("change", renderFieldbusSignals);
  $$("#fb-scope button").forEach((b) => b.addEventListener("click", () => { FB.scope = b.dataset.s; renderFieldbusSignals(); }));
  $$("#fb-type button").forEach((b) => b.addEventListener("click", () => { FB.type = b.dataset.t; renderFieldbusSignals(); }));
  $("#fb-line").addEventListener("change", (e) => { FB.line = e.target.value; renderFieldbusSignals(); });
  window.addEventListener("beforeunload", (e) => { if (FB.dirty) { e.preventDefault(); e.returnValue = ""; } });
  // the inner controller's log comes with the line's state
  const _lineLive = lineLive;
  lineLive = function (L) { _lineLive(L); if (S.tab === "fieldbus") renderFieldbusLive(); };  // eslint-disable-line no-global-assign
}

wireFieldbus();
if (st()) renderFieldbus();
