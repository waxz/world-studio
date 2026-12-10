// World Studio: the Fieldbus tab (worldstudio/fieldbus.py, robotnode/fieldbus/editor.py). The project's line on a PLC's
// fieldbus: its channels (a TCP port of the gateway each) edited here — a channel's port, node, watchdog and PLC
// stand-in program, and the line's signals it reads (inputs) and writes (outputs), picked device by device — checked
// as you go (the images' sizes, layouts and IEC addresses, the findings), saved as the config beside the project with
// the project's line: fieldbus: to match; the PLC's side generated (SIMATIC AX structured text, AxUnit tests) from what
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
      d.fields.sort((a, b) => order.indexOf(a.src || a.name) - order.indexOf(b.src || b.name));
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
      parts.push(h("div", { class: "fb-dev-body" }, ...body));
    }
    const group = lineOf.get(dev.id) || "other";
    if (group !== lastGroup) { lastGroup = group; rows.push(h("div", { class: "grp-head" }, h("span", {}, group))); }
    rows.push(h("div", { class: "fb-dev" + (dev.id === sel ? " selected" : "") }, ...parts));
  }
  box.replaceChildren(...(rows.length ? rows : [h("div", { class: "hint" }, FB.scope === "selected" && !sel ? "Choose a device in Explore, the 3D view or the plan." : "No device matches.")]));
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
      h("input", { class: "text", type: "text", value: FB.ns[ch.name] || "", placeholder: `namespace (Fieldbus.${ch.name})`, style: "width:170px",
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
  const { g, clients } = fbGatewayNodes(N);
  $("#fb-gw").classList.toggle("hidden", !g && !clients.length);
  if (!g) { box.replaceChildren(); return; }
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
        h("div", { class: "gw-chart" }, h("div", { class: "hint" }, "round trip p95 (ms), per channel: an input image out → the output that answers it"), h("canvas", { id: "fb-gw-c2" }))),
      perf ? h("div", { class: "hint", style: "margin-top:6px" }, "performance log (CSV, a row a channel a second): ", h("span", { class: "mono" }, perf)) : null);
  }
  const r = g.running ? g.stats : null, tbl = $("#fb-gw-table");
  if (!r) {
    tbl.replaceChildren(h("div", { class: "hint" }, g.running ? "starting: no performance line yet" : "not running: ▶ Start gateway (its port(s) open, the simulation's images to its clients)"));
  } else {
    const td = (v, cls = "") => h("td", { class: cls }, v === null || v === undefined ? "–" : String(v));
    const rows = [];
    for (const c of r.channels) {
      const rt = c.rtt_ms;
      rows.push(h("tr", {}, td(`${c.name} :${c.port}`), td(c.clients, c.clients ? "" : "warn"), td(c.writer ?? "–"),
        td(c.in_hz), td(c.out_hz), td(rt.n ? `${rt.p50} / ${rt.p95} / ${rt.max}` : null, rt.p95 > 20 || rt.max > 50 ? "warn" : ""),
        td(c.out_age_ms === null ? null : c.writer === null ? "–" : c.out_age_ms, c.writer !== null && c.out_age_ms > 200 ? "warn" : ""),
        td(c.dropped, c.dropped ? "warn" : ""), td(c.refused, c.refused ? "warn" : ""), td(c.rejected, c.rejected ? "warn" : ""),
        td(c.watchdog, c.watchdog ? "bad" : ""), td(c.left)));
      if (c.peers.length) rows.push(h("tr", {}, h("td", { colspan: 11, class: "gw-peers" },
        c.peers.map((p) => `client ${p.id} ${p.address}${p.writer ? " ★ writes" : ""}${p.checked ? "" : " (layout not checked)"} · sent ${p.sent} · received ${p.received}${p.dropped ? ` · dropped ${p.dropped}` : ""}`).join("   "))));
    }
    tbl.replaceChildren(h("div", { class: "hint" }, `the simulation: ${r.sim_hz} images/s${r.sim_t_s !== null ? ` · t ${r.sim_t_s.toFixed(1)} s` : ""}${r.layout ? "" : " · no layout from it yet (is the line running?)"} · up ${Math.round(r.uptime_s)} s`),
      h("div", { class: "gw-scroll" }, h("table", { class: "gw-table" }, h("tr", {}, ...[["channel", "its name and port"], ["clients", "connected"], ["writer", "the client whose outputs it takes"],
        ["in /s", "input images sent to the clients a second"], ["out /s", "output images taken a second"], ["round trip ms", "p50 / p95 / max: an input image sent → the output image that answers it"],
        ["out age", "ms since the newest output image"], ["dropped", "frames a slow client did not get (a newer one replaced them)"], ["refused", "output images refused: no layout check, another writer"],
        ["rejected", "output images of the wrong size"], ["watchdog", "trips: its writer silent past the watchdog (the outputs to the safe state)"], ["left", "its writer disconnected: the outputs to the safe state (as when a client stops)"]].map(([x, t]) => h("th", { title: t }, x))), ...rows)));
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
