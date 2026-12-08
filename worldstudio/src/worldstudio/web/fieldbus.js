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
  for (const dev of FB.data.devices) {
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
    rows.push(h("div", { class: "fb-dev" }, ...parts));
  }
  box.replaceChildren(...(rows.length ? rows : [h("div", { class: "hint" }, "No device matches.")]));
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
      h("select", { title: "the generator", onchange: (e) => { FB.gen = e.target.value; renderFieldbusOut(); } },
        ...gens.map((x) => h("option", { value: x.id, selected: x.id === g.id }, x.label))),
      h("input", { class: "text", type: "text", value: FB.ns[ch.name] || "", placeholder: `namespace (Fieldbus.${ch.name})`, style: "width:170px",
        onchange: (e) => { FB.ns[ch.name] = e.target.value.trim(); } }),
      h("button", { class: "btn small", disabled: bad, title: "the code of what is here (saved or not)", onclick: () => fbGenerate(ch.name, g.id) }, `Download ${ch.name}${g.suffix}`)) : null,
    ch && g ? h("div", { class: "hint" }, g.description) : null);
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

async function fbGenerate(channel, generator) {
  const r = await act("fieldbus_generate", { channel, generator, namespace: FB.ns[channel] || "", model: FB.model, file: FB.file });
  if (r.ok) { fbDownload(r.name, r.text); toast("info", `${r.name}: ${r.text.split("\n").length} lines`); }
}

function wireFieldbus() {
  $("#fb-write").addEventListener("click", async () => {
    const name = prompt("A config of every signal of the line, beside the project, as", "fieldbus_all.yaml");
    if (name) await act("fieldbus_write_config", { name });
  });
  $("#fb-search").addEventListener("input", renderFieldbusSignals);
  $("#fb-only").addEventListener("change", renderFieldbusSignals);
  window.addEventListener("beforeunload", (e) => { if (FB.dirty) { e.preventDefault(); e.returnValue = ""; } });
  // the inner controller's log comes with the line's state
  const _lineLive = lineLive;
  lineLive = function (L) { _lineLive(L); if (S.tab === "fieldbus") renderFieldbusLive(); };  // eslint-disable-line no-global-assign
}

wireFieldbus();
if (st()) renderFieldbus();
