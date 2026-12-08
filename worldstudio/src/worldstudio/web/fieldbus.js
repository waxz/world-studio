// World Studio: the Fieldbus tab (worldstudio/fieldbus.py). The project's line on a PLC's fieldbus: each channel of
// its config (a TCP port of the gateway) with every field of its input and output images, the config checked against
// the line, the PLC's side generated (SIMATIC AX structured text, AxUnit tests) and the I/O map; the inner controller's
// log from the line's state.
"use strict";

const fbState = () => st() && st().fieldbus;

function fbDownload(name, text, type = "text/plain") {
  const a = h("a", { href: URL.createObjectURL(new Blob([text], { type })), download: name });
  a.click();
}

function fbTable(side, img) {
  if (!img) return h("div", { class: "hint" }, `${side}: the line's whole image`);
  return h("div", {},
    h("div", { class: "section-title" }, `${side === "inputs" ? "inputs: the line -> the PLC" : "outputs: the PLC -> the line"} `,
      h("span", { class: "hint" }, `${img.size} bytes · layout ${img.fingerprint}`)),
    h("table", { class: "t" }, h("tr", {}, ...["offset", "address", "type", "field"].map((x) => h("th", {}, x))),
      ...img.fields.map((f) => h("tr", {}, h("td", { class: "mono" }, f.bit === null ? `${f.byte}` : `${f.byte}.${f.bit}`),
        h("td", { class: "mono" }, f.address), h("td", { class: "mono" }, f.type), h("td", { class: "mono" }, f.path)))));
}

function renderFieldbus() {
  const F = fbState();
  if (!F) return;
  if (!F.line) {
    $("#fb-head").replaceChildren(h("div", { class: "hint" }, "no line in the project (line:): the fieldbus is the line's"));
    $("#fb-channels").replaceChildren();
    return;
  }
  $("#fb-head").replaceChildren(
    F.config ? kv(["config", F.config], ["channels", F.channels.map((c) => `${c.name} :${c.port}`).join(", ") || "–"],
      ["the line", F.whole ? `${F.whole.devices} devices · its whole image ${F.whole.inputs} B in, ${F.whole.outputs} B out` : "–"])
      : h("div", { class: "hint" }, "no fieldbus config: line: fieldbus: config: <file> in the project (Write the whole line's config, then cut it down)"),
    F.error ? h("div", { class: "issue error" }, h("b", {}, "config"), F.error) : null);
  $("#fb-issues").replaceChildren(...F.issues.map(([lvl, where, text]) => h("div", { class: `issue ${lvl === "error" ? "error" : lvl === "warn" ? "warning" : "info"}` }, h("b", {}, where), text)));
  const sig = JSON.stringify(F.channels);
  if ($("#fb-channels").dataset.sig !== sig) {
    $("#fb-channels").dataset.sig = sig;
    $("#fb-channels").replaceChildren(...F.channels.map((c) => h("div", { class: "card" },
      h("div", { class: "card-title" }, `Channel ${c.name} `, h("span", { class: "hint" }, `${c.host}:${c.port} · node ${c.node} · ${c.endian} · watchdog ${c.watchdog} s`)),
      h("div", { class: "row-actions" },
        h("span", { class: "pill " + (c.program ? "good" : "neutral") }, c.program ? `PLC stand-in: ${c.program}` : "your PLC connects to the port"),
        h("input", { class: "text", type: "text", placeholder: `namespace (Fieldbus.${c.name})`, "data-ns": c.name, style: "width:170px" }),
        h("button", { class: "btn small primary", title: "the channel's STRUCTs, DeserializeFromBytes / SerializeToBytes, FieldbusContract (SIMATIC AX)",
          onclick: () => fbGenerate(c.name, "ax") }, "Structured text (.st)"),
        h("button", { class: "btn small", title: "AxUnit tests: the gateway's bytes read as sample values, sample outputs serialize to its bytes",
          onclick: () => fbGenerate(c.name, "ax_tests") }, "Tests (_test.st)")),
      fbTable("inputs", c.inputs), fbTable("outputs", c.outputs))));
  }
  renderFieldbusLive();
}

function renderFieldbusLive() {
  const L = st().line, c = L && (L.controllers || []).find((x) => x.file.endsWith("inner.py"));
  $("#fb-log").replaceChildren(!L || !L.up ? h("div", { class: "hint" }, "the line is not running (robotnode line, or cell)")
    : !c ? h("div", { class: "hint" }, "the line runs without its fieldbus (line: fieldbus: in the project)")
      : h("div", {}, h("div", { class: "tp-run" }, h("span", { class: "pill " + (c.error ? "bad" : "good") }, c.error ? "error" : `running · ${c.steps} scans`)),
        c.error ? h("div", { class: "issue error" }, h("b", {}, "error"), c.error) : null,
        (c.log || []).length ? h("div", { class: "ln-log" }, ...c.log.map((x) => h("div", {}, `${Number(x.t).toFixed(2)} ${x.level}: ${x.text}`))) : h("div", { class: "hint" }, "no log yet")));
  const tc = $("#tab-fb"), up = !!(c && L.up && !c.error);
  tc.textContent = up ? "●" : ""; tc.className = "count" + (up ? " ok" : "");
}

async function fbGenerate(channel, generator) {
  const ns = (document.querySelector(`[data-ns="${CSS.escape(channel)}"]`) || {}).value || "";
  const r = await act("fieldbus_generate", { channel, generator, namespace: ns });
  if (r.ok) { fbDownload(r.name, r.text); toast("info", `${r.name}: ${r.text.split("\n").length} lines`); }
}

function wireFieldbus() {
  $("#fb-report").addEventListener("click", async () => {
    const r = await act("fieldbus_report");
    if (r.ok) window.open(URL.createObjectURL(new Blob([r.html], { type: "text/html" })), "_blank");
  });
  $("#fb-write").addEventListener("click", async () => {
    const name = prompt("A config of every signal of the line, beside the project, as", "fieldbus_all.yaml");
    if (name) await act("fieldbus_write_config", { name });
  });
  // the inner controller's log comes with the line's state
  const _lineLive = lineLive;
  lineLive = function (L) { _lineLive(L); if (S.tab === "fieldbus") renderFieldbusLive(); };  // eslint-disable-line no-global-assign
}

wireFieldbus();
if (st()) renderFieldbus();
