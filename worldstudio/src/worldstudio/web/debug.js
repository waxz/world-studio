// The debug panel: what went wrong, kept (a toast is gone in seconds): the nodes' fatal lines (a traceback, a topic another publisher
// owns, a node that died), the actions the server refused or failed, the page's own script errors. Server side: worldstudio/debug.py.
const DBG = { open: false, since: 0, items: [], tails: {}, count: 0, timer: null };

function dbgCount(n) {   // the live event's count of errors: the badge on the button; the panel refreshes when it changes
  n = n || 0;
  const el = $("#dbg-n");
  el.textContent = n > 99 ? "99+" : String(n);
  el.classList.toggle("hidden", !n);
  $("#btn-debug").classList.toggle("alert", n > 0);
  if (n !== DBG.count) { DBG.count = n; if (DBG.open) dbgLoad(); }
}

async function dbgLoad() {
  const r = await fetch("/api/debug_list", { method: "POST", headers: { "Content-Type": "application/json" }, body: "{}" }).then((x) => x.json()).catch(() => null);
  if (!r || r.ok === false) return;
  DBG.items = r.problems; DBG.tails = r.tails || {};
  dbgRender();
}

function dbgText() {   // everything, as one text to paste into an issue
  const t = (x) => new Date(x * 1000).toLocaleTimeString();
  return DBG.items.map((p) => `[${t(p.t)}] ${p.level} ${p.source}${p.n > 1 ? ` (x${p.n})` : ""}: ${p.text}\n${p.detail || ""}${p.hint ? `\n-> ${p.hint}` : ""}`).join("\n\n")
    + "\n\n" + Object.entries(DBG.tails).map(([n, l]) => `--- node ${n}, last lines ---\n${l.join("\n")}`).join("\n\n");
}

function dbgRender() {
  const host = $("#dbg-body");
  if (!host) return;
  const t = (x) => new Date(x * 1000).toLocaleTimeString();
  const items = [...DBG.items].reverse().map((p) => h("div", { class: `dbg-item ${p.level}` },
    h("div", { class: "dbg-head" }, h("b", {}, p.source), h("span", { class: "dbg-t" }, t(p.t) + (p.n > 1 ? ` · ×${p.n}` : ""))),
    h("div", { class: "dbg-text" }, p.text),
    ...(p.hint ? [h("div", { class: "dbg-hint" }, "What to do: " + p.hint)] : []),
    ...(p.detail && p.detail !== p.text ? [h("details", {}, h("summary", {}, "details"), h("pre", {}, p.detail))] : [])));
  const tails = Object.entries(DBG.tails).map(([n, l]) => h("details", {}, h("summary", {}, `node ${n}: last lines`), h("pre", {}, l.join("\n") || "(no output yet)")));
  host.replaceChildren(...(items.length ? items : [h("div", { class: "hint" }, "Nothing has gone wrong since the studio started (or since you cleared this).")]),
    h("div", { class: "dbg-sub" }, "The nodes' output"), ...(tails.length ? tails : [h("div", { class: "hint" }, "no nodes")]));
}

function dbgToggle(on) {
  DBG.open = on === undefined ? !DBG.open : on;
  $("#dbg-panel").classList.toggle("hidden", !DBG.open);
  if (DBG.open) dbgLoad();
}

{
  const panel = h("div", { id: "dbg-panel", class: "dbg-panel hidden" },
    h("div", { class: "dbg-bar" }, h("b", {}, "Debug"), h("span", { class: "hint" }, "fatal errors and refused actions, kept here"),
      h("button", { class: "btn small", style: "margin-left:auto", onclick: () => navigator.clipboard && navigator.clipboard.writeText(dbgText()).then(() => toast("info", "copied")) }, "Copy all"),
      h("button", { class: "btn small", onclick: async () => { await act("debug_clear"); dbgLoad(); } }, "Clear"),
      h("button", { class: "btn small ghost", onclick: () => dbgToggle(false) }, "✕")),
    h("div", { id: "dbg-body", class: "dbg-bodyc" }));
  document.body.append(panel);
  $("#btn-debug").onclick = () => dbgToggle();
  const report = (text, detail) => fetch("/api/debug_report", { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ text, detail }) }).catch(() => {});
  window.addEventListener("error", (e) => report(`${e.message} (${(e.filename || "").split("/").pop()}:${e.lineno})`, e.error && e.error.stack));
  window.addEventListener("unhandledrejection", (e) => report(`unhandled: ${e.reason && e.reason.message || e.reason}`, e.reason && e.reason.stack));
}
