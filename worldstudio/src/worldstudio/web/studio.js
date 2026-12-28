// World Studio: the workspace (worldstudio/studio.py, workspace.py, nodes.py). The project's name in the top bar
// opens the switcher: the workspace's projects (search, open one, make a new one). Opening a project reloads the page
// on it, and the studio starts its nodes (the cell or the runners, the line, the fieldbus, the controllers) and stops
// the last project's. ▶ Run (the nodes that autostart), ■ Stop (all) and the nodes' count (click: each node: ▶ or ■ on
// its own, whether it autostarts (kept in the project's nodes:), its output) in the top bar; the TCP indicator (the
// fieldbus gateway's performance: clients, images a second, the round trip; click: the Fieldbus tab).
"use strict";

const SW = { projects: [], current: null, workspaces: [] };

async function swOpen() {
  if (!st() || !st().studio) { toast("info", "the studio was started on robot configs, not a workspace: no projects to switch to"); return; }
  const r = await act("workspace_list");
  if (!r.ok) return;
  Object.assign(SW, { projects: r.projects, current: r.current, workspaces: r.workspaces });
  $("#switcher").classList.remove("hidden");
  $("#sw-search").value = "";
  $("#sw-search").focus();
  swRender();
}

function swRender() {
  const q = ($("#sw-search").value || "").trim().toLowerCase();
  $("#sw-ws").textContent = `workspace ${SW.workspaces.join(", ")}: ${SW.projects.length} project${SW.projects.length === 1 ? "" : "s"}`;
  const rows = SW.projects.filter((p) => !q || p.name.toLowerCase().includes(q) || p.rel.toLowerCase().includes(q));
  $("#sw-list").replaceChildren(...(rows.length ? rows.map((p) => {
    const what = [`${p.robots} robot${p.robots === 1 ? "" : "s"}`, `${p.assets} assets`, p.line ? "a line" : null, p.cell ? "a cell" : null].filter(Boolean).join(" · ");
    const sims = p.simulators || [], bad = sims.filter((s) => !s.ok);
    return h("div", { class: "sw-row" + (p.path === SW.current ? " on" : "") + (bad.length ? " bad" : ""), title: bad.length ? bad.map((s) => s.help).join(" ") : p.description || p.path,
      onclick: () => (bad.length ? toast("error", `${p.name} needs ${bad.map((s) => s.name).join(", ")}, which is not available here. ${bad.map((s) => s.help).join(" ")}`) : swGo(p.path)) },
      h("span", { class: "sw-name" }, p.name, ...sims.map((s) => h("span", { class: "sw-sim" + (s.ok ? "" : " bad"), title: s.ok ? `runs in ${s.name}` : s.help }, (s.ok ? "" : "✕ ") + s.name))),
      h("span", { class: "sw-meta" }, p.error ? "⚠ " + p.error : what),
      h("span", { class: "sw-rel" }, p.rel), h("span", { class: "sw-meta" }, p.path === SW.current ? "open" : new Date(p.modified * 1000).toLocaleDateString()),
      ...(bad.length ? [h("span", { class: "sw-help" }, "Not opened: " + bad.map((s) => s.help).join(" "))] : []));
  }) : [h("div", { class: "hint" }, "No project matches.")]));
}

async function swGo(path) {
  if (path === SW.current) { $("#switcher").classList.add("hidden"); return; }
  if (st().project.dirty && !confirm("The project has unsaved changes. Open another project anyway (they are lost)?")) return;
  toast("info", "opening…");
  S.opening = true;  // (the server's reload event: this page reloads itself)
  const r = await act("workspace_open", { path });
  if (r.ok) location.reload(); else S.opening = false;
}

async function swNew() {
  const name = $("#sw-new").value.trim();
  if (!name) { $("#sw-new").focus(); return; }
  if (st().project.dirty && !confirm("The project has unsaved changes. Make and open a new project anyway?")) return;
  S.opening = true;
  const r = await act("workspace_new", { name });
  if (r.ok) location.reload(); else S.opening = false;
}

// ---------- the project's nodes ----------
function renderStudio() {
  const S_ = st() && st().studio;
  $("#studio-run").classList.toggle("hidden", !S_);
  if (S_) renderNodes(S_.nodes);
}

function renderNodes(N) {
  if (!N) return;
  const pill = $("#nodes-pill"), all = N.nodes.length, up = N.running;
  pill.textContent = all ? `nodes ${up}/${all}` : "no nodes";
  const autoUp = N.nodes.filter((n) => n.auto).every((n) => n.running);
  pill.className = "btn small ghost " + (!all ? "" : autoUp && up ? "ok" : up ? "warn" : "");
  pill.title = N.nodes.map((n) => `${n.name}: ${n.running ? "running" : n.error || (n.code !== null ? `ended (${n.code})` : "not started")}`).join("\n")
    || "the project's nodes: none running";
  if (!$("#nodes-panel").classList.contains("hidden")) nodesList(N);
  if (S.tab === "tasks") tkNodes(N);
  restartNote(N);
  tcpIndicator(N);
  if (typeof projectLive === "function") projectLive(N);
  if (typeof fbGatewayRender === "function" && S.tab === "fieldbus") fbGatewayRender(N);
}

// ---------- restart needed: a file a running node read has changed since it started ----------
const RESTART = { sig: "" };
function restartNote(N) {
  const btn = $("#restart-note"), files = N.stale || [], sig = files.join("|");
  btn.classList.toggle("hidden", !files.length);
  if (!files.length) { RESTART.sig = ""; return; }
  const who = (N.restart || []).join(", ");
  btn.textContent = `↻ restart needed: ${files.join(", ")}`;
  btn.title = `${files.join(", ")} changed since ${who} started: they run with the old one. Click: restart all the nodes.`;
  if (sig !== RESTART.sig) {                       // said once when it appears (and again when other files changed)
    RESTART.sig = sig;
    toast("info", `restart needed: ${files.join(", ")} changed (${who} run the old one) - ↻ Restart all`);
  }
}
async function restartAll() {
  const N = (S.live && S.live.nodes) || (st() && st().studio && st().studio.nodes) || { nodes: [] };
  const running = N.nodes.filter((n) => n.running).length;
  if (running && !confirm(`Restart all ${running} running nodes (the simulation, the line, the gateway, the PLCs, the controllers)? A PLC connected over TCP reconnects by itself.`)) return;
  const r = await act("nodes_restart");
  if (r.ok) toast("ok", `restarted: ${r.nodes.join(", ") || "nothing to start"}`);
}

// ---------- the TCP indicator: the gateway's [stats] ----------
const TCP = { trips: null, tripAt: 0, refused: null, refusedAt: 0 };
function tcpHealth(N) {   // {level: off | wait | good | warn | bad, text, title}
  const g = N && N.nodes.find((n) => n.name === "gateway");
  if (!g) return null;
  if (!g.running) return { level: g.auto ? "bad" : "off", text: "TCP off", title: g.auto ? "the fieldbus gateway is not running (it autostarts: ▶ Run, or its ▶ in the nodes' list)" : "the fieldbus gateway is not running (started by hand)" };
  const r = g.stats;
  if (!r) return { level: "wait", text: "TCP …", title: "the gateway is starting (no performance line yet)" };
  const chs = r.channels || [], now = Date.now();
  const trips = chs.reduce((a, c) => a + c.watchdog, 0), refused = chs.reduce((a, c) => a + c.refused, 0);
  if (TCP.trips !== null && trips > TCP.trips) TCP.tripAt = now;
  if (TCP.refused !== null && refused > TCP.refused) TCP.refusedAt = now;
  TCP.trips = trips; TCP.refused = refused;
  const clients = chs.reduce((a, c) => a + c.clients, 0), writers = chs.filter((c) => c.writer !== null);
  const p95 = Math.max(0, ...writers.map((c) => c.rtt_ms.p95 || 0)), out = writers.reduce((a, c) => a + c.out_hz, 0);
  const dropped = chs.reduce((a, c) => a + c.dropped, 0);
  let level = "good";
  if (!r.layout || r.sim_hz < 1) level = "warn";
  if (!clients) level = "warn";
  if (now - TCP.refusedAt < 10000 || p95 > 20) level = "warn";
  if (now - TCP.tripAt < 10000) level = "bad";
  const text = !r.layout ? "TCP no sim" : clients ? `TCP ${clients} · ${Math.round(out)}/s · ${p95 ? p95.toFixed(1) + " ms" : "–"}` : "TCP 0 clients";
  const title = [`fieldbus gateway: the simulation ${r.sim_hz}/s${r.layout ? "" : " (no layout from it yet: is the line running?)"}`,
    ...chs.map((c) => `${c.name} :${c.port}  ${c.clients} client(s)${c.writer !== null ? `, writer ${c.writer}` : ""} · in ${c.in_hz}/s · out ${c.out_hz}/s · round trip p50 ${c.rtt_ms.p50 ?? "–"} / p95 ${c.rtt_ms.p95 ?? "–"} ms · dropped ${c.dropped} · refused ${c.refused} · watchdog ${c.watchdog} · left ${c.left ?? 0}`),
    now - TCP.tripAt < 10000 ? "a watchdog trip in the last 10 s (a writer went silent)" : "", dropped ? `${dropped} frames dropped (a slow client)` : "", "click: the Fieldbus tab"].filter(Boolean).join("\n");
  return { level, text, title };
}
function tcpIndicator(N) {
  const pill = $("#tcp-pill"), hl = tcpHealth(N);
  pill.classList.toggle("hidden", !hl);
  if (!hl) return;
  pill.textContent = hl.text; pill.title = hl.title;
  pill.className = `btn small ghost tcp-pill ${hl.level}`;
}

function nodesList(N) {
  $("#nodes-head").textContent = N.project || "";
  nodesFill(N, $("#nodes-list"), "#nodes-log");
}
// the Tasks tab's: the same table for every node of the project (the cell, the line, the gateway, the PLC, the controllers)
function tkNodes(N) {
  N = N || (S.live && S.live.nodes) || (st() && st().studio && st().studio.nodes);
  const box = $("#tk-allnodes");
  if (!box || !N) return;
  nodesFill(N, box, "#tk-nodes-log");
}
function nodesFill(N, box, logSel) {
  const sig = N.nodes.map((n) => `${n.name}:${n.running}:${n.code}:${n.error}:${n.auto}:${n.backend || ""}`).join("|")
    + "|" + (N.backends || []).map((b) => `${b.name}${b.ok}`).join(",");
  if (box.dataset.sig === sig) {  // the same nodes, the same states: only their last lines (the buttons stay clickable)
    N.nodes.forEach((n, k) => { const m = box.children[k] && box.children[k].querySelector(".mono"); if (m) m.textContent = n.last || n.command; });
    return;
  }
  box.dataset.sig = sig;
  box.replaceChildren(...(N.nodes.length ? N.nodes.map((n) => h("div", { class: "node-row" },
    h("b", { title: n.task ? "a task of the project's own (its nodes:)" : "a node the project plans" }, n.name, n.task ? h("span", { class: "hint" }, " task") : null),
    n.backend ? backendSelect(n, N.backends || []) : null,
    h("span", { class: "pill " + (n.running ? "good" : n.error || (n.code !== null && n.code !== 0) ? "bad" : "neutral") },
      n.running ? "running" : n.error ? "no python" : n.code !== null ? `ended ${n.code}` : n.auto ? "waiting" : "by hand"),
    h("label", { class: "chk hint", title: "starts with the project (and ▶ Run): kept in the project file's nodes:" },
      h("input", { type: "checkbox", checked: n.auto, onchange: (ev) => act("nodes_auto", { name: n.name, on: ev.target.checked }) }), "auto"),
    h("span", { class: "mono hint", title: n.command }, n.last || n.command),
    nodeButton(n),
    h("button", { class: "btn small ghost", onclick: () => nodesLog(n.name, logSel) }, "log"))) : [h("div", { class: "hint" }, "No nodes: ▶ Run starts the project's.")]));
}
const SIM_LABEL = { mujoco: "MuJoCo", isaac: "Isaac", steel: "Steel", hardware: "real motors" };
function backendSelect(n, backends) {   // a runner's simulator: MuJoCo, Isaac or Steel (kept in the project's nodes:; a running one restarts)
  const opts = backends.map((b) => h("option", { value: b.name, disabled: !b.ok, title: b.ok ? "" : b.help, selected: b.name === n.backend },
    SIM_LABEL[b.name] + (b.ok ? "" : " (not here)")));
  if (!backends.some((b) => b.name === n.backend))   // (its config's real motors: shown, not chosen here)
    opts.unshift(h("option", { value: n.backend, selected: true, disabled: true }, SIM_LABEL[n.backend] || n.backend));
  return h("select", { class: "small", title: "the simulator this runner runs in (its config says runner.kind; this choice is kept in the project's nodes:)"
      + (n.running ? "; changing it restarts the runner" : ""),
    onchange: async (ev) => {
      const r = await act("nodes_backend", { name: n.name, backend: ev.target.value });
      if (r.ok) toast("info", `${n.name}: ${SIM_LABEL[r.backend] || r.backend}${r.restarted ? ", restarted" : ""}`);
    } }, ...opts);
}
function nodeButton(n, label = false) {   // ▶ or ■ for one node
  if (n.error) return h("span", {});
  return n.running
    ? h("button", { class: "btn small ghost", title: `stop ${n.name}`, onclick: () => act("nodes_stop", { names: [n.name] }) }, label ? `■ Stop ${n.name}` : "■")
    : h("button", { class: "btn small", title: `start ${n.name}`, onclick: () => act("nodes_start", { names: [n.name] }) }, label ? `▶ Start ${n.name}` : "▶");
}

async function nodesLog(name, sel = "#nodes-log") {
  const r = await act("nodes_log", { name });
  if (!r.ok) return;
  const pre = $(sel);
  pre.classList.remove("hidden");
  pre.textContent = `${name}\n` + (r.lines.join("\n") || "(no output yet)");
  pre.scrollTop = pre.scrollHeight;
}

function wireStudio() {
  $("#project-switch").addEventListener("click", swOpen);
  $("#sw-search").addEventListener("input", swRender);
  $("#sw-search").addEventListener("keydown", (e) => {
    if (e.key === "Escape") $("#switcher").classList.add("hidden");
    if (e.key === "Enter") { const first = $("#sw-list .sw-row"); if (first) first.click(); }
  });
  $("#sw-new").addEventListener("keydown", (e) => { if (e.key === "Enter") swNew(); });
  $("#sw-create").addEventListener("click", swNew);
  $("#sw-close").addEventListener("click", () => $("#switcher").classList.add("hidden"));
  $("#nodes-run").addEventListener("click", async () => { const r = await act("nodes_start"); if (r.ok) toast("info", `started: ${r.nodes.join(", ") || "nothing (the ones that autostart are running)"}`); });
  $("#nodes-stop").addEventListener("click", () => { if (confirm("Stop all the project's nodes?")) act("nodes_stop"); });
  $("#nodes-restart").addEventListener("click", restartAll);
  $("#restart-note").addEventListener("click", restartAll);
  $("#tcp-pill").addEventListener("click", () => openTab("fieldbus"));
  $("#nodes-close").addEventListener("click", () => $("#nodes-panel").classList.add("hidden"));
}

wireStudio();
if (st()) renderStudio();
