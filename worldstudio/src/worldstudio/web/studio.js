// World Studio: the workspace (worldstudio/studio.py, workspace.py, nodes.py). The project's name in the top bar
// opens the switcher: the workspace's projects (search, open one, make a new one). Opening a project reloads the page
// on it, and the studio starts its nodes (the cell or the runners, the line, the fieldbus, the controllers) and stops
// the last project's. ▶ Run, ■ Stop and the nodes' count (click: each node, its output) in the top bar.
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
    return h("div", { class: "sw-row" + (p.path === SW.current ? " on" : ""), title: p.description || p.path, onclick: () => swGo(p.path) },
      h("span", { class: "sw-name" }, p.name), h("span", { class: "sw-meta" }, p.error ? "⚠ " + p.error : what),
      h("span", { class: "sw-rel" }, p.rel), h("span", { class: "sw-meta" }, p.path === SW.current ? "open" : new Date(p.modified * 1000).toLocaleDateString()));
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
  pill.className = "btn small ghost " + (!all ? "" : up === all ? "ok" : up ? "warn" : "");
  pill.title = N.nodes.map((n) => `${n.name}: ${n.running ? "running" : n.error || (n.code !== null ? `ended (${n.code})` : "not started")}`).join("\n")
    || "the project's nodes: none running";
  if (!$("#nodes-panel").classList.contains("hidden")) nodesList(N);
}

function nodesList(N) {
  $("#nodes-head").textContent = N.project || "";
  const box = $("#nodes-list");
  const sig = N.nodes.map((n) => `${n.name}:${n.running}:${n.code}:${n.error}`).join("|");
  if (box.dataset.sig === sig) {  // the same nodes, the same states: only their last lines (the buttons stay clickable)
    N.nodes.forEach((n, k) => { const m = box.children[k] && box.children[k].querySelector(".mono"); if (m) m.textContent = n.last || n.command; });
    return;
  }
  box.dataset.sig = sig;
  box.replaceChildren(...(N.nodes.length ? N.nodes.map((n) => h("div", { class: "node-row" },
    h("b", {}, n.name),
    h("span", { class: "pill " + (n.running ? "good" : n.error || (n.code !== null && n.code !== 0) ? "bad" : "neutral") },
      n.running ? "running" : n.error ? "no python" : n.code !== null ? `ended ${n.code}` : "waiting"),
    h("span", { class: "mono hint", title: n.command }, n.last || n.command),
    h("button", { class: "btn small ghost", onclick: () => nodesLog(n.name) }, "log"))) : [h("div", { class: "hint" }, "No nodes: ▶ Run starts the project's.")]));
}

async function nodesLog(name) {
  const r = await act("nodes_log", { name });
  if (!r.ok) return;
  const pre = $("#nodes-log");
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
  $("#nodes-run").addEventListener("click", async () => { const r = await act("nodes_start"); if (r.ok) toast("info", `started: ${r.nodes.join(", ") || "nothing"}`); });
  $("#nodes-stop").addEventListener("click", () => { if (confirm("Stop the project's nodes?")) act("nodes_stop"); });
  $("#nodes-pill").addEventListener("click", () => {
    const p = $("#nodes-panel");
    p.classList.toggle("hidden");
    $("#nodes-log").classList.add("hidden");
    if (!p.classList.contains("hidden") && st().studio) nodesList((S.live && S.live.nodes) || st().studio.nodes);
  });
  $("#nodes-close").addEventListener("click", () => $("#nodes-panel").classList.add("hidden"));
}

wireStudio();
if (st()) renderStudio();
