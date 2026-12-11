// World Studio: the Dashboard tab. Generic and compact: it knows tasks (anything a node does: a robot picks, a belt sends,
// a controller moves), nodes (the processes), alerts and the simulation's pace, not what a project is about. Tiles: tasks
// running, cycle time, errors, warnings, memory, real-time. Below: the tasks by kind, the nodes, what needs attention.
// It reads the live data the other tabs use (S.live) and never acts; refreshed once a second while the tab is open.
"use strict";

const DB = { timer: null, cleared: new Set(JSON.parse(sessionStorage.getItem("ws.clearedWarnings") || "[]")), showCleared: false };
const dbSaveCleared = () => sessionStorage.setItem("ws.clearedWarnings", JSON.stringify([...DB.cleared]));
const dbNum = (v, d = 1) => (v === null || v === undefined || !isFinite(v) ? "–" : Number(v).toFixed(d));

function dbData() {
  const L = S.live || st() || {}, line = L.line && L.line.up ? L.line : null;
  const nodes = (L.nodes && L.nodes.nodes) || (st() && st().studio && st().studio.nodes && st().studio.nodes.nodes) || [];
  const robots = Object.entries((L.tasks && L.tasks.robots) || {});
  const tasks = [];  // the recent tasks of every node (each node keeps a bounded table)
  for (const [who, r] of robots) for (const t of r.tasks || []) tasks.push({ ...t, who });
  const kinds = {};
  for (const t of tasks) {
    const k = (kinds[t.kind] = kinds[t.kind] || { kind: t.kind, runs: 0, running: 0, done: 0, failed: 0, dur: [], last: null });
    k.runs++;
    if (t.state === "running" || t.state === "pending") k.running++;
    else if (t.state === "error") k.failed++;
    else if (t.state === "done") {
      k.done++;
      if (typeof t.ended === "number" && typeof t.started === "number" && t.ended >= t.started) { k.dur.push(t.ended - t.started); k.last = t.ended - t.started; }
    }
  }
  const kindRows = Object.values(kinds).sort((a, b) => b.runs - a.runs);
  const durs = kindRows.flatMap((k) => k.dur);
  const errors = [], warnings = [];
  for (const n of nodes) {
    if (n.error) errors.push(`node ${n.name}: ${n.error}`);
    else if (n.auto && !n.running) warnings.push(`node ${n.name} is not running${n.code !== null && n.code !== undefined ? ` (ended ${n.code})` : ""}`);
  }
  for (const [who, r] of robots) for (const k of Object.keys(r.nodes || {})) if (!r.nodes[k].up) errors.push(`${who}: ${k} is down`);
  for (const t of tasks) if (t.state === "error") errors.push(`task ${t.kind} (${t.who}): ${t.message || "failed"}`);
  for (const c of (line && line.controllers) || []) if (c.error) errors.push(`program ${String(c.file).split("/").pop()}: ${c.error}`);
  for (const w of (line && line.warnings) || []) warnings.push(typeof w === "string" ? w : w.text || JSON.stringify(w));
  const p = (line && line.perf) || (robots[0] && robots[0][1].perf) || null;
  if (p && p.budget >= 1) errors.push(`the simulation cannot keep real time (budget ${Math.round(p.budget * 100)}%)`);
  else if (p && p.speed && p.actual < 0.95 * p.speed) warnings.push(`the simulation runs at ×${p.actual} of the ×${p.speed} asked`);
  const mem = nodes.filter((n) => typeof n.rss_mb === "number");
  return { nodes, kindRows, tasks, durs, errors, warnings, p, mem };
}

function dbTile(label, value, unit, tone, hint) {
  return h("div", { class: "kpi " + (tone || ""), title: hint || "" },
    h("div", { class: "kpi-label" }, label),
    h("div", { class: "kpi-value" }, value, unit ? h("span", { class: "kpi-unit" }, unit) : null));
}

function renderDashboard() {
  const root = $("#db-root");
  if (!root) return;
  const { nodes, kindRows, tasks, durs, errors, warnings: allWarnings, p, mem } = dbData();
  DB.cleared = new Set([...DB.cleared].filter((t) => allWarnings.includes(t)));   // one that no longer applies is forgotten: if it comes back, it shows again
  const warnings = DB.showCleared ? allWarnings : allWarnings.filter((t) => !DB.cleared.has(t)), hidden = allWarnings.length - allWarnings.filter((t) => !DB.cleared.has(t)).length;
  const running = tasks.filter((t) => t.state === "running" || t.state === "pending").length;
  const done = tasks.filter((t) => t.state === "done").length;
  const avg = durs.length ? durs.reduce((a, b) => a + b, 0) / durs.length : null;
  const last = kindRows.filter((k) => k.last !== null).map((k) => `${k.kind} ${k.last.toFixed(2)} s`).join(", ");
  const memTotal = mem.reduce((a, n) => a + n.rss_mb, 0);
  const tiles = [
    dbTile("Tasks", String(running), `running · ${done} done`, "", "tasks running or waiting, and the finished ones in the nodes' recent tables"),
    dbTile("Cycle time", dbNum(avg, 2), avg === null ? "" : "s avg", "", "simulated seconds a task takes, start to end, averaged over the recent finished tasks" + (last ? `\nlast: ${last}` : "")),
    dbTile("Errors", String(errors.length), "", errors.length ? "bad" : "good", "failed tasks, nodes with an error, a node down, a program error, a simulation that cannot keep real time"),
    dbTile("Warnings", String(warnings.length), "", warnings.length ? "mid" : "good", "nodes that should run and do not, the line's warnings, a simulation behind its pace"),
    dbTile("Memory", mem.length ? dbNum(memTotal, 0) : "–", mem.length ? "MB" : "", "", mem.map((n) => `${n.name}: ${n.rss_mb} MB`).join("\n") || "resident memory of the project's nodes (Linux)"),
    dbTile("Real time", p ? `×${p.actual.toFixed(2)}` : "–", p ? `${Math.round(p.budget * 100)}% budget` : "", p ? (p.budget >= 1 ? "bad" : p.budget >= 0.7 ? "mid" : "") : "", "the simulation's speed reached (×1 is real time) and the share of a step's time its work takes"),
  ];
  const sec = (title, ...kids) => h("section", { class: "card db-card" }, h("div", { class: "card-title" }, title), ...kids);
  const th = (...t) => h("thead", {}, h("tr", {}, ...t.map((x) => h("th", {}, x))));
  const alertRows = [...errors.map((t) => ["bad", t]), ...warnings.map((t) => ["mid", t])].slice(0, 8)
    .map(([k, t]) => h("li", { class: "db-alert " + k + (k === "mid" && DB.cleared.has(t) ? " cleared" : "") }, h("span", { class: "db-dot" }), t));
  const live = allWarnings.filter((t) => !DB.cleared.has(t));
  const clearBar = live.length || hidden ? h("div", { class: "db-clear" },
    live.length ? h("button", { class: "btn small", title: "hide the warnings now listed (not the errors): one that goes away and comes back shows again", onclick: () => { for (const t of live) DB.cleared.add(t); dbSaveCleared(); renderDashboard(); } }, `Clear ${live.length} warning${live.length > 1 ? "s" : ""}`) : null,
    hidden ? h("button", { class: "btn small ghost", onclick: () => { DB.showCleared = !DB.showCleared; renderDashboard(); } }, DB.showCleared ? "hide the cleared" : `${hidden} cleared · show`) : null) : null;
  root.replaceChildren(
    h("div", { class: "kpi-grid" }, ...tiles),
    alertRows.length || clearBar ? sec(`Attention (${errors.length + live.length})`, alertRows.length ? h("ul", { class: "db-alerts" }, ...alertRows) : h("div", { class: "hint" }, "no warnings (the cleared ones are hidden)"), clearBar) : null,
    kindRows.length ? sec("Tasks by kind", h("table", { class: "db-table" }, th("Kind", "Runs", "Running", "Done", "Failed", "Avg s", "Last s"),
      h("tbody", {}, ...kindRows.map((k) => h("tr", { class: k.failed ? "full" : "" }, h("td", {}, k.kind),
        h("td", { class: "num" }, String(k.runs)), h("td", { class: "num" }, String(k.running)), h("td", { class: "num" }, String(k.done)),
        h("td", { class: "num" }, String(k.failed)), h("td", { class: "num" }, dbNum(k.dur.length ? k.dur.reduce((a, b) => a + b, 0) / k.dur.length : null, 2)),
        h("td", { class: "num" }, dbNum(k.last, 2))))))) : null,
    nodes.length ? sec(`Nodes (${nodes.filter((n) => n.running).length}/${nodes.length})`, h("table", { class: "db-table" }, th("Node", "State", "MB"),
      h("tbody", {}, ...nodes.map((n) => h("tr", { title: n.last || "" }, h("td", {}, n.name),
        h("td", { class: n.error ? "st bad" : n.running ? "st good" : "st" }, h("span", { class: "db-dot" }), n.error ? "error" : n.running ? "running" : n.code !== null && n.code !== undefined ? `ended ${n.code}` : "stopped"),
        h("td", { class: "num" }, dbNum(n.rss_mb, 0))))))) : null,
    !nodes.length && !kindRows.length ? h("div", { class: "hint" }, "Nothing running yet: press ▶ Run in the status bar to start the project's nodes.") : null);
  const tc = $("#tab-db");
  if (tc) { const n = errors.length + live.length; tc.textContent = n ? String(n) : ""; tc.className = "count " + (errors.length ? "err" : "warn"); }
}

document.addEventListener("DOMContentLoaded", () => {
  setTimeout(() => { if (S.tab === "dashboard") renderDashboard(); }, 1200);  // the first paint, once the state is in
  DB.timer = setInterval(() => { if (typeof S !== "undefined" && S.tab === "dashboard" && !document.hidden) renderDashboard(); }, 1000);
});
