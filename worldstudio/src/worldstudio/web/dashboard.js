// World Studio: the Dashboard tab. The cell at a glance for whoever runs it: throughput, what is in flight, whether the
// simulation keeps real time, how many nodes and robots are up, and what is wrong (alerts), from the live data the other
// tabs use (S.live: line, tasks, nodes). It reads, it never acts; refreshed once a second while the tab is open.
"use strict";

const DB = { timer: null };

function dbKpi(label, value, unit, tone, hint) {
  return h("div", { class: "kpi " + (tone || ""), title: hint || "" },
    h("div", { class: "kpi-label" }, label),
    h("div", { class: "kpi-value" }, value, unit ? h("span", { class: "kpi-unit" }, unit) : null));
}

function dbData() {
  const L = S.live || st() || {}, line = L.line && L.line.up ? L.line : null;
  const units = line ? Object.entries(line.units || {}) : [];
  const chutes = units.filter(([, u]) => u.kind === "chute");
  const sources = units.filter(([, u]) => u.kind === "source");
  const belts = units.filter(([, u]) => ["belt", "roller", "wheel_sorter", "curve", "elevator", "diverter"].includes(u.kind) || "run" in u);
  const nodes = (L.nodes && L.nodes.nodes) || (st() && st().studio && st().studio.nodes && st().studio.nodes.nodes) || [];
  const robots = Object.entries((L.tasks && L.tasks.robots) || {});
  const alerts = [];
  for (const n of nodes) {
    if (n.error) alerts.push(["bad", `node ${n.name}: ${n.error}`]);
    else if (n.auto && !n.running) alerts.push(["mid", `node ${n.name} is not running${n.code !== null && n.code !== undefined ? ` (ended ${n.code})` : ""}`]);
  }
  for (const w of (line && line.warnings) || []) alerts.push(["mid", `line: ${typeof w === "string" ? w : w.text || JSON.stringify(w)}`]);
  for (const c of (line && line.controllers) || []) if (c.error) alerts.push(["bad", `PLC program ${String(c.file).split("/").pop()}: ${c.error}`]);
  for (const [name, u] of chutes) if (u.full) alerts.push(["mid", `chute ${name} is full (${u.count}/${u.capacity})`]);
  for (const [name, u] of sources) if (u.blocked) alerts.push(["mid", `source ${name} is blocked`]);
  for (const [name, r] of robots) {
    const nd = r.nodes || {};
    for (const k of Object.keys(nd)) if (!nd[k].up) alerts.push(["bad", `robot ${name}: ${k} is down`]);
  }
  const p = (line && line.perf) || (robots[0] && robots[0][1].perf) || null;
  if (p && p.budget >= 1) alerts.push(["bad", `simulation cannot keep real time (budget ${Math.round(p.budget * 100)}%)`]);
  else if (p && p.speed && p.actual < 0.95 * p.speed) alerts.push(["mid", `simulation runs at ×${p.actual} of the ×${p.speed} asked`]);
  return { L, line, chutes, sources, belts, nodes, robots, alerts, p };
}

function renderDashboard() {
  const root = $("#db-root");
  if (!root) return;
  const { line, chutes, sources, belts, nodes, robots, alerts, p } = dbData();
  const nup = nodes.filter((n) => n.running).length;
  const sorted = chutes.reduce((a, [, u]) => a + (u.count || 0), 0);
  const perMin = chutes.reduce((a, [, u]) => a + ((u.stats && u.stats.per_min) || 0), 0);
  const spawned = sources.reduce((a, [, u]) => a + (u.spawned || 0), 0);
  const running = belts.filter(([, u]) => u.run).length;
  const nBad = alerts.filter((a) => a[0] === "bad").length, nMid = alerts.length - nBad;
  const rt = p ? (p.speed ? p.actual / p.speed : 1) : null;
  const tiles = [
    dbKpi("Throughput", line ? perMin.toFixed(1) : "–", line ? "parcels/min" : "", line && perMin > 0 ? "good" : "", "parcels reaching the chutes in the last minute, all chutes"),
    dbKpi("Delivered", line ? String(sorted) : "–", line ? `of ${spawned} in` : "", "", "parcels counted by the chutes since the line started"),
    dbKpi("In flight", line ? String(line.parcels) : "–", line ? "parcels" : "", "", "parcels on the line now"),
    dbKpi("Simulation", p ? `×${p.actual.toFixed(2)}` : "–", p ? `budget ${Math.round(p.budget * 100)}%` : "", p ? (p.budget >= 1 ? "bad" : p.budget >= 0.7 ? "mid" : "good") : "", "real-time scale reached; the share of a step's time the work takes"),
    dbKpi("Nodes", nodes.length ? `${nup}/${nodes.length}` : "–", "running", nodes.length ? (nodes.filter((n) => n.auto).every((n) => n.running) && nup ? "good" : nup ? "mid" : "bad") : "", "the project's processes; green when every one that autostarts runs"),
    dbKpi("Alerts", String(alerts.length), nBad ? `${nBad} critical` : nMid ? "warnings" : "all clear", nBad ? "bad" : nMid ? "mid" : "good", "what needs attention, listed below"),
  ];
  const sec = (title, ...kids) => h("section", { class: "card" }, h("div", { class: "card-title" }, title), ...kids);
  const bar = (v, max, tone) => h("span", { class: "db-bar" }, h("i", { class: tone || "", style: `width:${Math.max(0, Math.min(1, max ? v / max : 0)) * 100}%` }));
  const alertRows = alerts.length
    ? alerts.map(([k, t]) => h("li", { class: "db-alert " + k }, h("span", { class: "db-dot" }), t))
    : [h("li", { class: "db-alert good" }, h("span", { class: "db-dot" }), "No alerts: nodes, robots and the line are up and the simulation keeps real time.")];
  const robotCards = robots.map(([name, r]) => {
    const up = r.nodes && Object.values(r.nodes).every((x) => x.up);
    const rp = r.perf;
    return h("div", { class: "db-robot " + (up ? "up" : "down"), title: "click: open this robot in Explore", onclick: () => { selectRobot(name); openTab("explore"); } },
      h("div", { class: "db-robot-head" }, h("span", { class: "db-dot" }), h("b", {}, name), h("span", { class: "hint" }, `${r.runner || "runner"} · ${r.controller || "controller"}`)),
      h("div", { class: "db-robot-meta" }, up ? "up" : "down", rp ? ` · ${Math.round(rp.steps_s)} steps/s` : "",
        r.tasks && r.tasks.length ? ` · ${r.tasks.length} task${r.tasks.length === 1 ? "" : "s"}` : " · idle"));
  });
  root.replaceChildren(
    h("div", { class: "kpi-grid" }, ...tiles),
    sec("Alerts", h("ul", { class: "db-alerts" }, ...alertRows)),
    robots.length ? sec(`Robots (${robots.length})`, h("div", { class: "db-robots" }, ...robotCards)) : null,
    line ? sec("Chutes",
      h("table", { class: "db-table" },
        h("thead", {}, h("tr", {}, ...["Chute", "Count", "Per min", "Per hour", "Fill"].map((t) => h("th", {}, t)))),
        h("tbody", {}, ...chutes.map(([name, u]) => h("tr", { class: u.full ? "full" : "" },
          h("td", {}, name), h("td", { class: "num" }, String(u.count)), h("td", { class: "num" }, ((u.stats && u.stats.per_min) || 0).toFixed(1)),
          h("td", { class: "num" }, String(Math.round((u.stats && u.stats.per_hour) || 0))),
          h("td", {}, bar(u.inside || 0, u.capacity || 1, u.full ? "bad" : ""), h("span", { class: "hint" }, ` ${u.inside || 0}/${u.capacity || "–"}`))))))) : null,
    line ? sec("Line", h("div", { class: "db-facts" },
      h("span", {}, "sources ", h("b", {}, `${sources.filter(([, u]) => u.on).length}/${sources.length}`), " on"),
      h("span", {}, "conveyors ", h("b", {}, `${running}/${belts.length}`), " running"),
      h("span", {}, "sim time ", h("b", {}, `${line.time.toFixed(0)} s`)),
      h("span", {}, "PLC programs ", h("b", {}, String((line.controllers || []).filter((c) => c.running).length))))) : null,
    !line && !robots.length && !nodes.length ? h("div", { class: "hint" }, "Nothing running yet: press ▶ Run in the status bar to start the project's nodes.") : null);
  const tc = $("#tab-db");
  if (tc) { tc.textContent = nBad ? String(nBad) : nMid ? String(nMid) : ""; tc.className = "count " + (nBad ? "err" : "warn"); }
}

document.addEventListener("DOMContentLoaded", () => {
  setTimeout(() => { if (S.tab === "dashboard") renderDashboard(); }, 1200);  // the first paint, once the state is in
  DB.timer = setInterval(() => { if (typeof S !== "undefined" && S.tab === "dashboard" && !document.hidden) renderDashboard(); }, 1000);
});
