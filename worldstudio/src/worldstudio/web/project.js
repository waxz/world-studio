// World Studio: the Project tab. A short summary, then what the project is made of in one list (robots, lines, nodes
// with the gateway), each row with its status; a click shows its card: the facts that matter, the controls, the log.
"use strict";

const PJ = { sel: null, timer: null, logFor: null, fold: new Set() };
const pjNodes = () => (((S.live && S.live.nodes) || (st() && st().studio && st().studio.nodes) || {}).nodes) || [];
const pjNode = (name) => pjNodes().find((n) => n.name === name);
const pjLine = () => (S.live && S.live.line) || (st() && st().line);
function pjStatus(n) {  // {cls, text} of a node
  if (!n) return { cls: "neutral", text: "no node" };
  if (n.running) return { cls: "good", text: "running" };
  if (n.error) return { cls: "bad", text: "no python" };
  if (n.code !== null && n.code !== undefined) return { cls: n.code === 0 ? "neutral" : "bad", text: `ended ${n.code}` };
  return { cls: "neutral", text: n.auto ? "waiting" : "by hand" };
}
const pjDot = (cls) => h("span", { class: `pj-dot ${cls}` });

function pjItems() {
  const s = st(), out = [];
  for (const r of s.robots) {
    const n = pjNode(`controller ${r.name}`);
    out.push({ group: "Robots", kind: "robot", name: r.name, sub: `${r.joints.length} joints`, status: n ? pjStatus(n) : { cls: "neutral", text: "offline" }, shown: s.selected === r.name });
  }
  const L = pjLine();
  if (L) {
    const lines = typeof assetLines === "function" ? assetLines(s.world.assets || []) : [];
    const cell = pjStatus(pjNode("cell")), up = L.up;
    (lines.length ? lines : [{ name: "line", assets: [] }]).forEach((l) => out.push({ group: "Lines", kind: "line", name: l.name, sub: `${l.assets.length} devices`, status: up ? { cls: "good", text: "up" } : { cls: cell.cls === "good" ? "mid" : "neutral", text: "not running" } }));
  }
  for (const n of pjNodes()) out.push({ group: n.name === "gateway" ? "Gateway" : "Nodes", kind: "node", name: n.name, sub: n.task ? "task" : "", status: pjStatus(n) });
  return out;
}

function renderProject() {
  const s = st(), P = s.project;
  const dirty = !!P.dirty;
  $("#proj-file").replaceChildren(
    h("div", { class: "pj-head" },
      h("span", { class: "card-title", style: "margin:0;border:0;padding:0" }, P.name),
      h("span", { class: "pill " + (dirty ? "mid" : "neutral") }, dirty ? "unsaved" : "saved"),
      h("span", { class: "grow" }),
      h("button", { class: "btn small" + (dirty ? " primary" : ""), title: `write ${P.path || "the project"}`, onclick: () => act("save") }, "Save"),
      h("button", { class: "btn small", title: "re-read the project and the robots' configs", onclick: () => act("reload") }, "Reload")),
    P.description ? h("div", { class: "hint pj-desc", title: P.description }, P.description) : null,
    h("div", { class: "hint", title: P.path || "" }, `${s.robots.length} robots · ${(s.world.assets || []).length} devices · ${s.world.objects.length} objects${P.file ? " · " + P.path.split("/").pop() : " · no project file"}`));
  pjList();
  pjDetail();
  $("#proj-world").replaceChildren(...(s.world.objects.length ? s.world.objects.map((o) => h("span", { class: "chip", onclick: () => { select({ kind: "object", name: o.name }); openTab("explore"); } },
    h("span", { class: "dot", style: `display:inline-block;width:8px;height:8px;border-radius:50%;background:${hex(o.color)}` }), o.name)) : [h("span", { class: "hint" }, "no objects")]));
  const labels = { visual: "visual meshes", collision: "collision shapes", world: "world", points: "points", plan: "planned path", tip: "tool frames", torque: "motor torque rings" };
  $("#display").replaceChildren(...Object.entries(s.display).map(([k, v]) =>
    h("label", { class: "switch mini" }, h("input", { type: "checkbox", checked: v, onchange: (ev) => act("display", { [k]: ev.target.checked }) }), h("span"), labels[k] || k)));
  $("#proj-text-title").textContent = P.file ? P.path.split("/").pop() : `${s.robots[0].config.path.split("/").pop()} (no project file)`;
  $("#proj-text").textContent = P.file ? P.text : s.robots[0].config.text;
}

function pjList() {
  const items = pjItems();
  if (!PJ.sel || !items.some((i) => i.kind === PJ.sel.kind && i.name === PJ.sel.name)) PJ.sel = items.length ? { kind: items[0].kind, name: items[0].name } : null;
  const groups = [...new Set(items.map((i) => i.group))];
  $("#proj-list").replaceChildren(...groups.flatMap((g) => [
    h("div", { class: "pj-group" }, g),
    ...items.filter((i) => i.group === g).map((i) => h("button", { class: "pj-row" + (PJ.sel && PJ.sel.kind === i.kind && PJ.sel.name === i.name ? " selected" : ""), "data-pj": `${i.kind}:${i.name}`,
      onclick: () => { PJ.sel = { kind: i.kind, name: i.name }; pjList(); pjDetail(); } },
      pjDot(i.status.cls), h("span", { class: "pj-name" }, i.name, i.shown ? h("span", { class: "hint" }, " shown") : null), h("span", { class: "hint" }, i.sub),
      h("span", { class: `pill ${i.status.cls}`, "data-pjs": `${i.kind}:${i.name}` }, i.status.text)))]));
}

function pjLogBox(nodeName) {
  const pre = h("pre", { class: "code pj-log", "data-log": nodeName }, "…");
  const load = async () => {
    if (!pre.isConnected) return;
    const r = await act("nodes_log", { name: nodeName });
    if (!r.ok || !pre.isConnected) return;
    const stick = pre.scrollTop + pre.clientHeight >= pre.scrollHeight - 8;
    pre.textContent = r.lines.slice(-200).join("\n") || "(no output yet)";
    if (stick) pre.scrollTop = pre.scrollHeight;
  };
  load();
  clearInterval(PJ.timer);
  PJ.timer = setInterval(() => { if (!pre.isConnected || S.tab !== "project") return clearInterval(PJ.timer); load(); }, 2000);
  return pre;
}

function pjDetail() {
  const box = $("#proj-detail"), s = st(), sel = PJ.sel;
  clearInterval(PJ.timer);
  if (!sel) return box.replaceChildren(h("div", { class: "hint" }, "Nothing to show."));
  const head = (kind, title, status, ...actions) => h("div", { class: "d-head" }, h("span", { class: "d-kind" }, kind), h("span", { class: "d-title" }, title),
    status ? h("span", { class: `pill ${status.cls}`, "data-pjd": "1" }, status.text) : null, h("span", { class: "grow" }), ...actions);
  const sect = (t) => h("div", { class: "section-title" }, t);
  if (sel.kind === "robot") {
    const r = s.robots.find((x) => x.name === sel.name);
    if (!r) return box.replaceChildren();
    const c = r.config, ru = c.runner, co = c.controller, node = `controller ${r.name}`, shown = s.selected === r.name;
    return box.replaceChildren(
      head("robot", r.name, pjNode(node) ? pjStatus(pjNode(node)) : null,
        shown ? null : h("button", { class: "btn small", onclick: () => selectRobot(r.name) }, "Show"),
        h("button", { class: "btn small ghost", onclick: () => openTab("kinematics") }, "Kinematics"), robotRemove(r.name)),
      kv(["joints", `${r.joints.length} · tip ${r.tip || "–"} · ${fmt(r.mass, 1)} kg`], ["base", vec(r.base_pos, 3) + " m" + (r.moved ? " (moved)" : "")],
        ["runner", `${ru.kind} · ${fmt(ru.dt * 1000, 1)} ms`], ["controller", `${co.kind} · ${co.rate} Hz`], ["config", c.path.split("/").pop()]),
      r.plan_error ? h("div", { class: "issue error" }, h("b", {}, "plan"), r.plan_error) : null,
      h("details", {}, h("summary", { class: "hint" }, "its config file"), h("pre", { class: "code" }, c.text || "")),
      pjNode(node) ? sect("controller log") : null, pjNode(node) ? pjLogBox(node) : null);
  }
  if (sel.kind === "line") {
    const L = pjLine() || {}, lines = typeof assetLines === "function" ? assetLines(s.world.assets || []) : [], ln = lines.find((l) => l.name === sel.name);
    const cell = pjNode("cell");
    return box.replaceChildren(
      head("line", sel.name, L.up ? { cls: "good", text: "up" } : { cls: "neutral", text: "not running" }, h("button", { class: "btn small ghost", onclick: () => { select(null); openTab("explore"); } }, "Line controls")),
      kv(["devices", ln ? String(ln.assets.length) : "–"], ["simulated by", cell ? `node cell (${pjStatus(cell).text})` : "–"]),
      ln ? h("div", { class: "chips" }, ...ln.assets.map((a) => h("span", { class: "chip", title: a.kind, onclick: () => { select({ kind: "asset", name: a.name }); openTab("explore"); } }, a.name))) : null,
      cell ? sect("cell log") : null, cell ? pjLogBox("cell") : null);
  }
  const n = pjNode(sel.name);
  if (!n) return box.replaceChildren(h("div", { class: "hint" }, "That node is gone."));
  const gw = n.name === "gateway";
  box.replaceChildren(
    head(gw ? "gateway" : "node", n.name, pjStatus(n), n.error ? null : n.running
      ? h("button", { class: "btn small ghost", onclick: () => act("nodes_stop", { names: [n.name] }) }, "■ Stop")
      : h("button", { class: "btn small", onclick: () => act("nodes_start", { names: [n.name] }) }, "▶ Start"),
      gw ? h("button", { class: "btn small ghost", onclick: () => openTab("fieldbus") }, "Fieldbus tab") : null),
    kv(["command", h("span", { class: "mono", title: n.command }, (n.command || "").replace(/^.*?\s-m\s/, "-m ").slice(0, 120))], ["last line", n.last || "–"],
      ["starts with the project", h("label", { class: "chk" }, h("input", { type: "checkbox", checked: n.auto, onchange: (ev) => act("nodes_auto", { name: n.name, on: ev.target.checked }) }), "auto")]),
    sect("log"), pjLogBox(n.name));
}

function projectLive(N) {  // statuses move with the nodes: the rows' pills and the card's, without a rebuild
  if (S.tab !== "project" || !$("#proj-list")) return;
  const sig = pjItems().map((i) => `${i.kind}:${i.name}:${i.status.text}`).join("|");
  if ($("#proj-list").dataset.sig === sig) return;
  $("#proj-list").dataset.sig = sig;
  pjList();
  const d = $("#proj-detail [data-pjd]");
  if (d && PJ.sel) {
    const it = pjItems().find((i) => i.kind === PJ.sel.kind && i.name === PJ.sel.name);
    if (it && PJ.sel.kind === "node") { pjDetail(); }
    else if (it) { d.textContent = it.status.text; d.className = `pill ${it.status.cls}`; }
  }
}
