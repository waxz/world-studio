// World Studio's panel. Talks to worldstudio/web.py: GET /api/state, POST /api/<action>, events from /api/events.
// The helpers (h, the token on every fetch, api, toasts, the splitter) are copied from robot_studio's studio/web/app.js.
"use strict";

const S = { state: null, live: null, tab: "dashboard", type: "all", rtype: "all", group: "line", search: "", collapsed: new Set(), dragging: false, detTab: "control" };
// optional parts are written `cond ? part : null`: replaceChildren would show them as the text "null" (as the studio's)
const _replaceChildren = Element.prototype.replaceChildren;
Element.prototype.replaceChildren = function (...kids) {
  return _replaceChildren.apply(this, kids.filter((k) => k !== null && k !== undefined && k !== false));
};
const $ = (q) => document.querySelector(q);
const $$ = (q) => Array.from(document.querySelectorAll(q));

function h(tag, attrs = {}, ...kids) {
  const el = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs || {})) {
    if (v === undefined || v === null || v === false) continue;
    if (k === "class") el.className = v;
    else if (k.startsWith("on")) el.addEventListener(k.slice(2), v);
    else if (k === "style") el.setAttribute("style", v);
    else if (k === "value") el.value = v;
    else if (k === "checked") el.checked = !!v;
    else el.setAttribute(k, v === true ? "" : v);
  }
  for (const k of kids.flat()) if (k !== null && k !== undefined && k !== false) el.append(k instanceof Node ? k : document.createTextNode(String(k)));
  if (typeof attrs.onclick === "function" && !INTERACTIVE.has(tag) && !el.hasAttribute("role")) {   // a clickable div or span: a button for the keyboard too
    el.setAttribute("role", "button");
    if (!el.hasAttribute("tabindex")) el.setAttribute("tabindex", "0");
    el.addEventListener("keydown", (ev) => { if ((ev.key === "Enter" || ev.key === " ") && ev.target === el) { ev.preventDefault(); el.click(); } });
  }
  return el;
}
const INTERACTIVE = new Set(["button", "a", "input", "select", "textarea", "label", "summary", "option"]);

// The server takes a POST to /api/ only with this page's token (web.py): every fetch of ours carries it.
const TOKEN = document.querySelector('meta[name="studio-token"]')?.content || "";
{
  const plainFetch = window.fetch.bind(window);
  window.fetch = (url, opt = {}) => {
    if (typeof url === "string" && url.startsWith("/api/")) opt = { ...opt, headers: { ...(opt.headers || {}), "X-Studio-Token": TOKEN } };
    return plainFetch(url, opt);
  };
}

// a page that goes away (closed, loaded again) drops its requests: no error then
let LEAVING = false;
window.addEventListener("pagehide", () => { LEAVING = true; });
window.addEventListener("pageshow", () => { LEAVING = false; });

// Always an answer: {ok: false, error} when the studio refused, failed, or did not answer at all (lost: true). An action is not sent again here: it may
// have been done, only its answer lost (the browser itself may repeat it once, when a connection it kept open was reset); the events' reconnect reads the state again (liveEvents).
async function api(path, body, quiet = false) {   // quiet: a refusal not toasted (the caller shows it: an upload, in its panel)
  const opt = body === undefined ? {} : { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) };
  let r;
  for (let go = 0; !r; go++) {
    try { r = await fetch(path, opt); } catch (e) {
      if (body === undefined && go < 2 && !LEAVING) { await new Promise((ok) => setTimeout(ok, 400)); continue; }   // only reading: again
      return apiLost(path, body);
    }
  }
  if (r.status === 401) { location.href = "/login"; return {}; }
  let j;
  try { j = await r.json(); } catch {
    if (r.ok) return apiLost(path, body);   // cut off half way
    j = { ok: false, error: `${r.status} ${r.statusText}` };
  }
  if (j && j.ok === false && !quiet) toast("error", j.error || "failed");
  return j;
}
function apiLost(path, body) {
  const name = path.replace("/api/", "").split("?")[0].replace(/_/g, " ");
  const error = body === undefined ? "the studio is not answering: is it still running?"
    : name === "layout sketches" ? "the sketch did not reach the studio: it is kept here and sent again in 3 s"   // skSync
    : `no answer from the studio to "${name}": it may have been done or not. Look at the state before you try again.`;
  if (!LEAVING) toast("error", error);
  return { ok: false, lost: true, error };
}
const act = async (name, body = {}, quiet = false) => {   // the sketches edited in the browser (plan.js) go first: the server acts on them
  if (typeof skFlush === "function" && name !== "layout_plan") await skFlush();
  return api("/api/" + name, body, quiet);
};

function toast(kind, text) {   // the same message again: the one shown starts anew, not a pile of it
  for (const x of $("#toasts").children) if (x.textContent === String(text)) x.remove();
  const t = h("div", { class: `toast ${kind}`, role: kind === "error" ? "alert" : "status", onclick: () => t.remove() }, text);
  $("#toasts").append(t);
  setTimeout(() => t.remove(), kind === "error" ? 7000 : 3500);
}

// ---------- formatting ----------
const st = () => S.state;
const DEG = 180 / Math.PI;
const fmt = (x, d = 3) => (x === null || x === undefined ? "–" : Number(x).toFixed(d));
const vec = (v, d = 3) => (v ? "[" + v.map((x) => Number(x).toFixed(d)).join(", ") + "]" : "–");
const mm = (m) => (m === null || m === undefined ? "–" : `${(m * 1000).toFixed(1)} mm`);
const isRev = (j) => j.kind === "hinge" || j.kind === "continuous";
const jfmt = (j, v) => (v === null || v === undefined ? "–" : isRev(j) ? `${(v * DEG).toFixed(1)}°` : `${(v * 1000).toFixed(1)} mm`);
const hex = (c) => "#" + c.slice(0, 3).map((v) => Math.round(Math.max(0, Math.min(1, v)) * 255).toString(16).padStart(2, "0")).join("");
const unhex = (s) => [1, 3, 5].map((i) => +(parseInt(s.slice(i, i + 2), 16) / 255).toFixed(3));
const kv = (...pairs) => h("div", { class: "kv" }, pairs.flatMap(([k, v]) => [h("span", { class: "k" }, k), h("span", { class: "v" }, v)]));

// the pose shown, per joint (the live event's, else the state's): the selected robot's
const qShown = () => (S.live && S.live.selected === (st() && st().selected) && S.live.q_shown) || (st() && st().q_shown) || [];
const mode = () => (S.live && S.live.selected === (st() && st().selected) && S.live.mode) || (st() && st().mode);
// the project's robots (the state's cards), one's live part (pose, link, tool, clearances)
const robotsAll = () => (st() && st().robots) || [];
const robotCard = (name) => robotsAll().find((r) => r.name === name);
const rLive = (name) => (S.live && S.live.robots_live && S.live.robots_live[name]) || null;
const selectRobot = (name) => (st() && name === st().selected ? Promise.resolve({}) : act("robot_select", { robot: name }));
const linkDot = (link) => (link && link.connected && link.t !== null ? "on" : link && link.frames ? "stale" : "off");
const linkText = (link) => (link && link.connected && link.t !== null ? `${link.rate.toFixed(0)}/s · t ${link.t.toFixed(1)} s`
  : link && link.frames ? "stopped" : "no runner");
const ctlOf = (name) => { const T = st() && st().tasks; return T && T.robots[name] ? T.robots[name].control : null; };

// a robot's card (Project, Kinematics, Link, Checks): its header chooses it
function rcard(r, ...body) {
  const sel = st().selected === r.name, lv = rLive(r.name);
  return h("div", { class: "rcard" + (sel ? " selected" : ""), "data-robot": r.name },
    h("div", { class: "rcard-head", title: sel ? "the robot every tab shows" : "show this robot in every tab", onclick: () => selectRobot(r.name) },
      h("span", { class: "dot-lg " + linkDot(lv ? lv.link : null), "data-rdot": r.name }), h("span", { class: "rname" }, r.name),
      sel ? h("span", { class: "pill good" }, "shown") : null),
    ...body);
}

// ---------- the top bar, the link bar ----------
function renderTop() {
  const s = st(), P = s.project;
  $("#cfg-name").textContent = P.name;
  $("#cfg-meta").textContent = `${s.robots.length} robot${s.robots.length === 1 ? "" : "s"} · ${s.world.objects.length} objects · ${P.path || "no project file: " + ((s.robots[0] && s.robots[0].config.path) || "")}`;
  $("#cfg-meta").title = $("#cfg-meta").textContent;
  $("#cfg-dirty").classList.toggle("hidden", !s.config.dirty);
  $("#tab-dirty").textContent = s.config.dirty ? "•" : "";
  $("#tab-dirty").className = "count" + (s.config.dirty ? " warn" : "");
  $("#btn-save").classList.toggle("primary", !!s.config.dirty);
  for (const b of document.querySelectorAll("#mode-seg button")) { const on = b.dataset.mode === (s.mode || "play"); b.classList.toggle("active", on); b.setAttribute("aria-pressed", on ? "true" : "false"); }
  document.body.classList.toggle("mode-play", s.mode === "play");
  const rep = s.report;
  const ti = $("#tab-issues");
  ti.textContent = rep ? (rep.errors || rep.warnings || "") : "";
  ti.className = "count" + (rep && rep.errors ? " err" : rep && rep.warnings ? " warn" : "");
  if (s.message && s.message !== S.lastMessage) { toast("info", s.message); }
  S.lastMessage = s.message;
  for (const k of ["torque", "names", "budget"]) { const b = $(`#${k}-on`); b.classList.toggle("active", !!s.display[k]); b.setAttribute("aria-pressed", String(!!s.display[k])); b.disabled = s.display[k] === undefined; }   // (undefined: an older studio is running)
}

// ---------- the robot bar: the robot every tab shows; each robot's link and control task ----------
function renderRobotbar() {
  const s = st();
  const sig = s.selected + "|" + mrGroup().join() + "|" + robotsAll().map((r) => { const c = ctlOf(r.name); return r.name + (c ? c.kind + c.id + c.state : ""); }).join(",");
  for (const bar of [$("#robotbar")]) {   // Diagnose's; the Control tab has its own rows (mirror.js)
    if (!bar) continue;
    if (noRobot()) {
      bar.dataset.sig = "";
      bar.replaceChildren(h("span", { class: "hint" }, "no robots in this project" + (s.line ? ": parcels and belts (its line)" : "")));
      continue;
    }
    if (bar.dataset.sig !== sig) {
      bar.dataset.sig = sig;
      bar.replaceChildren(h("span", { class: "hint" }, "robot"), ...robotsAll().map((r) => {
        const c = ctlOf(r.name), sel = r.name === s.selected;
        return h("span", { class: "rchip" + (sel ? " active" : ""), title: `${r.name}: ${r.config.path}`, onclick: () => selectRobot(r.name) },
          h("span", { class: "dot-lg off", "data-rdot": r.name }), r.name,
          mrGroup().includes(r.name) ? h("span", { class: "mr-tag", title: "mirrored: a command to one robot of the mirror goes to all of them" }, "mirror") : null,
          h("span", { class: "sing-tag hidden", "data-sing": r.name, title: "this robot's arm is at, or near, a singular pose: some joints' motions cancel at the tool" }),
          c ? h("span", { class: "pill " + (c.state === "running" ? "mid" : "neutral"), title: `${c.kind} task ${c.id}: ${c.state}` }, c.kind) : null,
          c ? h("button", { class: "stop", title: `stop ${r.name}'s ${c.kind} task (the arm brought to rest and held)`,
            onclick: (ev) => { ev.stopPropagation(); act("tasks_stop", { robot: r.name, id: c.id }); } }, "■") : null);
      }));
    }
  }
  renderMirror();
  updateRobotDots();
}

function updateRobotDots() {
  for (const el of $$("[data-rdot]")) {
    const lv = rLive(el.dataset.rdot);
    el.className = "dot-lg " + linkDot(lv ? lv.link : null);
    el.title = lv ? linkText(lv.link) : "";
  }
}

// the clearances at the pose shown (self: the robot's links; world: against the objects): Diagnose's contact and collision card
function renderContact() {
  const box = $("#contact-card");
  if (!box) return;
  const L = S.live || st(), c = (L && L.clearance) || {}, margin = (L && L.margin) || 0.005;
  if (noRobot() || (!c.self && !c.world)) { box.replaceChildren(h("div", { class: "hint" }, "no robot chosen, or no pose yet")); return; }
  const row = (label, what, x) => {
    if (!x) return h("div", { class: "kv" }, h("span", { class: "k" }, label), h("span", { class: "hint" }, "none"));
    const cls = x[2] <= 0 ? "bad" : x[2] < margin ? "mid" : "good", state = x[2] <= 0 ? "in contact" : x[2] < margin ? "close" : "clear";
    return h("div", { class: "kv ct-row" }, h("span", { class: "k", title: what }, label),
      h("span", { class: "nm" }, `${x[0]} ↔ ${x[1]}`), h("span", { class: `pill ${cls}` }, `${mm(x[2])} · ${state}`));
  };
  const sig = JSON.stringify([c, margin]);
  if (box.dataset.sig === sig) return;
  box.dataset.sig = sig;
  box.replaceChildren(row("self", "the closest pair of the robot's own links that are not neighbours", c.self),
    row("world", "the closest the robot gets to an object of the world or the ground", c.world),
    h("div", { class: "hint" }, `close: under ${mm(margin)}; in contact: 0 or less. Verify (below) checks the whole model, this is the pose shown now.`));
}

// Drive sends commands to the real robot's topic: switching it on asks first (off needs no asking)
async function setDrive(box, robot) {
  if (box.checked && !window.confirm(`Drive ${robot || st().selected}: the studio will send commands to the robot's command topic. Is the area clear?`)) { box.checked = false; return; }
  const res = await act("drive", { ...(robot ? { robot } : {}), on: box.checked });
  if (res && res.ok === false) box.checked = false;
}

// E-stop: every drive off, every running task stopped, a latch until it is reset
function renderEstop() {
  const on = !!((S.live && S.live.estop !== undefined ? S.live.estop : st() && st().estop)), b = $("#estop");
  if (!b) return;
  b.classList.toggle("latched", on);
  b.textContent = on ? "E-STOP latched · Reset" : "E-stop";
  b.title = on ? "the latch is set: nothing moves a robot until it is reset" : "stop every drive and every running task, and latch";
  b.setAttribute("aria-pressed", on ? "true" : "false");
}
function renderLineRestart() {   // the line's restart, always at hand; lit when the running line is not the world's
  const b = $("#line-restart");
  if (!b) return;
  const node = typeof lineNodeName === "function" ? lineNodeName() : null, stale = typeof lineStale === "function" ? lineStale() : [];
  b.classList.toggle("hidden", !node);
  b.classList.toggle("primary", stale.length > 0);
  b.title = stale.length ? `the running line is not the world's (${stale.join(", ")}): save, stop and start ${node}` : `save the project, then stop and start ${node}: it reads the world afresh`;
}
function wireEstop() { $("#line-restart").addEventListener("click", () => restartLine());
  $("#estop").addEventListener("click", () => act($("#estop").classList.contains("latched") ? "estop_reset" : "estop", {})); }

function renderLinkbar() {
  renderEstop();
  renderLineRestart();
  const L = S.live || st();
  const link = L.link;
  const dot = $("#link-dot"), txt = $("#link-text"), pill = $("#run-pill");
  if (noRobot()) {  // no robot's link: the line's
    const ln = L.line;
    dot.className = "dot-lg " + (ln && ln.up ? "on" : "off");
    txt.textContent = ln && ln.up ? `line · t ${fmt(ln.time, 2)} s` : "the line is not running";
    pill.classList.add("hidden");
    $("#preview-bar").classList.add("hidden");
    renderContact();
    renderSimStats();
    return;
  }
  if (!st().has_link) { dot.className = "dot-lg off"; txt.textContent = "no link (--no-link)"; }
  else if (link && link.connected && link.t !== null) { dot.className = "dot-lg on"; txt.textContent = `${link.rate.toFixed(0)}/s · t ${link.t.toFixed(2)} s`; }
  else if (link && link.frames) { dot.className = "dot-lg stale"; txt.textContent = `stopped · t ${fmt(link.t, 2)} s`; }
  else { dot.className = "dot-lg off"; txt.textContent = "no runner yet"; }
  const run = link && link.status;
  pill.classList.toggle("hidden", !run);
  if (run) {
    pill.textContent = `${run.state} · ${run.phase} · ${run.command_index + 1}/${run.commands}`;
    pill.className = "pill " + (run.state === "done" ? "good" : run.state === "running" ? "neutral" : "mid");
  }
  const pv = S.live && S.live.selected === st().selected ? S.live.preview : st().preview;
  $("#preview-bar").classList.toggle("hidden", !pv);
  $("#pv-go").disabled = !st().has_link;
  const tl = $("#tab-link");
  tl.textContent = L.drive ? "drive" : "";
  tl.className = "count" + (L.drive ? " warn" : "");
  renderContact();
  renderSimStats();
}

// ---------- the simbar's pace: the line's (or the cell's) loop, else the robot's runner; the studio's own view ----------
// robotnode/perf.py: speed (asked), actual (reached), steps_s, step_ms (of dt_ms), budget (step_ms / (dt / speed)),
// max_speed, parts_ms
function budgetClass(b) { return b === null || b === undefined ? "neutral" : b < 0.7 ? "good" : b < 1 ? "mid" : "bad"; }
function renderSimStats() {
  const L = S.live || st();
  if (!L) return;
  const line = L.line && L.line.up ? L.line.perf : null;
  const sel = st() && st().selected, rt = L.tasks && L.tasks.robots && L.tasks.robots[sel];
  const p = line || (rt && rt.perf) || null;
  const which = line ? (line.parts_ms && "robots" in line.parts_ms ? "cell" : "line") : p ? `${sel}'s runner` : "";
  $("#sim-which").textContent = which;
  const seg = $("#sim-speed");
  seg.classList.toggle("hidden", !line);
  if (line) for (const b of seg.querySelectorAll("button")) b.classList.toggle("active", Number(b.dataset.speed) === line.speed);
  const stp = $("#sim-steps");
  stp.classList.toggle("hidden", !line || which !== "line");
  if (line && line.dt_ms) for (const b of stp.querySelectorAll("button")) b.classList.toggle("active", Math.abs(1000 / line.dt_ms - Number(b.dataset.steps)) < 1);
  const chips = [];
  if (p) {
    const parts = Object.entries(p.parts_ms || {}).map(([k, v]) => `${k} ${v.toFixed(3)} ms`).join(", ");
    const asked = p.speed ? `×${p.speed}` : "as fast as it goes";
    const behind = p.speed && p.actual < 0.95 * p.speed;
    chips.push(h("span", { class: "pill " + (behind ? "bad" : "neutral"), title: `real-time scale: asked ${asked}, reached ×${p.actual} (simulated s a wall second)` }, `×${p.actual.toFixed(2)}`));
    chips.push(h("span", { class: "pill neutral", title: "physics steps a wall second" }, `${Math.round(p.steps_s)} steps/s`));
    chips.push(h("span", { class: "pill neutral", title: `a step's work (wall time) against its simulated dt${parts ? "; " + parts : ""}` }, `${p.step_ms.toFixed(2)} / ${p.dt_ms} ms`));
    chips.push(h("span", { class: "pill " + budgetClass(p.budget), title: `the real-time budget used: a step's work against the time a step may take at ${asked}; it could run ×${p.max_speed}` }, `budget ${Math.round(100 * p.budget)}%`));
    if (p.parcels !== undefined) chips.push(h("span", { class: "pill neutral", title: `parcels on the line; ${p.contacts} contacts` }, `${p.parcels} parcels`));
  }
  const v = L.view;
  if (v) chips.push(h("span", { class: "pill " + budgetClass(v.budget), title: `the studio's own 3D view: its frames a second (30 asked) and a frame's work (the robots, the parcels drawn)` }, `view ${Math.round(v.fps)} fps · ${v.frame_ms.toFixed(1)} ms`));
  $("#sim-chips").replaceChildren(...chips);
}
document.addEventListener("DOMContentLoaded", () => {
  for (const b of document.querySelectorAll("#sim-steps button")) b.addEventListener("click", async () => {
    const r = await act("line_steps", { rate: Number(b.dataset.steps) });
    if (r && r.ok === false) return;
    if (typeof restartNode === "function") await restartNode("steps a second set to " + b.dataset.steps);
  });
  for (const b of document.querySelectorAll("#sim-speed button")) b.addEventListener("click", () => act("line_speed", { speed: Number(b.dataset.speed) }));
});

// ---------- Explore ----------
function treeRows() {  // the robots' rows: a robot, its links, its joints
  const rows = [];
  for (const R of robotsAll()) {
    const byParent = {};
    for (const j of R.urdf_joints) (byParent[j.parent] = byParent[j.parent] || []).push(j);
    const moving = new Set(R.joints.map((j) => j.name));
    const open = !S.collapsed.has("robot:" + R.name);
    rows.push({ kind: "robot", name: R.name, robot: R.name, depth: 1, meta: `${fmt(R.mass, 2)} kg · ${R.joints.length} joints`, has: true, open });
    if (!open) continue;
    const visit = (link, depth) => {
      const L = R.links.find((l) => l.name === link);
      const key = `link:${R.name}/${link}`;
      rows.push({ kind: "link", name: link, robot: R.name, depth, meta: L && L.mass ? `${fmt(L.mass, 3)} kg` : "", has: !!(byParent[link] || []).length, open: !S.collapsed.has(key) });
      if (S.collapsed.has(key)) return;
      for (const j of byParent[link] || []) {
        if (j.type !== "fixed") rows.push({ kind: "joint", name: j.name, robot: R.name, depth: depth + 1, moving: moving.has(j.name), meta: j.type });
        visit(j.child, depth + (j.type === "fixed" ? 1 : 2));
      }
    };
    if (R.root) visit(R.root, 2);
  }
  return rows;
}

// the assets by what they are (the filter's types) and by the automation line they belong to
const ASSET_TYPES = { conveyor: "conveyor", equipment: "equipment", sensor: "sensor", device: "device", safety: "device" };
const assetType = (a) => ASSET_TYPES[a.category] || (a.kind === "conveyor" ? "conveyor" : "equipment");
const TYPE_LABEL = { conveyor: "Conveyors", equipment: "Equipment", sensor: "Sensors", device: "Devices & safety" };
const TYPE_ORDER = ["equipment", "conveyor", "sensor", "device"];
function assetLines(assets) {  // [{name, auto, assets}]: the asset's own group, else the ones that stand together (within 1.6 m) are a line
  const named = new Map(), loose = assets.filter((a) => !a.group);
  for (const a of assets) if (a.group) { if (!named.has(a.group)) named.set(a.group, []); named.get(a.group).push(a); }
  const comp = loose.map((_, i) => i), find = (i) => (comp[i] === i ? i : (comp[i] = find(comp[i])));
  loose.forEach((a, i) => loose.forEach((b, j) => { if (j > i && Math.hypot(a.pos[0] - b.pos[0], a.pos[1] - b.pos[1]) < 1.6) comp[find(j)] = find(i); }));
  const auto = new Map();
  loose.forEach((a, i) => { const r = find(i); if (!auto.has(r)) auto.set(r, []); auto.get(r).push(a); });
  const lines = [...named].map(([name, list]) => ({ name, auto: false, assets: list }));
  [...auto.values()].sort((x, y) => Math.min(...x.map((a) => a.pos[1])) - Math.min(...y.map((a) => a.pos[1])))
    .forEach((list, k) => lines.push({ name: `Line ${k + 1}`, auto: true, assets: list }));
  const order = (a) => TYPE_ORDER.indexOf(assetType(a));
  for (const l of lines) l.assets.sort((x, y) => x.pos[0] - y.pos[0] || order(x) - order(y));   // along the line
  return lines;
}

const jointValue = (robot, name) => {  // a joint's value shown (its robot's pose)
  const R = robotCard(robot);
  if (!R) return "–";
  const k = R.joints.findIndex((j) => j.name === name);
  if (k < 0) return null;
  const lv = rLive(robot);
  const q = robot === st().selected ? qShown() : lv ? lv.q : null;
  return jfmt(R.joints[k], q ? q[k] : null);
};

const TREE_TYPES = [["all", "All"], ["robot", "Robots"], ["equipment", "Equipment"], ["conveyor", "Conveyors"], ["sensor", "Sensors"], ["device", "Devices"], ["world", "World"]];
function renderTree() {
  const s = st(), sel = s.selection, q = S.search.toLowerCase().trim();
  const filtering = S.type !== "all" || !!q;
  const many = robotsAll().length > 1;
  const secs = [];   // {key, label, icon, rows}
  const match = (...t) => !q || t.join(" ").toLowerCase().includes(q);
  // robots (their links and joints: Robots has its own sub-filter)
  if (S.type === "all" || S.type === "robot") {
    let rows;
    if (S.type === "robot" && S.rtype !== "all") {
      const saved = new Set(S.collapsed); S.collapsed.clear(); rows = treeRows(); S.collapsed = saved;
      rows = rows.filter((r) => r.kind === S.rtype && match(r.name, r.robot)).map((r) => ({ ...r, depth: 1 }));
    } else if (q) {
      const saved = new Set(S.collapsed); S.collapsed.clear(); rows = treeRows(); S.collapsed = saved;
      rows = rows.filter((r) => match(r.name, r.robot)).map((r) => ({ ...r, depth: 1 }));
    } else rows = treeRows();
    if (rows.length || !q) secs.push({ key: "sec:robots", label: "Robots", icon: "◆", count: robotsAll().length, rows });
  }
  // the assets: by automation line, or by type
  const assets = (s.world.assets || []).filter((a) => (S.type === "all" || S.type === assetType(a)) && match(a.name, a.asset, a.kind, a.group, a.category));
  const arow = (a) => ({ kind: "asset", name: a.name, depth: 1, meta: a.kind.replace("_", " "), cat: a.category, a });
  if (S.type !== "robot" && S.type !== "world") {
    if (S.group === "type") {
      for (const t of TYPE_ORDER) { const list = assets.filter((a) => assetType(a) === t); if (list.length) secs.push({ key: "sec:type:" + t, label: TYPE_LABEL[t], icon: "▤", count: list.length, rows: list.map(arow) }); }
    } else {
      const keep = new Set(assets.map((x) => x.name));   // the lines are made from every asset, then filtered
      for (const l of assetLines(s.world.assets || [])) {
        const list = l.assets.filter((x) => keep.has(x.name));
        if (list.length) secs.push({ key: "sec:line:" + l.name, label: l.name, icon: "⛓", count: list.length, hint: l.auto ? "auto: by position (Explore: pick an asset, its line)" : "", rows: list.map(arow) });
      }
    }
  }
  // the world's objects
  if (S.type === "all" || S.type === "world") {
    const objs = s.world.objects.filter((o) => match(o.name, o.shape));
    if (objs.length || !q) secs.push({ key: "sec:world", label: "World", icon: "▦", count: objs.length, hint: s.world.ground ? "+ ground" : "",
      rows: objs.map((o) => ({ kind: "object", name: o.name, depth: 1, meta: o.shape, color: o.color })) });
  }
  const icon = { robot: "◆", link: "▣", joint: "⟳", object: "■", asset: "▤" };
  const out = [];
  for (const sec of secs) {
    const hasSel = !!sel && sec.rows.some((r) => r.kind === sel.kind && r.name === sel.name && (r.kind === "object" || r.kind === "asset"));
    const open = filtering || hasSel || !S.collapsed.has(sec.key);   // the chosen one's section stays open
    out.push(h("div", { class: "row sec", onclick: () => { if (filtering) return; S.collapsed.has(sec.key) ? S.collapsed.delete(sec.key) : S.collapsed.add(sec.key); renderTree(); } },
      h("span", { class: "twisty" }, open ? "▾" : "▸"), h("span", { class: "icon" }, sec.icon), h("span", { class: "name" }, sec.label),
      sec.hint ? h("span", { class: "hint", title: sec.hint }, sec.hint) : null, h("span", { class: "count-badge" }, String(sec.count))));
    if (!open) continue;
    if (!sec.rows.length) out.push(h("div", { class: "empty", style: "padding-left:30px" }, "none"));
    for (const r of sec.rows) {
      const selected = r.kind === "robot" ? r.name === s.selected && (!sel || sel.kind === "robot")
        : sel && sel.kind === r.kind && sel.name === r.name && (r.kind === "object" || r.kind === "asset" || sel.robot === r.robot);
      const meta = r.kind === "joint" ? (jointValue(r.robot, r.name) ?? r.meta) : r.meta;
      const key = r.kind === "robot" ? "robot:" + r.name : `link:${r.robot}/${r.name}`;
      const twisty = (r.kind === "link" || r.kind === "robot") && r.has && !(filtering && S.rtype !== "all") ? (r.open ? "▾" : "▸") : "";
      out.push(h("div", {
        class: `row ${r.kind}${selected ? " selected" : ""}${r.kind === "robot" && r.name === s.selected ? " current" : ""}`, style: `padding-left:${10 + r.depth * 14}px`,
        onclick: (ev) => {
          if (ev.target.classList.contains("twisty") && twisty) {
            S.collapsed.has(key) ? S.collapsed.delete(key) : S.collapsed.add(key);
            return renderTree();
          }
          if (r.kind === "robot") { S.collapsed.delete(key); return select({ kind: "robot", name: r.name }); }
          select(selected ? null : { kind: r.kind, name: r.name, robot: r.robot });
        },
      }, h("span", { class: "twisty" }, twisty),
        r.kind === "object" ? h("span", { class: "dot", style: `background:${hex(r.color)}` })
          : r.kind === "asset" ? h("span", { class: "icon", title: r.cat }, partIcon(r.a.asset, r.a.kind, r.cat)) : h("span", { class: "icon" }, icon[r.kind]),
        h("span", { class: "name" }, r.name),
        r.kind === "robot" && many && r.name === s.selected ? h("span", { class: "tag" }, "shown") : null,
        (r.kind === "joint" || r.kind === "link") && filtering && many ? h("span", { class: "tag" }, r.robot) : null,
        r.kind === "joint" && !r.moving ? h("span", { class: "tag" }, "not driven") : null,
        h("span", { class: "meta", "data-joint": r.kind === "joint" ? `${r.robot}/${r.name}` : null }, meta)));
    }
  }
  $("#tree").replaceChildren(...(out.length ? out : [h("div", { class: "empty" }, "Nothing matches.")]));
}

async function select(sel) {
  if (S.state) { S.state.selection = sel || null; renderDetails(); renderTree(); }   // at once; the server's answer follows
  await act("select", sel || {});
  await loadState();   // at once: the "state" event can come late behind the live ones
  if (sel) $("#details").scrollIntoView({ block: "nearest", behavior: "smooth" });
}

let jointTimer = null, jointPending = null;
function sendJoint(name, value, final) {
  jointPending = { name, value };
  if (final) { clearTimeout(jointTimer); jointTimer = null; act("joint", jointPending); jointPending = null; return; }
  if (jointTimer) return;
  jointTimer = setTimeout(() => { jointTimer = null; if (jointPending) { act("joint", jointPending); jointPending = null; } }, 50);
}

function jointRow(j, k) {
  const v = qShown()[k];
  const lo = j.lower ?? -Math.PI, hi = j.upper ?? Math.PI;
  const out = h("span", { class: "jv", "data-jv": j.name }, jfmt(j, v));
  const range = h("input", {
    type: "range", min: lo, max: hi, step: (hi - lo) / 1000, value: v, "data-jr": j.name,
    oninput: (ev) => { S.dragging = true; out.textContent = jfmt(j, +ev.target.value); sendJoint(j.name, +ev.target.value, false); },
    onchange: (ev) => { S.dragging = false; sendJoint(j.name, +ev.target.value, true); },
  });
  return h("div", { class: "jrow", title: `${j.name}: ${jfmt(j, lo)} to ${jfmt(j, hi)}${j.placeholder ? " (a full turn or more: real stops or a placeholder?)" : ""}` },
    h("span", { class: "jn" }, j.name), range, out);
}

// a detail card with two faces: what it does now (Control) and where it is and what it is made of (Design)
function detSwitch(control, design) {
  const cp = h("div", { class: "dt-pane" }, ...control), dp = h("div", { class: "dt-pane" }, ...design);
  const keys = ["control", "design"], btns = keys.map((k) => h("button", { onclick: () => { S.detTab = k; apply(); } }, k === "control" ? "Control" : "Design"));
  const apply = () => {
    cp.classList.toggle("hidden", S.detTab === "design"); dp.classList.toggle("hidden", S.detTab !== "design");
    btns.forEach((b, i) => b.classList.toggle("active", (S.detTab === "design") === (keys[i] === "design")));
  };
  apply();
  return [h("span", { class: "seg small dt-seg" }, ...btns), cp, dp];
}

function poseCard() {
  const s = st();
  return h("div", {},
    h("div", { class: "d-head" }, h("span", { class: "d-kind" }, "robot"), h("span", { class: "d-title" }, s.robot.name),
      h("span", { class: "hint" }, s.offline ? "no state from the robot: the robot shows the sliders"
        : s.preview ? "the preview (orange, see-through): the robot stays where it is" : "the robot as it is: a slider starts a preview")),
    baseEditor(s.robot), h("div", { class: "section-title" }, "pose"),
    ...s.robot.joints.map((j, k) => jointRow(j, k)),
    h("div", { class: "sel-actions" },
      s.preview && !s.offline ? h("button", { class: "btn small primary", onclick: () => act("preview_go"), title: "a home task to these joints" }, "Move the robot there") : null,
      s.preview ? h("button", { class: "btn small", onclick: () => act("preview", { on: false }) }, "Clear the preview") : null,
      h("button", { class: "btn small", onclick: () => act("initial") }, "Initial pose"),
      h("button", { class: "btn small", disabled: !s.has_link, onclick: () => act("from_robot"), title: "the sliders to the robot's measured pose" }, "From the robot")));
}

function renderDetails() {
  const s = st(), sel = s.selection, d = $("#details");
  if (!sel) { d.replaceChildren(worldCard()); if (typeof renderLineLive === "function") renderLineLive(); return; }
  const R = (sel.robot && robotCard(sel.robot)) || s.robot;
  if (sel.kind === "joint") {
    const uj = R.urdf_joints.find((j) => j.name === sel.name);
    const k = R.joints.findIndex((j) => j.name === sel.name);
    const j = R.joints[k];
    return d.replaceChildren(
      h("div", { class: "d-head" }, h("span", { class: "d-kind" }, "joint"), h("span", { class: "d-title" }, sel.name), h("span", { class: "hint" }, R.name)),
      j ? jointRow(j, k) : h("div", { class: "hint" }, "not driven by the config (robot.joints)"),
      kv(["type", uj.type], ["parent → child", `${uj.parent} → ${uj.child}`], ["axis", vec(uj.axis, 3)], ["origin xyz", vec(uj.xyz, 4)],
        ["origin rpy", vec(uj.rpy, 4)], ["limits", j ? `${jfmt(j, j.lower)} … ${jfmt(j, j.upper)}${j.placeholder ? " ⚠ full turn" : ""}` : `${fmt(uj.lower)} … ${fmt(uj.upper)}`],
        ["effort", uj.effort !== null ? `${fmt(uj.effort, 1)} N m` : "–"], ["velocity", uj.velocity !== null ? `${fmt(uj.velocity, 2)} rad/s` : "–"],
        ["initial", j ? jfmt(j, j.initial) : "–"]));
  }
  if (sel.kind === "link") {
    const L = R.links.find((l) => l.name === sel.name);
    const up = R.urdf_joints.find((j) => j.child === sel.name);
    const I = L.inertia;
    return d.replaceChildren(
      h("div", { class: "d-head" }, h("span", { class: "d-kind" }, "link"), h("span", { class: "d-title" }, sel.name), h("span", { class: "hint" }, R.name)),
      kv(["mass", `${fmt(L.mass, 4)} kg`], ["centre of mass", vec(L.com, 4)],
        ["inertia", I ? `ixx ${I[0].toExponential(2)}, iyy ${I[1].toExponential(2)}, izz ${I[2].toExponential(2)}` : "–"],
        ["products", I ? `ixy ${I[3].toExponential(2)}, ixz ${I[4].toExponential(2)}, iyz ${I[5].toExponential(2)}` : "–"],
        ["shapes", `${L.visuals} visual, ${L.collisions} collision`], ["parent joint", up ? `${up.name} (${up.type})` : "root"]));
  }
  if (sel.kind === "asset") {
    const a = (s.world.assets || []).find((x) => x.name === sel.name);
    if (!a) return d.replaceChildren(poseCard());
    d.replaceChildren(
      h("div", { class: "d-head" }, h("span", { class: "d-kind" }, "asset"), h("span", { class: "d-title" }, a.name), h("span", { class: "hint" }, `${a.asset} · ${a.category}`)),
      ...detSwitch([kv(["kind", a.kind], ["parts", a.parts]),
        ...a.sensors.map((w) => h("div", { class: "sensor-live", "data-sensor": w.name }, sensorLine(w))),
        typeof buildDevice === "function" ? buildDevice(a, { ...((S.state.world.library || []).find((x) => x.name === a.asset) || {}).params, ...a.params }) : null],
        [assetEditor(a)]));
    if (typeof updateDevices === "function") updateDevices();
    return;
  }
  if (sel.kind === "object") {
    const o = s.world.objects.find((x) => x.name === sel.name);
    if (!o) return d.replaceChildren(poseCard());
    return d.replaceChildren(
      h("div", { class: "d-head" }, h("span", { class: "d-kind" }, "object"), h("span", { class: "d-title" }, o.name)),
      objectEditor(o));
  }
  d.replaceChildren(poseCard());
}

// the live values without rebuilding the controls (a slider being dragged keeps its place)
function updateLiveValues() {
  if (noRobot()) return;
  const s = st();
  if (!s) return;
  const q = qShown();
  s.robot.joints.forEach((j, k) => {  // the selected robot's sliders
    for (const el of $$(`[data-jv="${CSS.escape(j.name)}"]`)) el.textContent = jfmt(j, q[k]);
    if (!S.dragging) for (const el of $$(`[data-jr="${CSS.escape(j.name)}"]`)) el.value = q[k];
  });
  for (const el of $$("[data-joint]")) {  // every robot's joints in the tree
    const [robot, name] = el.dataset.joint.split("/");
    const v = jointValue(robot, name);
    if (v !== null) el.textContent = v;
  }
}

// ---------- Project ----------
// ---------- the sensors' values (link.sensors, every robot's runner) ----------
function sensorValues() {  // every runner's: a world sensor blocked when any sees it blocked (as app.py's)
  const out = {};
  for (const r of robotsAll()) {
    const lv = rLive(r.name);
    for (const [k, v] of Object.entries((lv && lv.sensors) || {})) {
      if (!(k in out) || out[k] === null) out[k] = v;
      else if (v !== null) out[k] = k.endsWith(".distance") ? Math.min(out[k], v) : Math.max(out[k], v);
    }
  }
  return out;
}

function sensorLine(w) {  // a world sensor: its beams, blocked or clear
  const v = sensorValues();
  if (w.kind === "ir_sensor") {
    const b = v[`${w.name}.blocked`];
    return h("span", {}, h("b", {}, w.name), " IR ", b === undefined ? h("span", { class: "hint" }, "no value (no runner)")
      : h("span", { class: "pill " + (b > 0.5 ? "bad" : "good") }, b > 0.5 ? `blocked at ${fmt(v[`${w.name}.distance`], 3)} m` : "clear"));
  }
  const n = v[`${w.name}.count`];
  const cells = Array.from({ length: w.beams }, (_, k) => h("i", { class: (v[`${w.name}.b${String(k).padStart(2, "0")}`] || 0) > 0.5 ? "on" : "" }));
  return h("span", {}, h("b", {}, w.name), ` banner ${w.beams} beams `, n === undefined ? h("span", { class: "hint" }, "no value (no runner)")
    : h("span", { class: "pill " + (n > 0 ? "bad" : "good") }, `${n} blocked`), h("span", { class: "beams" }, ...cells));
}

function updateSensorLive() {
  if (noRobot()) return;
  const s = st();
  if (!s) return;
  for (const el of $$("[data-sensor]")) {
    const w = (s.world.assets || []).flatMap((a) => a.sensors).find((x) => x.name === el.dataset.sensor);
    if (w) el.replaceChildren(sensorLine(w));
  }
  if (S.tab === "diag") renderSensorCard();
}

function renderSensorCard() {
  const s = st(), lv = rLive(s.selected), v = (lv && lv.sensors) || {};
  const robot = (s.robot.sensors || []).map((x) => x.name);
  const names = Object.keys(v).filter((k) => robot.includes(k.split(".")[0]));
  $("#sensor-card").replaceChildren(h("div", { class: "card-title" }, `${s.robot.name}: sensors `, h("span", { class: "hint" }, `${s.robot.config.link.sensors || "link.sensors"}: the robot's (sensors:) and the world's`)),
    names.length ? h("div", { class: "kv" }, ...names.flatMap((k) => [h("span", { class: "k" }, k), h("span", { class: "v mono" }, fmt(v[k], 3))]))
      : h("div", { class: "hint" }, robot.length ? "no values yet (is its runner running?)" : "no robot sensors in its config (sensors:)"),
    ...(s.world.assets || []).flatMap((a) => a.sensors).map((w) => h("div", { class: "sensor-live", "data-sensor": w.name }, sensorLine(w))));
}

// ---------- Editors (Explore's detail cards) ----------
function assetEditor(a) {
  const s = st(), assets = s.world.assets || [], lib = s.world.library || [];
  const upd = (fields) => act("asset_update", { name: a.name, fields });
  const xyz = (vals, step, onset, scale = 1) => h("span", { class: "xyz" }, ...vals.map((v, i) => [h("span", { class: "ax" }, "xyz"[i]),
    h("input", { class: "num", type: "number", step, value: +(v * scale).toFixed(4), onchange: (ev) => { const nv = vals.map((x) => x * scale); nv[i] = +ev.target.value; onset(nv.map((x) => x / scale)); } })]).flat());
  const libEntry = lib.find((x) => x.name === a.asset);
  const params = libEntry ? { ...libEntry.params, ...a.params } : a.params;
  const setParam = (k, v) => { const p = { ...a.params, [k]: v }; upd({ params: p }); };
  return h("div", { class: "editor" }, h("div", { class: "hint" }, "or drag it: in the 2D plan, or by its arrows in the 3D view (Edit)"),
    h("div", { class: "form" },
      h("label", {}, "name"), h("input", { class: "text", type: "text", value: a.name, onchange: (ev) => upd({ name: ev.target.value.trim() }) }),
      h("label", { title: "the automation line (or cell) it belongs to; Explore groups by it (empty: by position)" }, "line"),
      h("input", { class: "text", type: "text", value: a.group || "", placeholder: "auto", list: "ly-groups", onchange: (ev) => upd({ group: ev.target.value.trim() }) }),
      h("datalist", { id: "ly-groups" }, ...[...new Set(assets.map((x) => x.group).filter(Boolean))].map((g) => h("option", { value: g }))),
      h("label", {}, "position m"), xyz(a.pos, 0.05, (p) => upd({ pos: p })),
      h("label", {}, "rpy deg"), xyz(a.rpy, 5, (r) => upd({ rpy: r }), DEG)),
    libEntry && Object.keys(params).length ? h("div", { class: "section-title" }, "numbers ", h("span", { class: "hint" }, "m, m/s, degrees; bold: changed from the library's")) : null,
    libEntry ? h("div", { class: "rp-grid" }, ...Object.entries(params).map(([k, v]) => h("label", { title: k },
      h("span", { style: k in a.params ? "font-weight:650;color:var(--text)" : null }, k),
      (libEntry.choices || {})[k] ? h("select", { onchange: (ev) => setParam(k, typeof v === "number" ? +ev.target.value : ev.target.value) },
        ...libEntry.choices[k].map((c) => h("option", { value: c, selected: String(c) === String(v) ? true : null }, String(c))))
        : typeof v === "number" ? h("input", { class: "num tiny", type: "number", step: "any", value: v, onchange: (ev) => setParam(k, +ev.target.value) })
          : h("input", { class: "text", type: "text", value: v ?? "", style: "width:90px", onchange: (ev) => setParam(k, ev.target.value) })))) : null,
    h("div", { class: "sel-actions" },
      Object.keys(a.params).length ? h("button", { class: "btn small", onclick: () => upd({ params: {} }) }, "The library's numbers") : null,
      h("button", { class: "btn small", title: "a copy beside it (Ctrl+D)", onclick: () => act("asset_duplicate", { name: a.name }) }, "Duplicate"),
      h("button", { class: "btn small danger", onclick: () => act("asset_remove", { name: a.name }) }, "Remove")));
}

function objectEditor(o) {
  const s = st();
  const upd = (fields) => act("world_update", { name: o.name, fields });
  const xyz = (vals, step, onset, scale = 1) => h("span", { class: "xyz" }, ...vals.map((v, i) => [
    h("span", { class: "ax" }, "xyz"[i]),
    h("input", { class: "num", type: "number", step, value: +(v * scale).toFixed(4), onchange: (ev) => { const nv = vals.map((x) => x * scale); nv[i] = +ev.target.value; onset(nv.map((x) => x / scale)); } })]).flat());
  const sizeLabels = { box: ["x", "y", "z"], cylinder: ["radius", "height"], sphere: ["radius"] }[o.shape];
  return h("div", { class: "editor" }, h("div", { class: "hint" }, "or drag it: in the 2D plan, or by its arrows in the 3D view (Edit)"),
    h("div", { class: "form" },
      h("label", {}, "name"), h("input", { class: "text", type: "text", value: o.name, onchange: (ev) => upd({ name: ev.target.value.trim() }) }),
      h("label", {}, "shape"), h("span", { class: "seg small" }, ...Object.keys(s.world.shapes).map((sh) =>
        h("button", { class: sh === o.shape ? "active" : "", onclick: () => upd({ shape: sh }) }, sh))),
      h("label", {}, "size m"), h("span", { class: "xyz" }, ...o.size.map((v, i) => [h("span", { class: "hint" }, sizeLabels[i]),
        h("input", { class: "num", type: "number", step: 0.01, min: 0.001, value: v, onchange: (ev) => { const sz = [...o.size]; sz[i] = +ev.target.value; upd({ size: sz }); } })]).flat()),
      h("label", {}, "position m"), xyz(o.pos, 0.01, (p) => upd({ pos: p })),
      h("label", {}, "rpy deg"), xyz(o.rpy, 1, (r) => upd({ rpy: r }), DEG),
      h("label", {}, "colour"), h("input", { type: "color", value: hex(o.color), onchange: (ev) => upd({ color: unhex(ev.target.value) }) }),
      h("label", {}, "collision"), h("label", { class: "switch mini" }, h("input", { type: "checkbox", checked: o.collision, onchange: (ev) => upd({ collision: ev.target.checked }) }), h("span"),
        o.collision ? "the robot collides with it" : "shown only")),
    h("div", { class: "sel-actions" },
      h("button", { class: "btn small", onclick: () => act("world_duplicate", { name: o.name }) }, "Duplicate"),
      h("button", { class: "btn small danger", onclick: () => act("world_remove", { name: o.name }) }, "Remove")));
}

// robots come and go by the project file, and the project opens again with its nodes (worldstudio/robots.py): this page reloads itself then
async function robotChange(name, body, ask) {
  if (!confirm(ask + " The project is saved" + (st().project.dirty ? " with your other changes" : "") + " and opens again: its robots stop and start.")) return false;
  toast("info", "opening the project again…");
  S.opening = true;
  const r = await act(name, body);
  if (r.ok) location.reload(); else S.opening = false;
  return r.ok;
}
const robotRemove = (name) => st().studio && st().project.file ? h("button", { class: "btn small danger", title: "take this robot out of the project; its config file stays",
  onclick: () => robotChange("workspace_robot_remove", { name }, `Take ${name} out of the project?`) }, "Remove") : null;
const saveRestart = () => h("button", { class: "btn small", onclick: async () => { const s = await act("save"); if (s.ok) await restartAll(); } }, "Save and restart");
function baseEditor(r) {   // where a robot stands (its base, the world frame)
  return h("div", { class: "editor" }, h("div", { class: "hint" }, "its base in the world frame, m; or drag it: in the 2D plan, or by its arrows in the 3D view (Edit)"),
    h("div", { class: "xyz" }, ...r.base_pos.map((v, i) => [h("span", { class: "ax" }, "xyz"[i]),
      h("input", { class: "num tiny", type: "number", step: 0.05, value: +v.toFixed(4),
        onchange: (ev) => { const p = [...r.base_pos]; p[i] = +ev.target.value; act("robot_base", { robot: r.name, pos: p }); } })]).flat()),
    r.moved ? h("div", { class: "hint warn-text" }, "moved here only: the simulation has it at the old place until the project is saved and its nodes start again ",
      st().studio ? saveRestart() : null) : null,
    h("div", { class: "sel-actions" }, h("button", { class: "btn small ghost", onclick: () => act("view", { view: "iso", robot: r.name }) }, "Look at it"), robotRemove(r.name)));
}

// ---------- Kinematics ----------
function kinCards() {
  const s = st();
  const tipOf = (r) => { const lv = rLive(r.name); return lv ? lv.tip : null; };
  const sig = s.selected + s.robots.map((r) => r.name).join();
  const box = $("#kin-robots");
  if (box.dataset.sig !== sig) {
    box.dataset.sig = sig;
    box.replaceChildren(...s.robots.map((r) => rcard(r, h("div", { class: "kv", "data-kin": r.name }))));
  }
  for (const r of s.robots) {
    const el = box.querySelector(`[data-kin="${CSS.escape(r.name)}"]`), t = tipOf(r);
    if (!el) continue;
    el.replaceChildren(...(t ? [h("span", { class: "k" }, t.frame), h("span", { class: "v mono" }, vec(t.pos, 3) + " m"),
      h("span", { class: "k" }, "rpy"), h("span", { class: "v mono" }, vec(t.rpy.map((x) => x * DEG), 1) + "°"),
      h("span", { class: "k" }, "manipulability"), h("span", { class: "v mono" }, fmt(t.manipulability, 4))]
      : [h("span", { class: "k" }, "tool"), h("span", { class: "v" }, r.tip ? "…" : "no tip frame")]));
  }
}

function renderKin() {
  kinCards();
  const s = st(), tip = (S.live && S.live.selected === s.selected && S.live.tip) || s.tip;
  if (!tip) {
    $("#kin-tip").replaceChildren(h("div", { class: "card-title" }, "Tool frame"), h("div", { class: "hint" }, "no tip frame (robot.tip) in the config"));
  } else {
    $("#kin-tip").replaceChildren(h("div", { class: "card-title" }, `${s.robot.name}: ${tip.frame} `, h("span", { class: "hint" }, "in the robot's base frame, at the pose shown")),
      kv(["position", vec(tip.pos, 4) + " m"], ["rpy", vec(tip.rpy.map((x) => x * DEG), 2) + "°"],
        ["singular values", vec(tip.sv, 3)], ["manipulability", fmt(tip.manipulability, 5)],
        ["condition", tip.condition === null ? "singular" : fmt(tip.condition, 1)]));
  }
  $("#ik-target").checked = !!s.target.on;
  $("#ik-ori").checked = !!s.target.orientation;
  if (s.target.error) $("#ik-out").textContent = "target: " + s.target.error;
  const pts = s.config.controller.points;
  $("#kin-points").replaceChildren(h("div", { class: "card-title" }, "The controller's points ", h("span", { class: "hint" }, `${s.config.controller.kind}: go puts the sliders there by IK`)),
    pts.length ? h("table", { class: "t" }, h("tr", {}, h("th", {}, "#"), h("th", {}, "position m"), h("th", {}, "rpy deg"), h("th", {})),
      ...pts.map((p, k) => h("tr", {}, h("td", {}, k + 1), h("td", { class: "mono" }, vec(p.pos, 3)), h("td", { class: "mono" }, p.rpy ? vec(p.rpy.map((x) => x * DEG), 1) : "the start's"),
        h("td", {}, h("button", { class: "btn small", onclick: () => solve(p.pos, p.rpy) }, "go"))))) : h("div", { class: "hint" }, "none"));
}

async function solve(pos, rpy) {
  const r = await act("ik", { pos, rpy });
  if (r.ok) $("#ik-out").textContent = `solved: ${fmt(r.error_mm, 3)} mm, ${fmt(r.error_rad, 5)} rad off`;
}

// ---------- Link ----------
function linkCards() {
  renderSensorCard();
  const s = st(), box = $("#link-robots");
  const sig = s.selected + s.robots.map((r) => r.name + r.drive).join();
  if (box.dataset.sig !== sig) {
    box.dataset.sig = sig;
    box.replaceChildren(...s.robots.map((r) => rcard(r, h("div", { class: "kv", "data-lk": r.name }),
      h("label", { class: "switch mini", title: "the sliders as JointCommand (only while no controller runs)" },
        h("input", { type: "checkbox", checked: !!r.drive, disabled: !r.has_link, onchange: (ev) => setDrive(ev.target, r.name) }), h("span"), "drive"))));
  }
  for (const r of s.robots) {
    const el = box.querySelector(`[data-lk="${CSS.escape(r.name)}"]`), lv = rLive(r.name), ln = lv && lv.link, run = ln && ln.status;
    if (!el) continue;
    el.replaceChildren(h("span", { class: "k" }, "state"), h("span", { class: "v" }, `${r.config.link.state}: ${linkText(ln)}`),
      h("span", { class: "k" }, "controller"), h("span", { class: "v" }, run ? `${run.state} · ${run.phase}` : "no run status"));
  }
}

function renderLink() {
  linkCards();
  const s = st(), L = (S.live && S.live.selected === s.selected) ? S.live : s, link = L.link, c = s.config.link;
  const mode = link && link.broadcast === true ? "broadcast (every reader gets every state)" : link && link.broadcast === false ? "queue (one reader)" : "–";
  $("#link-card").replaceChildren(h("div", { class: "card-title" }, `${s.robot.name}: data link `, h("span", { class: "hint" }, "linkmsg on fastmq")),
    kv(["state", c.state], ["command", c.command], ["status", c.status],
      ["joint names", Object.keys(c.joints).length ? Object.entries(c.joints).map(([a, b]) => `${a}→${b}`).join(", ") : "the robot's"],
      ...(c.state_copies.length ? [["state copies", c.state_copies.join(", ")]] : [])),
    !s.has_link ? h("div", { class: "hint" }, "not following: started with --no-link") :
      kv(["reading", link ? link.topic : "–"], ["mode", mode], ["connected", link && link.connected ? "yes" : "no"],
        ["rate", link ? `${link.rate.toFixed(0)} states/s` : "–"], ["time", link && link.t !== null ? `${link.t.toFixed(3)} s` : "–"],
        ["states read", link ? link.frames : "–"], ["missed", link ? link.missed : "–"]),
    link && link.note ? h("div", { class: "issue warning" }, h("b", {}, "note"), link.note) : null);
  const run = link && link.status;
  $("#run-card").replaceChildren(h("div", { class: "card-title" }, "Run ", h("span", { class: "hint" }, "the controller's RunStatus")),
    run ? h("div", {}, h("div", { class: "status-big" }, `${run.state} · ${run.phase}`),
      kv(["command", `${run.command_index + 1} of ${run.commands}: ${run.command}`], ["where", run.where || "–"], ["t", `${fmt(run.t, 3)} s`]),
      run.message ? h("div", { class: "issue warning" }, h("b", {}, "message"), run.message) : null) : h("div", { class: "hint" }, "no run status yet (no controller)"));
  $("#drive-card").replaceChildren(h("div", { class: "card-title" }, "Drive ", h("span", { class: "hint" }, "the preview (the sliders) as JointCommand, at most controller.max_speed; only while no controller runs")),
    h("label", { class: "switch" }, h("input", { type: "checkbox", checked: !!L.drive, disabled: !s.has_link, onchange: (ev) => setDrive(ev.target, null) }), h("span"),
      L.drive ? "driving the robot" : "not driving"),
    h("div", { class: "hint" }, s.drive_note || "fastmq allows one writer a topic: refused while a controller runs (and a controller started later is refused while this drives)."));
}

// ---------- Checks ----------
function renderChecks() {
  const s = st(), rep = s.report;
  $("#btn-verify").disabled = s.verifying;
  $("#verify-who").textContent = s.robot.name;
  $("#verify-state").textContent = s.verifying ? "verifying…" : rep ? `${s.robot.name}: ${rep.errors} errors, ${rep.warnings} warnings` : "not run";
  $("#check-robots").replaceChildren(...s.robots.map((r) => rcard(r, h("div", { class: "row-actions" },
    r.verifying ? h("span", { class: "pill neutral" }, "verifying…") : !r.report ? h("span", { class: "hint" }, "not verified")
      : h("span", { class: "pill " + (r.report.errors ? "bad" : r.report.warnings ? "mid" : "good") }, `${r.report.errors} errors · ${r.report.warnings} warnings`),
    h("button", { class: "btn small", style: "margin-left:auto", disabled: r.verifying, onclick: () => act("verify", { robot: r.name }) }, "Verify")))));
  const cls = { ok: "info", warn: "warning", error: "error" };
  $("#report").classList.toggle("hidden", !rep);
  if (!rep) return;
  $("#report").replaceChildren(h("div", { class: "card-title" }, `Report: ${s.robot.name}`),
    ...rep.findings.map((f) => h("div", { class: `issue ${cls[f.level]}` }, h("b", {}, f.check), h("span", {}, f.message))));
}

// ---------- state and events ----------
// a project without robots (parcels and belts): the robot tabs hidden, the world's, the line's and the fieldbus's kept
const ROBOT_TABS = ["diag", "control"];   // Tasks and Monitor stay: Nodes and Devices are the project's (a line has nodes and devices, no robot)
const noRobot = () => !(st() && st().robot);
function worldCard() {  // nothing chosen: the world at a glance, each row a way in
  const s = st(), w = s.world, assets = w.assets || [], objs = w.objects || [];
  const row = (label, n, onclick) => h("button", { class: "wl-row", onclick }, h("span", {}, label), h("span", { class: "count-badge" }, String(n)));
  const lines = assetLines(assets);
  return h("div", {},
    h("div", { class: "d-head" }, h("span", { class: "d-kind" }, "world"), h("span", { class: "d-title" }, (s.project && s.project.name) || "the cell"),
      h("span", { class: "hint" }, "nothing chosen: click a part in the 3D view or a row")),
    kv(["robots", String(s.robots.length)], ["assets", String(assets.length)], ["objects", `${objs.length}${w.ground ? " and the ground" : ""}`],
      ["lines", String(lines.length)], ["active robot", s.robot ? s.robot.name : "–"]),
    s.robots.length ? h("div", { class: "section-title" }, "robots") : null,
    ...s.robots.map((r) => row(`${r.name}${s.robot && s.robot.name === r.name ? " (shown)" : ""}`, r.joints.length + " joints", () => select({ kind: "robot", name: r.name }))),
    lines.length ? h("div", { class: "section-title" }, "lines") : null,
    ...lines.map((l) => row(l.name, l.assets.length, () => select({ kind: "asset", name: l.assets[0].name }))),
    objs.length ? h("div", { class: "section-title" }, "objects") : null,
    ...objs.map((o) => row(o.name, o.shape, () => select({ kind: "object", name: o.name }))),
    lineCard(),
    h("div", { class: "section-title" }, "add to the world ", h("span", { class: "hint" }, "parts: Layout, Place")),
    h("div", { class: "sel-actions" }, ...["box", "cylinder", "sphere"].map((sh) => h("button", { class: "btn small", onclick: () => act("world_add", { shape: sh }) }, "+ " + sh)),
      h("label", { class: "switch mini", style: "margin-left:auto" }, h("input", { type: "checkbox", checked: w.ground, onchange: (ev) => act("ground", { on: ev.target.checked }) }), h("span"), "ground")));
}
function noRobotCard() {
  const s = st(), line = s.line;
  return h("div", { class: "card" }, h("div", { class: "card-title" }, "No robots in this project"),
    h("div", { class: "hint" }, `${s.world.assets.length} assets, ${s.world.objects.length} objects${line ? "; its line: the Line tab" : ""}. ` +
      "Choose one in the tree or the 3D view; add robots in the project file (robots:)."));
}
function renderAll() {
  if (!st()) return;
  document.body.classList.toggle("no-robot", noRobot());
  if (noRobot() && ROBOT_TABS.includes(S.tab)) openTab("explore");
  renderTop(); renderRobotbar(); renderLinkbar(); renderTree(); renderDetails(); renderProject();
  if (S.tab === "fieldbus" && typeof renderFieldbusSignals === "function" && typeof FB !== "undefined" && FB.model) renderFieldbusSignals();
  if (typeof renderStudio === "function") renderStudio();
  if (S.tab === "design" && typeof cadModeDraw === "function" && !CC.modeBusy) cadModeDraw();
  if (noRobot()) {
    if (typeof renderLayout === "function") renderLayout();
    if (typeof renderFieldbus === "function" && S.tab === "fieldbus") renderFieldbus();
    return;
  }
  renderKin(); renderLink(); renderChecks();
  renderTeleop();
  if (typeof renderReplay === "function") renderReplay();
  if (typeof renderTasks === "function") renderTasks();
  if (typeof renderMonitor === "function") renderMonitor();
  if (typeof ltRender === "function") ltRender();
  if (typeof agDraw === "function") agDraw();
  if (typeof renderLayout === "function") renderLayout();
  if (typeof renderFieldbus === "function" && S.tab === "fieldbus") renderFieldbus();
}

async function loadState() {
  const s = await api("/api/state");
  if (!s || !s.project) return;
  if (!S.state) for (const r of s.robots.slice(1)) S.collapsed.add("robot:" + r.name);  // the other robots folded at first
  const robotChanged = S.state && S.state.selected !== s.selected;
  const selKey = (x) => (x && x.selection ? `${x.selection.kind}:${x.selection.robot || ""}/${x.selection.name}` : "");
  const picked = S.state && selKey(S.state) !== selKey(s) && s.selection && !["explore", "layout"].includes(S.tab);  // chosen in the 3D view
  S.state = s;
  S.live = null;
  if (robotChanged && typeof robotSwitched === "function") robotSwitched();
  renderAll();
  if (picked) openTab("explore");   // a pick in the 3D view shows its card
  if (s.selection && selKey(s) !== S.revealed) {
    S.revealed = selKey(s);
    requestAnimationFrame(() => {
      $("#tree .row.selected")?.scrollIntoView({ block: "nearest" });
      $("#details").scrollIntoView({ block: "nearest" });
    });
  }
}

// Esc: nothing chosen (not while typing, nor while a Layout tool takes Esc for itself)
function escClears(ev) {
  if (ev.key !== "Escape" || ev.defaultPrevented) return;
  const t = ev.target, tag = (t && t.tagName) || "";
  if (/^(INPUT|TEXTAREA|SELECT)$/.test(tag) || (t && t.isContentEditable)) return;
  if (document.querySelector("#ly-toolbar:not(.hidden)")) return;
  if (st() && st().selection) select(null);
}
document.addEventListener("keydown", escClears);
$("#viser").addEventListener("load", () => { try { $("#viser").contentDocument.addEventListener("keydown", escClears); } catch (e) { /* another origin */ } });

for (const b of document.querySelectorAll("#mode-seg button")) b.addEventListener("click", async () => { await act("set_mode", { mode: b.dataset.mode }); await loadState(); });

let stateTimer = null;
function onEvent(ev) {
  if (typeof connSeen === "function") connSeen(ev);   // conn.js: the link's statistic
  if (ev.type === "state") {  // something changed: read it once (several close together are one read)
    clearTimeout(stateTimer);
    stateTimer = setTimeout(loadState, 30);
  } else if (ev.type === "reload") {  // another project opened (from another page: this one reloads itself)
    if (!S.opening) location.reload();
  } else if (ev.type === "live") {
    const modeBefore = mode();
    S.live = ev;
    if (typeof dbgCount === "function") dbgCount(ev.problems);
    if (st() && ev.selected !== st().selected) return;  // a robot change on its way: the state comes next
    if (typeof renderNodes === "function") renderNodes(ev.nodes);
    if (noRobot()) {
      renderLinkbar();
      if (typeof lineLive === "function") lineLive(ev.line);
      return;
    }
    renderLinkbar();
    updateRobotDots();
    updateLiveValues();
    if (typeof dmRobots === "function") dmRobots();
    updateSensorLive();
    if (modeBefore !== ev.mode || (st() && st().preview !== ev.preview)) { st().preview = ev.preview; renderDetails(); }
    if (S.tab === "diag" && !S.pointerDown && performance.now() - (S.diagAt || 0) > 700) { S.diagAt = performance.now(); renderKin(); renderLink(); }   // 1.4 a second, never between a press and its click
    MR.live = ev.mirror;   // before the plots sample: the robots of the same moment
    teleopLive(ev.teleop);
    plotsLive(ev.monitor);
    if (typeof tasksLive === "function") tasksLive(ev.tasks);
    mirrorLive(ev.mirror);
    if (typeof cdLive === "function") cdLive(ev.push_live);
    noteSingular(ev.robots_live);
    springLive();
    $("#cr-resetj").classList.toggle("hidden", !ev.selected || !!(ev.robots_live[ev.selected] || {}).offline);
    if (typeof recordingsLive === "function") recordingsLive(ev.recordings);
    if (typeof lineLive === "function") lineLive(ev.line);
  }
}

function openTab(name) {
  if (noRobot() && ROBOT_TABS.includes(name)) name = "explore";
  if (S.tab === "control" && name !== "control" && typeof RP !== "undefined" && RP.robot) {
    act("replay_ghost", { robot: RP.robot, q: null });  // the see-through robot belongs to the Replay tab
  }
  if (S.tab === "layout" && name !== "layout") {   // leaving Layout ends a placement (or a drawing tool) that was still waiting for clicks
    if (typeof serverTool === "function" && serverTool()) act("layout_stop");
    if (typeof CT !== "undefined" && CT && typeof ctStop === "function") ctStop();
  }
  $$(".tab").forEach((x) => {
    x.classList.toggle("active", x.dataset.tab === name);
    x.setAttribute("aria-selected", x.dataset.tab === name ? "true" : "false");
    x.tabIndex = x.dataset.tab === name ? 0 : -1;
  });
  $$(".tabpane").forEach((p) => p.classList.toggle("active", p.id === "tab-" + name));
  S.tab = name;
  if (name === "dashboard" && typeof renderDashboard === "function") renderDashboard();
  if (name === "explore") { renderTree(); renderDetails(); }
  if ((name === "tasks" || name === "control") && typeof renderTasks === "function") renderTasks();
  if (name === "control") { renderTeleop(); drawPreview(); if (typeof ltRender === "function") ltRender(); }
  if (name === "monitor" && typeof renderMonitor === "function" && !noRobot()) { renderMonitor(); drawPlots(true); drawRec(); }
  if (name === "tasks" && typeof tkNodes === "function") tkNodes();
  if (name === "monitor" && typeof dmRender === "function") dmRender();
  if (name === "diag" && !noRobot()) { renderKin(); renderLink(); renderChecks(); }
  if (name === "fieldbus" && typeof renderFieldbus === "function") renderFieldbus();
  if (name === "design" && typeof renderDesignTab === "function") renderDesignTab();
  if (typeof planShow === "function") planShow();
}

// ---------- collapsible blocks: a card's (or a group's) title folds it; Shift+click: every block of the tab; kept per browser ----------
const FOLD_KEY = "worldstudio.fold";
const foldStore = () => { try { return JSON.parse(localStorage.getItem(FOLD_KEY) || "{}"); } catch (e) { return {}; } };
function foldKey(box) {
  const pane = box.closest(".tabpane");
  const sibs = pane ? [...pane.querySelectorAll(".card, .dg-group")] : [];
  return `${pane ? pane.id : "x"}:${box.id || sibs.indexOf(box)}`;
}
const foldSave = (store, box, folded) => { if (folded) store[foldKey(box)] = 1; else if (box.dataset.fold) store[foldKey(box)] = 0; else delete store[foldKey(box)]; };   // (data-fold: folded until opened)
function wireFolds() {
  const saved = foldStore();
  // a <details> card (Layout's Drawings, Keys) folds itself: the class fold as well hid its content while it showed open
  for (const box of $$(".tabpane .card, .tabpane .dg-group")) {
    if (box.tagName === "DETAILS") { box.classList.remove("collapsed"); continue; }
    box.classList.toggle("collapsed", foldKey(box) in saved ? !!saved[foldKey(box)] : box.classList.contains("collapsed") || !!box.dataset.fold);
  }
  const sync = () => {   // each fold title: a button that says whether its block is open
    for (const t of $$(".tabpane .card > .card-title, .tabpane .dg-group > .dg-title")) {
      const box = t.parentElement;
      if (box.classList.contains("no-collapse") || box.tagName === "DETAILS") continue;
      if (!t.hasAttribute("tabindex")) { t.setAttribute("tabindex", "0"); t.setAttribute("role", "button"); }
      t.setAttribute("aria-expanded", box.classList.contains("collapsed") ? "false" : "true");
    }
  };
  sync();
  let pending = false;
  new MutationObserver(() => { if (!pending) { pending = true; requestAnimationFrame(() => { pending = false; sync(); }); } }).observe(document.querySelector("aside#panel") || document.body, { subtree: true, childList: true, attributes: true, attributeFilter: ["class"] });
  for (const [id, to] of [["ctl-fold-all", true], ["ctl-unfold-all", false]]) {
    const b = document.getElementById(id);
    if (!b) continue;
    b.addEventListener("click", () => {
      const store = foldStore();
      for (const c of b.closest(".tabpane").querySelectorAll(".card, .dg-group")) {
        if (c.classList.contains("no-collapse")) continue;
        if (c.tagName === "DETAILS") { c.open = !to; continue; }
        c.classList.toggle("collapsed", to);
        foldSave(store, c, to);
      }
      try { localStorage.setItem(FOLD_KEY, JSON.stringify(store)); } catch (e) { /* private mode */ }
    });
  }
  document.addEventListener("keydown", (ev) => {
    if ((ev.key === "Enter" || ev.key === " ") && ev.target.matches && ev.target.matches(".card-title[role=button], .dg-title[role=button]")) { ev.preventDefault(); ev.target.click(); }
  });
  document.addEventListener("click", (ev) => {
    const t = ev.target.closest(".card-title, .dg-title");
    if (!t || ev.target.closest("button, input, select, a, label")) return;
    const box = t.parentElement;
    if (!box || !box.matches(".tabpane .card, .tabpane .dg-group") || box.classList.contains("no-collapse") || box.tagName === "DETAILS") return;
    const store = foldStore();
    const targets = ev.shiftKey ? [...box.closest(".tabpane").querySelectorAll(".card, .dg-group")].filter((b) => !b.classList.contains("no-collapse") && b.tagName !== "DETAILS") : [box];
    const to = !box.classList.contains("collapsed");
    for (const b of targets) { b.classList.toggle("collapsed", to); foldSave(store, b, to); }
    try { localStorage.setItem(FOLD_KEY, JSON.stringify(store)); } catch (e) { /* private mode */ }
  });
}

// A button that is a glyph (↶ ✕ − + ⤢ ▁) says what it does in its title: say it to a screen reader too; dialogs are dialogs
function labelIcons(root = document) {
  for (const b of root.querySelectorAll("button:not([aria-label])")) {
    const t = b.textContent.trim();
    if (b.title && (t.length <= 2 || /^[^\w]+$/.test(t))) b.setAttribute("aria-label", b.title);
  }
  for (const m of root.querySelectorAll(".modal:not([role])")) { m.setAttribute("role", "dialog"); m.setAttribute("aria-modal", "true"); }
  for (const b of root.querySelectorAll(".seg button:not([aria-pressed])")) b.setAttribute("aria-pressed", b.classList.contains("active") ? "true" : "false");
  for (const b of root.querySelectorAll(".seg button[aria-pressed]")) b.setAttribute("aria-pressed", b.classList.contains("active") ? "true" : "false");
}
let labelPending = false;
new MutationObserver(() => { if (!labelPending) { labelPending = true; requestAnimationFrame(() => { labelPending = false; labelIcons(); }); } })
  .observe(document.body, { subtree: true, childList: true, attributes: true, attributeFilter: ["class"] });
document.addEventListener("DOMContentLoaded", () => labelIcons());

// ---------- wiring ----------
document.addEventListener("pointerdown", () => { S.pointerDown = true; }, true);
document.addEventListener("pointerup", () => setTimeout(() => { S.pointerDown = false; }, 60), true);
document.addEventListener("pointercancel", () => { S.pointerDown = false; }, true);
function wire() {
  wireFolds();
  wireEstop();
  $$(".tab").forEach((t) => {
    t.setAttribute("role", "tab");
    t.setAttribute("aria-controls", "tab-" + t.dataset.tab);
    t.setAttribute("aria-selected", t.classList.contains("active") ? "true" : "false");
    t.tabIndex = t.classList.contains("active") ? 0 : -1;
    t.addEventListener("click", () => openTab(t.dataset.tab));
  });
  $$(".tabpane").forEach((p) => p.setAttribute("role", "tabpanel"));
  document.querySelector(".tabs").addEventListener("keydown", (e) => {  // arrows, Home and End move between the visible tabs
    const tabs = $$(".tab").filter((x) => x.offsetParent !== null), i = tabs.indexOf(document.activeElement);
    if (i < 0 || !["ArrowRight", "ArrowLeft", "Home", "End"].includes(e.key)) return;
    const n = e.key === "Home" ? 0 : e.key === "End" ? tabs.length - 1 : (i + (e.key === "ArrowRight" ? 1 : -1) + tabs.length) % tabs.length;
    e.preventDefault(); tabs[n].focus(); openTab(tabs[n].dataset.tab);
  });
  const syncFilters = () => {
    $$("#type-seg button").forEach((x) => x.classList.toggle("active", x.dataset.type === S.type));
    $$("#rtype-seg button").forEach((x) => x.classList.toggle("active", x.dataset.rtype === S.rtype));
    $$("#group-seg button").forEach((x) => x.classList.toggle("active", x.dataset.group === S.group));
    $("#rtype-seg").classList.toggle("hidden", S.type !== "robot");
    $("#group-seg").classList.toggle("hidden", S.type === "robot" || S.type === "world");
  };
  $$("#type-seg button").forEach((b) => b.addEventListener("click", () => { S.type = b.dataset.type; syncFilters(); renderTree(); }));
  $$("#rtype-seg button").forEach((b) => b.addEventListener("click", () => { S.rtype = b.dataset.rtype; syncFilters(); renderTree(); }));
  $$("#group-seg button").forEach((b) => b.addEventListener("click", () => { S.group = b.dataset.group; syncFilters(); renderTree(); }));
  syncFilters();
  $("#search").addEventListener("input", (ev) => { S.search = ev.target.value; renderTree(); });
  $("#pv-go").addEventListener("click", () => act("preview_go"));
  $("#pv-off").addEventListener("click", () => act("preview", { on: false }));
  $$("#views button").forEach((b) => b.addEventListener("click", () => act("view", { view: b.dataset.v, robot: S.viewOn === "*" ? "*" : null })));
  for (const k of ["torque", "names", "budget"]) $(`#${k}-on`).addEventListener("click", () => act("display", { [k]: !$(`#${k}-on`).classList.contains("active") }));
  $$("#view-on button").forEach((b) => b.addEventListener("click", () => {
    S.viewOn = b.dataset.on;
    $$("#view-on button").forEach((x) => x.classList.toggle("active", x === b));
    act("view", { view: "iso", robot: S.viewOn === "*" ? "*" : null });
  }));
  $("#btn-verify-all").addEventListener("click", () => robotsAll().forEach((r) => act("verify", { robot: r.name })));
  $("#btn-save").addEventListener("click", () => act("save"));
  $("#btn-reload").addEventListener("click", () => act("reload"));
  $("#btn-verify").addEventListener("click", () => act("verify"));
  $("#ik-here").addEventListener("click", () => {
    const tip = (S.live && S.live.tip) || st().tip;
    if (!tip) return;
    ["x", "y", "z"].forEach((a, i) => { $("#ik-" + a).value = tip.pos[i].toFixed(4); });
    ["r", "p", "w"].forEach((a, i) => { $("#ik-" + a).value = (tip.rpy[i] * DEG).toFixed(2); });
  });
  $("#ik-go").addEventListener("click", () => {
    const pos = ["x", "y", "z"].map((a) => +$("#ik-" + a).value);
    const rpy = $("#ik-ori").checked ? ["r", "p", "w"].map((a) => +$("#ik-" + a).value / DEG) : null;
    solve(pos, rpy);
  });
  $("#ik-target").addEventListener("change", (ev) => act("target", { on: ev.target.checked, orientation: $("#ik-ori").checked }));
  $("#ik-ori").addEventListener("change", (ev) => { if ($("#ik-target").checked) act("target", { on: true, orientation: ev.target.checked }); });
  // the splitter (as the studio's)
  const sp = $("#splitter"), panel = $("#panel"), frame = $("#viser");
  sp.setAttribute("role", "separator"); sp.setAttribute("aria-orientation", "vertical"); sp.setAttribute("aria-label", "resize the panel"); sp.tabIndex = 0;
  sp.addEventListener("keydown", (e) => {   // arrows: 24 px a press (Shift: 96)
    const d = e.key === "ArrowLeft" ? 1 : e.key === "ArrowRight" ? -1 : 0;
    if (!d) return;
    e.preventDefault();
    panel.style.width = Math.max(360, panel.getBoundingClientRect().width + d * (e.shiftKey ? 96 : 24)) + "px";
  });
  sp.addEventListener("pointerdown", (e) => {
    sp.setPointerCapture(e.pointerId);
    sp.classList.add("drag");
    frame.style.pointerEvents = "none";
    const move = (ev) => { panel.style.width = Math.max(360, window.innerWidth - ev.clientX - 3) + "px"; };
    const up = () => { sp.classList.remove("drag"); frame.style.pointerEvents = ""; sp.removeEventListener("pointermove", move); sp.removeEventListener("pointerup", up); };
    sp.addEventListener("pointermove", move); sp.addEventListener("pointerup", up);
  });
}

(async function main() {
  wire();
  wireTeleop();
  const cfg = await api("/api/config");
  LIVE.path = `${cfg.viser_path}~${LIVE.id}/`;   // the 3D view, through this page's own port; the id: which view is this page's
  $("#viser").src = LIVE.path;
  $("#btn-logout").classList.toggle("hidden", !cfg.signed_in);
  $("#stale-bar").classList.toggle("hidden", cfg.stale === false);   // this page is newer than the program behind it (one that does not say: older still)
  $("#stale-x").addEventListener("click", () => $("#stale-bar").classList.add("hidden"));
  if (document.readyState === "loading") await new Promise((r) => document.addEventListener("DOMContentLoaded", r));   // the other scripts (loaded after this one) are there
  await loadState();
  liveEvents(true);
  document.addEventListener("visibilitychange", liveSeen);
  document.addEventListener("freeze", livePause);   // the browser puts this tab to sleep now
  liveSeen();
})();

// ---------- the live streams (the events, the 3D view's websocket) while this tab is in the background ----------
// A tab the browser has put to sleep keeps its connections but reads nothing. Behind WSL that blocks more than this tab: once the studio stops,
// Windows' relay waits for the sleeping tab and passes nobody on to the next studio on that port. So a tab out of sight for LIVE.after lets both
// go, and takes them again when it is seen. Requests (and the tests that run by them) are not touched.
const LIVE = { es: null, id: Math.random().toString(36).slice(2, 12), path: "", after: 20000, timer: 0, paused: false, cam: null };

function liveEvents(fresh) {   // fresh: the page has just loaded its state; a reconnect loads it again
  const es = LIVE.es = new EventSource("/api/events");
  es.onmessage = (m) => onEvent(JSON.parse(m.data));
  es.onerror = () => { $("#link-text").textContent = "the studio is not answering"; $("#link-dot").className = "dot-lg off"; };
  es.onopen = () => { if (fresh && S.state) { fresh = false; return; } fresh = false; loadState(); };
}
function liveSeen() {
  clearTimeout(LIVE.timer);
  if (!document.hidden) return liveResume();
  if (LIVE.paused) return;
  api("/api/view_camera", { view: LIVE.id }).then((r) => { if (r && r.camera) LIVE.cam = r.camera; }).catch(() => {});   // where this page looks from: viser's page forgets it
  LIVE.timer = setTimeout(livePause, LIVE.after);
}
function livePause() {
  if (LIVE.paused || !document.hidden) return;
  LIVE.paused = true;
  clearTimeout(LIVE.timer);
  LIVE.es.close();
  $("#viser").contentWindow.location.replace("about:blank");   // (replace: no step in the tab's history)
}
function liveResume() {
  if (!LIVE.paused) return;
  LIVE.paused = false;
  connFresh();
  liveEvents(false);
  const c = LIVE.cam, q = c ? `?initialCameraPosition=${c.position}&initialCameraLookAt=${c.look_at}&initialCameraUp=${c.up_direction}` : "";
  $("#viser").contentWindow.location.replace(LIVE.path + q);
}

// ---------- Teleop ----------
// The plots are small multiples: a row a joint, columns position | velocity | torque, one time axis (the last W s).
// Two series each, the reference palette's slots 1 and 2 (validated as a pair): measured (solid) and commanded
// (dashed; the torque column: the controller's feed-forward). Dashes and a legend carry identity besides color.
// the plots' two inks: tokens of the theme (--series-meas, --series-cmd), read again a second at a time
const SERIES = (() => {
  let at = 0, cache = { meas: "#257de0", cmd: "#f47230" };
  const read = () => {
    const now = performance.now();
    if (now - at > 1000) {
      const css = getComputedStyle(document.documentElement);
      cache = { meas: css.getPropertyValue("--series-meas").trim() || cache.meas, cmd: css.getPropertyValue("--series-cmd").trim() || cache.cmd };
      at = now;
    }
    return cache;
  };
  return { get meas() { return read().meas; }, get cmd() { return read().cmd; } };
})();
const TP = { robot: null, states: [], cmds: [], window: 10, hoverT: null, drawAt: 0, drawTimer: null, keep: 60,
  quant: new Set(["pos", "vel", "tau"]), hide: new Set(), paused: false, frozenEnd: null };

const tpRobot = () => st() && st().teleop.robots.find((r) => r.name === st().teleop.selected);

function renderTeleop() {
  const s = st(), T = s.teleop, r = tpRobot();
  if (!r) return;
  const fr = $("#tp-frame");
  if (fr.dataset.sig !== r.name + r.frames.join()) {   // grouped: the config's tip, the links the joints move, the frames fixed on them
    const kinds = r.frame_kinds || {}, opt = (f) => h("option", { value: f }, f + (f === r.tip ? " (the config's tip)" : ""));
    const of = (k) => r.frames.filter((f) => (kinds[f] || "link") === k);
    fr.replaceChildren(...of("tip").map(opt),
      ...[["link", "links the joints move"], ["fixed", "frames fixed on them"]].filter(([k]) => of(k).length)
        .map(([k, label]) => h("optgroup", { label: `${label} (${of(k).length})` }, ...of(k).map(opt))));
    fr.dataset.sig = r.name + r.frames.join();
  }
  fr.value = r.frame;
  $("#tp-ori").checked = T.orientation;
  const seg = $("#tp-path"), labels = { joint: "Joint space", line: "Cartesian line" };
  if (seg.dataset.sig !== r.paths.join()) {  // the built-in planners and the config's own (controller.planners)
    seg.dataset.sig = r.paths.join();
    seg.replaceChildren(...r.paths.map((p) => h("button", { "data-path": p, title: labels[p] ? null : `your planner (controller.planners: ${p})`,
      onclick: () => act("teleop_planner", { path: p }) }, labels[p] || p)));
  }
  for (const b of document.querySelectorAll("#tp-path button")) b.classList.toggle("active", b.dataset.path === r.path);
  $("#tp-path-hint").textContent = !["joint", "line"].includes(r.path) ? `your planner: ${r.path}` : r.path === "line"
    ? `at most ${r.lin[0]} m/s, ${r.lin[1]} m/s², ${r.lin[2]} m/s³; ${r.lin[3]} rad/s, ${r.lin[4]} rad/s², ${r.lin[5]} rad/s³; the joints within their limits`
    : `each joint at most ${r.max_speed} rad/s, ${r.max_acc} rad/s², ${r.max_jerk} rad/s³`;
  $("#tp-gizmo").checked = T.gizmo;
  $("#tp-trail").checked = T.trail;
  if (r.name !== TP.jogRobot) { TP.jogRobot = r.name; buildJointJog(r); }
  renderTeleopNow(T);
}

// a target the arm cannot reach: red, and it flashes when it comes (4 times, then stays red), in the cards and over the 3D view
const UNREACH = { at: 0, on: false };
const isUnreachable = (m) => /^(unreachable|(joint )?target refused)/.test(m || "");
const flashDelay = () => `animation-delay:${UNREACH.on ? Math.min(0, UNREACH.at - performance.now()) : 0}ms`;   // a text rebuilt while dragging goes on with the same flash
function ctlMessage(m) {
  if (!isUnreachable(m)) return h("span", { class: "hint" }, m);
  return h("span", { class: "unreach", role: "alert", style: flashDelay() }, h("b", {}, "Target not reachable"), " ", m.replace(/^unreachable: /, ""));
}
function noteUnreachable(m) {
  const on = isUnreachable(m), bar = $("#unreach-bar"), now = performance.now();
  if (on && (!UNREACH.on || (m !== UNREACH.text && now - UNREACH.at > 2000))) {
    UNREACH.at = now;
    bar.classList.remove("unreach");
    void bar.offsetWidth;   // the flash from its start
  }
  UNREACH.on = on; UNREACH.text = m;
  bar.classList.toggle("hidden", !on);
  bar.classList.toggle("unreach", on);
  if (on) bar.textContent = "Target not reachable: " + (/position alone is reachable/.test(m) ? "the tool cannot point that way there. Turn the target, or follow the position only."
    : /^unreachable/.test(m) ? "out of reach, or a joint limit. The arm keeps its last target." : m);
}

// near a singular pose (app.py singular()): amber near it, red and flashing at it, over the 3D view; a tag on every robot's chip
const singAxis = (a) => { const i = a.findIndex((x) => Math.abs(x) > 0.95); return i >= 0 ? "xyz"[i] : `(${a.map((x) => x.toFixed(1)).join(", ")})`; };
function singText(s) {
  const j = s.joints.map((i) => i + 1), names = j.length > 1 ? `joints ${j.slice(0, -1).join(", ")} and ${j[j.length - 1]}` : `joint ${j[0]}`;
  const way = `${s.turn ? "turn about" : "move along"} ${singAxis(s.axis)}`;
  return s.level === "at" ? `Singular pose: the tool can hardly ${way}; ${names} cancel out. Bend the arm another way.`
    : `Near a singular pose: to ${way} slowly takes ${s.speed.toFixed(0)} rad/s from ${names}.`;
}
function noteSingular(live) {
  const bar = $("#sing-bar"), me = live && live[st() && st().selected], s = me && me.singular, lvl = s ? s.level : "";
  if (bar.dataset.lvl !== lvl) {   // the flash from its start, once each time the arm comes to one
    bar.dataset.lvl = lvl;
    bar.className = !s ? "hidden" : s.level === "at" ? "unreach" : "near-sing";
  }
  if (s) {
    const t = (s.preview ? "Preview: " : "") + singText(s);
    if (bar.textContent !== t) bar.textContent = t;
    bar.title = "singular: some joints' motions cancel at the tool, so it cannot go one way however fast they turn. The figure: the joint speed for 0.1 m/s (or 0.5 rad/s) of the tool in its worst direction, in the robot's base frame";
  }
  for (const el of document.querySelectorAll("[data-sing]")) {
    const x = live && live[el.dataset.sing] && live[el.dataset.sing].singular;
    el.className = "sing-tag" + (x ? (x.level === "at" ? " at" : "") : " hidden");
    el.textContent = x ? (x.level === "at" ? "singular" : "near singular") : "";
  }
}

function renderTeleopNow(T) {
  const r = tpRobot();
  if (!r) return;
  const run = T.run;
  // the teleop task: the commands below need one; the first command starts it when the arm holds
  const c = ctlOf(T.selected);
  const task = c && c.kind === "teleop" ? null
    : c ? h("span", { class: "pill bad", title: "a teleop command is refused while it runs" }, `${c.kind} task ${c.id} runs: stop it to teleoperate`)
      : h("span", { class: "pill neutral", title: "the first command (send, drag, jog) starts a teleop task" }, "no teleop task: the first command starts one");
  const sig = [task ? task.textContent : "", run ? run.command + run.phase + (run.message || "") : "-", r.target_topic].join("|");
  if ($("#tp-run").dataset.sig !== sig) {
    $("#tp-run").dataset.sig = sig;
    $("#tp-run").title = `targets on ${r.target_topic}`;
    $("#tp-run").replaceChildren(...[task,
      run && !task ? null : run ? h("span", { class: "pill " + (run.phase === "hold" ? "good" : run.phase === "move" ? "mid" : "neutral"), title: "the controller's RunStatus" },
        `${run.command} · ${run.phase}`) : h("span", { class: "pill neutral" }, "no controller"),
      run && run.message ? ctlMessage(run.message) : null].filter(Boolean));
  }
  const tool = T.tool, tg = T.target;
  const fill = (id, v) => { const el = $(id); if (document.activeElement !== el) el.value = v; };
  // the fields: the target; with none (another robot chosen, or a new end-effector), the tool's pose, once. Not
  // while a switch is on its way (the state still the old robot's: its numbers are not this robot's)
  const caughtUp = st().selected === T.selected && $("#tp-frame").value === r.frame;
  const toolHere = tool && (T.tool_frame == null || T.tool_frame === r.frame);   // (a pose of the frame chosen before: not used)
  const src = !caughtUp ? null : tg || (toolHere && TP.filledFor !== r.name + "/" + r.frame ? tool : null);
  if (src) {
    ["x", "y", "z"].forEach((a, i) => fill("#tp-" + a, src.pos[i].toFixed(4)));
    if (src.rpy) ["r", "p", "w"].forEach((a, i) => fill("#tp-" + a, (src.rpy[i] * DEG).toFixed(2)));
    TP.filledFor = r.name + "/" + r.frame;
  }
  const e = T.error;
  // the error table, both kinds of jog: the tool's pose (Cartesian targets) and the joints (joint targets): now, target and
  // error = target − now a column, coloured (green: arrived, amber: on its way, red: far); the last column the total
  $("#tp-now").replaceChildren(tpErrTable(T, r));
  renderJointJog(T);
}

function tpErrTable(T, r) {
  const tool = T.tool, tg = T.target, e = T.error || {};
  const lvl = (v, good, mid) => (v === null || !isFinite(v) ? "" : Math.abs(v) < good ? " ok" : Math.abs(v) < mid ? " mid" : " bad");
  const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));
  const num = (v, d = 1) => (v === null || v === undefined || !isFinite(v) ? "–" : (Math.abs(v) < 0.5 * 10 ** -d ? 0 : v).toFixed(d));
  const td = (txt, cls = "") => h("td", { class: "mono" + cls }, txt);
  const sect = (title, hint) => h("tr", { class: "tp-sec" }, h("th", { colspan: "8" }, title, " ", h("span", { class: "hint" }, hint)));
  const rows = [];
  // the tool: x y z mm, roll pitch yaw °
  rows.push(sect("Tool pose", tg ? `a Cartesian target, frame ${tg.frame}${tg.orientation ? "" : " (position only)"}` : "no Cartesian target"),
    h("tr", {}, h("th", {}, ""), ...["x mm", "y mm", "z mm", "roll °", "pitch °", "yaw °"].map((a) => h("th", {}, a)), h("th", { title: "the distance and the angle between the two" }, "total")));
  const P = (v) => (v || [null, null, null]).map((x) => (x === null ? null : x * 1000)), A = (v) => (v || [null, null, null]).map((x) => (x === null ? null : x * DEG));
  rows.push(h("tr", {}, h("td", {}, "now"), ...(tool ? [...P(tool.pos), ...A(tool.rpy)].map((v) => td(num(v))) : [h("td", { colspan: "6", class: "hint" }, "no state from the robot")]), td("")));
  if (tg) {
    const rot = tg.orientation && tg.rpy;
    rows.push(h("tr", {}, h("td", {}, "target"), ...[...P(tg.pos), ...(rot ? A(tg.rpy) : [null, null, null])].map((v) => td(num(v))), td("")));
    const dp = tool ? tg.pos.map((v, k) => (v - tool.pos[k]) * 1000) : [null, null, null];
    const da = tool && rot && tool.rpy ? tg.rpy.map((v, k) => wrap(v - tool.rpy[k]) * DEG) : [null, null, null];
    rows.push(h("tr", { class: "tp-err" }, h("td", {}, "error"), ...dp.map((v) => td(num(v, 2), lvl(v, 1, 10))), ...da.map((v) => td(num(v, 2), lvl(v, 0.5, 5))),
      td(e.pos_mm !== undefined ? `${fmt(e.pos_mm, 3)} mm${e.rot_deg !== undefined && e.rot_deg !== null ? ` · ${fmt(e.rot_deg, 3)}°` : ""}` : "–", lvl(e.pos_mm ?? null, 1, 10))));
  }
  // the joints: now, target, error
  const n = r.joints.length, us = r.joints.map((_, i) => jUnit(r, i));
  rows.push(sect("Joints", T.joint_goal ? "a joint target (the sliders below)" : "no joint target"),
    h("tr", {}, h("th", {}, ""), ...r.joints.map((j) => h("th", { title: j }, j.replace(/_joint$/, ""))), h("th", { title: "the joint furthest from its target" }, "largest")));
  const jrow = (label, q, d = 1) => h("tr", {}, h("td", {}, label), ...Array.from({ length: n }, (_, i) => td(q ? num(q[i] * us[i].k, d) : "–")), td(""));
  rows.push(jrow(`now`, T.joints));
  if (T.joint_goal) {
    rows.push(jrow("target", T.joint_goal));
    const dq = T.joints ? T.joint_goal.map((g, i) => (g - T.joints[i]) * us[i].k) : null;
    const big = dq ? dq.reduce((b, v, i) => (Math.abs(v) > Math.abs(b.v) ? { v, i } : b), { v: 0, i: 0 }) : null;
    rows.push(h("tr", { class: "tp-err" }, h("td", {}, "error"), ...Array.from({ length: n }, (_, i) => td(dq ? num(dq[i], 2) : "–", dq ? lvl(dq[i], us[i].u === "mm" ? 1 : 0.5, us[i].u === "mm" ? 10 : 5) : "")),
      td(big ? `${r.joints[big.i].replace(/_joint$/, "")} ${num(big.v, 2)}${us[big.i].u}` : "–", big ? lvl(big.v, 0.5, 5) : "")));
  }
  return h("div", { class: "tscroll" }, h("table", { class: "t compact tp-pose", title: "error = target − now: green arrived (below 1 mm / 0.5°), amber on its way (below 10 mm / 5°), red far" }, ...rows));
}

// ---- the joint jog: a row a joint (name, now, - +, the target, its range) ----
const jUnit = (r, i) => (r.prismatic[i] ? { k: 1000, u: "mm", step: 0.001 } : { k: DEG, u: "°", step: Math.PI / 180 });

function buildJointJog(r) {
  const rows = [h("span", { class: "hd" }, "joint"), h("span", { class: "hd", style: "text-align:right" }, "now"), h("span"),
    h("span", { class: "hd" }, "drag to set the target · ▲ now"), h("span", { class: "hd", style: "text-align:right" }, "target")];
  r.joints.forEach((j, i) => {
    const u = jUnit(r, i);
    const jog = (sign) => act("teleop_joint_jog", { joint: j, step: sign * +$("#tp-jstep").value * u.step }).then(teleopStarted);
    const lo = r.lower[i], hi = r.upper[i];
    // the slider: the joint's range; released, the joint target moves there (a jog by the difference from the target, or from now)
    const has = lo !== null && hi !== null;
    const sl = has ? h("input", { type: "range", min: String(lo * u.k), max: String(hi * u.k), step: "0.1", "data-jsl": i, title: `${j}: drag to set its target, ${(lo * u.k).toFixed(0)} … ${(hi * u.k).toFixed(0)} ${u.u}`,
      oninput: (ev) => { ev.target.dataset.drag = "1"; const g = document.querySelector(`[data-jgoal="${i}"]`); if (g) g.textContent = `${(+ev.target.value).toFixed(1)}${u.u}`; },
      onchange: (ev) => { const T = st() && st().teleop, from = T && (T.joint_goal || T.joints); delete ev.target.dataset.drag;
        if (!from) return; const step = +ev.target.value / u.k - from[i]; if (Math.abs(step) > 1e-6) act("teleop_joint_jog", { joint: j, step }).then(teleopStarted); } }) : null;
    rows.push(h("span", { class: "jn", title: j }, j), h("span", { class: "jv", "data-jnow": i }, "–"),
      h("span", { class: "seg small" }, h("button", { title: `${j} down one step`, onclick: () => jog(-1) }, "−"),
        h("button", { title: `${j} up one step`, onclick: () => jog(1) }, "+")),
      has ? h("span", { class: "jsl" }, h("span", { class: "jlo" }, `${(lo * u.k).toFixed(0)}`), h("span", { class: "jtrack" }, sl, h("i", { class: "jnow", "data-jmark": i, title: "where the joint is now" })), h("span", { class: "jhi" }, `${(hi * u.k).toFixed(0)}${u.u}`))
        : h("span", { class: "jr" }, "no limits"),
      h("span", { class: "jg", "data-jgoal": i }, "–"));
  });
  $("#tp-joints").replaceChildren(...rows);
}

function renderJointJog(T) {
  const r = tpRobot();
  if (!r) return;
  r.joints.forEach((_, i) => {
    const u = jUnit(r, i);
    const now = document.querySelector(`[data-jnow="${i}"]`), goal = document.querySelector(`[data-jgoal="${i}"]`);
    if (now) now.textContent = T.joints ? `${(T.joints[i] * u.k).toFixed(2)}${u.u}` : "–";
    const sl = document.querySelector(`[data-jsl="${i}"]`), mk = document.querySelector(`[data-jmark="${i}"]`);
    if (goal && !(sl && sl.dataset.drag)) goal.textContent = T.joint_goal ? `${(T.joint_goal[i] * u.k).toFixed(2)}${u.u}` : "–";
    const tv = T.joint_goal ? T.joint_goal[i] : T.joints ? T.joints[i] : null;
    if (sl && !sl.dataset.drag && document.activeElement !== sl && tv !== null) sl.value = String(tv * u.k);
    if (mk && T.joints && sl) { const lo = +sl.min, hi = +sl.max, f = Math.min(1, Math.max(0, (T.joints[i] * u.k - lo) / ((hi - lo) || 1))); mk.style.left = `${(100 * f).toFixed(2)}%`; }
  });
  if ($("#tp-jerr")) $("#tp-jerr").textContent = "";
}

const plotRobot = () => st() && st().teleop.robots.find((r) => r.name === TP.robot);

async function loadHistory() {
  const name = TP.robot;
  const r = await act("monitor_history", { robot: name, window: TP.keep });
  if (!r.ok || r.robot !== name) return;
  TP.states = r.states; TP.cmds = r.cmds;
  drawPlots(true);
}

// ---- the plots ----
const QUANT = [
  { key: "pos", title: "position", off: 0, unit: (p) => (p ? "mm" : "°"), k: (p) => (p ? 1000 : DEG) },
  { key: "vel", title: "velocity", off: 1, unit: (p) => (p ? "mm/s" : "°/s"), k: (p) => (p ? 1000 : DEG) },
  { key: "tau", title: "torque", off: 2, unit: (p) => (p ? "N" : "N m"), k: () => 1 },
];

function buildPlots(r) {
  const svgLine = (color, dash) => h("span", {},
    (() => { const s = document.createElementNS("http://www.w3.org/2000/svg", "svg"); s.setAttribute("width", "22"); s.setAttribute("height", "8");
      const l = document.createElementNS("http://www.w3.org/2000/svg", "line"); l.setAttribute("x1", "1"); l.setAttribute("x2", "21"); l.setAttribute("y1", "4"); l.setAttribute("y2", "4");
      l.setAttribute("stroke", color); l.setAttribute("stroke-width", "2"); if (dash) l.setAttribute("stroke-dasharray", "5 3"); s.append(l); return s; })());
  $("#tp-legend").replaceChildren(
    h("span", {}, svgLine(SERIES.meas, false), "measured (the runner's state)"),
    h("span", {}, svgLine(SERIES.cmd, true), "commanded (torque: feed-forward)"));
  const shown = QUANT.filter((q) => TP.quant.has(q.key));  // the columns and the joints chosen (Monitor)
  $("#tp-plots").style.gridTemplateColumns = `74px repeat(${Math.max(shown.length, 1)}, minmax(0, 1fr))`;
  const kids = [h("span"), ...shown.map((q) => h("span", { class: "hd" }, q.title))];
  r.joints.forEach((j, i) => {
    if (TP.hide.has(j)) return;
    kids.push(h("span", { class: "jn", title: j }, j));
    for (const q of shown) {
      const c = h("canvas", { "data-j": i, "data-q": q.key, "aria-label": `${j} ${q.title}` });
      c.addEventListener("mousemove", (ev) => plotHover(ev, c));
      c.addEventListener("mouseleave", () => { TP.hoverT = null; $("#tp-tipbox")?.remove(); drawPlots(true); });
      kids.push(c);
    }
  });
  $("#tp-plots").replaceChildren(...kids);
}

function tEnd() {
  const a = TP.states.length ? TP.states[TP.states.length - 1][0] : -Infinity;
  const b = TP.cmds.length ? TP.cmds[TP.cmds.length - 1][0] : -Infinity;
  const t = Math.max(a, b);
  return Number.isFinite(t) ? t : 0;
}

function col(row, n, j, q) { return row[1 + q.off * n + j]; }

function drawPlots(now) {
  if (typeof liveOn !== "function" || !liveOn()) return;  // the live window is closed (monitor.js)
  const t = performance.now();
  if (!now && t - TP.drawAt < 200) {  // at most 5 times a second
    if (!TP.drawTimer) TP.drawTimer = setTimeout(() => { TP.drawTimer = null; drawPlots(true); }, 200);
    return;
  }
  TP.drawAt = t;
  const r = plotRobot();
  if (!r) return;
  const n = r.joints.length, t1 = TP.paused && TP.frozenEnd !== null ? TP.frozenEnd : tEnd(), t0 = t1 - TP.window;
  const css = getComputedStyle(document.documentElement);
  const ink = { grid: css.getPropertyValue("--line").trim() || "#e5e7eb", text: css.getPropertyValue("--muted").trim() || "#5b6472",
    cross: css.getPropertyValue("--line-hover").trim() || "#9ca3af" };
  const lim = typeof sfLimits === "function" ? sfLimits(r.name, n) : [], stat = {}, warns = [];
  for (const c of $$("#tp-plots canvas")) {
    const j = +c.dataset.j, q = QUANT.find((x) => x.key === c.dataset.q), p = r.prismatic[j];
    const k = q.k(p), L = lim[j] || {};
    const pick = (rows) => { const out = []; for (let i = firstAt(rows, t0); i < rows.length; i++) out.push([rows[i][0], col(rows[i], n, j, q) * k]); return out; };
    // torque: the commanded curve is what the drive is asked for (PD + feed-forward), with the rated and the peak torque as limit lines
    const dem = q.key === "tau" && !p && typeof liveDemand === "function" ? liveDemand(r.name, n, j, t0) : null;
    const marks = [];
    if (q.key === "tau" && !p) {
      if (L.rated) marks.push({ y: L.rated, label: `rated ${+L.rated.toFixed(2)}`, color: "#d97706" }, { y: -L.rated, label: "", color: "#d97706" });
      if (L.effort && L.effort !== L.rated) marks.push({ y: L.effort, label: `peak ${+L.effort.toFixed(2)}`, color: "#dc2626" }, { y: -L.effort, label: "", color: "#dc2626" });
    }
    drawChart(c, [{ pts: dem || pick(TP.cmds), color: SERIES.cmd, dash: true }, { pts: pick(TP.states), color: SERIES.meas, dash: false }],
      t0, t1, q.unit(p), ink, marks);
    // the safety warning: the plot's frame goes amber or red, with the why in its tooltip
    const s = stat[j] || (stat[j] = typeof liveStatus === "function" ? liveStatus(n, j, t0, L) : null);
    const lv = s ? s.st[q.key] : "na";
    c.classList.toggle("pl-warn", lv === "warn"); c.classList.toggle("pl-bad", lv === "bad");
    if (s && (lv === "warn" || lv === "bad")) {
      const why = q.key === "tau" ? `torque ${s.tau.toFixed(2)} N m = ${Math.round(s.tauFrac * 100)} % of the ${L.rated ? "rated" : "peak"} torque`
        : q.key === "vel" ? `speed ${Math.round(s.velFrac * 100)} % of the limit` : `${(s.margin * 100).toFixed(1)} % of the range left to a position limit`;
      c.title = `${r.joints[j]}: ${why}`;
      warns.push([lv, `${r.joints[j]} ${q.title}: ${why}`]);
    } else c.title = "";
  }
  const w = $("#live-warn");
  if (w) {
    const bad = warns.filter((x) => x[0] === "bad"), any = bad.length ? bad : warns;
    w.textContent = any.length ? `${bad.length ? "✕" : "!"} ${any[0][1]}${any.length > 1 ? ` (+${any.length - 1})` : ""}` : "";
    w.className = "live-warn" + (bad.length ? " bad" : any.length ? " warn" : "");
  }
}

function firstAt(rows, t0) {   // the first row at or after t0 (rows run in time): the window is a slice, not a scan of the whole history
  let lo = 0, hi = rows.length;
  while (lo < hi) { const mid = (lo + hi) >> 1; if (rows[mid][0] < t0) lo = mid + 1; else hi = mid; }
  return lo;
}

function drawChart(c, series, t0, t1, unit, ink, marks = []) {
  const dpr = window.devicePixelRatio || 1, W = c.clientWidth, H = c.clientHeight;
  if (!W || !H) return;
  if (c.width !== Math.round(W * dpr)) { c.width = Math.round(W * dpr); c.height = Math.round(H * dpr); }
  const g = c.getContext("2d");
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, W, H);
  let lo = Infinity, hi = -Infinity;
  for (const s of series) for (const [, y] of s.pts) { if (y < lo) lo = y; if (y > hi) hi = y; }
  if (!Number.isFinite(lo)) { lo = -1; hi = 1; }
  for (const m of marks) { lo = Math.min(lo, m.y); hi = Math.max(hi, m.y); }  // a limit line is in the range, so it can be seen
  if (hi - lo < 1e-6) { lo -= 1; hi += 1; }
  const pad = (hi - lo) * 0.12; lo -= pad; hi += pad;
  const L = 2, R = W - 2, Tp = 12, B = H - 3;
  const X = (t) => L + ((t - t0) / Math.max(t1 - t0, 1e-9)) * (R - L);
  const Y = (y) => B - ((y - lo) / (hi - lo)) * (B - Tp);
  c._map = { X, t0, t1, L, R };
  g.strokeStyle = ink.grid; g.lineWidth = 1;   // recessive grid: the middle line
  g.beginPath(); g.moveTo(L, Math.round((Tp + B) / 2) + 0.5); g.lineTo(R, Math.round((Tp + B) / 2) + 0.5); g.stroke();
  if (lo < 0 && hi > 0) { g.setLineDash([2, 3]); g.beginPath(); g.moveTo(L, Math.round(Y(0)) + 0.5); g.lineTo(R, Math.round(Y(0)) + 0.5); g.stroke(); g.setLineDash([]); }
  g.fillStyle = ink.text; g.font = "10px ui-monospace, Menlo, monospace"; g.textBaseline = "top";
  g.fillText(`${(hi - pad).toFixed(Math.abs(hi) < 10 ? 2 : 1)} ${unit}`, L + 2, 1);
  g.textBaseline = "bottom";
  g.fillText(`${(lo + pad).toFixed(Math.abs(lo) < 10 ? 2 : 1)}`, L + 2, H - 1);
  for (const m of marks) {  // a limit: a dashed line with its value
    g.strokeStyle = m.color; g.fillStyle = m.color; g.lineWidth = 1; g.setLineDash([6, 4]);
    g.beginPath(); g.moveTo(L, Math.round(Y(m.y)) + 0.5); g.lineTo(R, Math.round(Y(m.y)) + 0.5); g.stroke(); g.setLineDash([]);
    g.textBaseline = m.y >= 0 ? "top" : "bottom"; g.textAlign = "right";
    g.fillText(m.label, R - 4, m.y >= 0 ? Y(m.y) + 2 : Y(m.y) - 2); g.textAlign = "left";
  }
  g.fillStyle = ink.text;
  g.lineJoin = "round"; g.lineCap = "round";
  for (const s of series) {
    if (s.pts.length < 2) continue;
    g.strokeStyle = s.color; g.lineWidth = 2; g.setLineDash(s.dash ? [5, 3] : []);
    g.beginPath();
    s.pts.forEach(([t, y], i) => (i ? g.lineTo(X(t), Y(y)) : g.moveTo(X(t), Y(y))));
    g.stroke();
  }
  g.setLineDash([]);
  if (TP.hoverT !== null && TP.hoverT >= t0 && TP.hoverT <= t1) {  // the crosshair, every chart at the same time
    g.strokeStyle = ink.cross; g.lineWidth = 1;
    g.beginPath(); g.moveTo(Math.round(X(TP.hoverT)) + 0.5, Tp - 4); g.lineTo(Math.round(X(TP.hoverT)) + 0.5, B); g.stroke();
    for (const s of series) {  // a dot on each line where the cursor is, at the nearest sample
      let best = null, bd = Infinity;
      for (const p of s.pts) { const d = Math.abs(p[0] - TP.hoverT); if (d < bd) { bd = d; best = p; } }
      if (!best) continue;
      g.fillStyle = s.color; g.strokeStyle = ink.bg || "#fff"; g.lineWidth = 2;
      g.beginPath(); g.arc(X(best[0]), Y(best[1]), 4, 0, 2 * Math.PI); g.fill(); g.stroke();
    }
  }
}

function nearest(rows, t) {
  let best = null, bd = Infinity;
  for (const row of rows) { const d = Math.abs(row[0] - t); if (d < bd) { bd = d; best = row; } }
  return bd < 0.1 ? best : null;
}

function plotHover(ev, c) {
  const m = c._map;
  if (!m) return;
  const rect = c.getBoundingClientRect();
  const t = m.t0 + ((ev.clientX - rect.left - m.L) / (m.R - m.L)) * (m.t1 - m.t0);
  TP.hoverT = Math.min(Math.max(t, m.t0), m.t1);
  drawPlots(true);
  const r = plotRobot(), n = r.joints.length, j = +c.dataset.j, q = QUANT.find((x) => x.key === c.dataset.q), p = r.prismatic[j];
  const k = q.k(p), u = q.unit(p);
  const ms = nearest(TP.states, TP.hoverT), cm = nearest(TP.cmds, TP.hoverT);
  let tip = $("#tp-tipbox");
  if (!tip) { tip = h("div", { id: "tp-tipbox", class: "tp-tip" }); document.body.append(tip); }
  tip.replaceChildren(h("div", {}, h("b", {}, `${r.joints[j]} · ${q.title}`), `  t ${TP.hoverT.toFixed(2)} s`),
    h("div", {}, h("span", { class: "sw", style: `border-color:${SERIES.meas}` }), `measured  ${ms ? (col(ms, n, j, q) * k).toFixed(3) : "–"} ${u}`),
    h("div", {}, h("span", { class: "sw dash", style: `border-color:${SERIES.cmd}` }), `${q.key === "tau" ? "feed-forward" : "commanded"}  ${cm ? (col(cm, n, j, q) * k).toFixed(3) : "–"} ${u}`));
  const x = Math.min(ev.clientX + 14, window.innerWidth - tip.offsetWidth - 8);
  tip.style.left = x + "px"; tip.style.top = (ev.clientY + 12) + "px";
}

function teleopLive(ev) {
  if (!ev || !st()) return;
  Object.assign(st().teleop, { tool: ev.tool, tool_frame: ev.tool_frame, planned: ev.planned, target: ev.target, error: ev.error, run: ev.run, link: ev.link, sent: ev.sent,
    joints: ev.joints, joint_goal: ev.joint_goal });
  noteUnreachable(ev.run && ev.run.message);
  if (S.tab === "control") renderTeleopNow(st().teleop);
  if (typeof cmpSample === "function") cmpSample();   // the teleop panel's plot: every live event, drawn when the panel is
}

// the Monitor's live plots: its robot's samples, each once (monitor.py)
function plotsLive(ev) {
  if (!ev || ev.robot !== TP.robot) return;
  const cut = (rows) => { const t1 = tEnd(); let i = 0; while (i < rows.length && rows[i][0] < t1 - TP.keep) i++; return i ? rows.slice(i) : rows; };
  const restart = (rows, add) => rows.length && add.length && add[0][0] < rows[rows.length - 1][0] - 0.5;  // the runner started again
  if (restart(TP.states, ev.states)) { TP.states = []; TP.cmds = []; }
  TP.states = cut(TP.states.concat(ev.states));
  TP.cmds = cut(TP.cmds.concat(ev.cmds));
  othersLive(ev.others || {});
  if (!TP.paused) drawPlots(false);
}

// the mirrored robots' states beside them (TP.others: name -> rows, each on its own robot's clock); the history once, when one joins
function othersLive(add) {
  const old = TP.others || {};
  TP.others = {};
  for (const [n, rows] of Object.entries(add)) {
    let o = old[n];
    if (!o) {
      o = { rows: [], robot: TP.robot };
      act("monitor_history", { robot: n, window: TP.keep }).then((r) => {   // what came before; the live rows follow it
        if (r.ok && r.robot === n) { const t = o.rows.length ? o.rows[0][0] : Infinity; o.rows = r.states.filter((x) => x[0] < t).concat(o.rows); }
      });
    } else if (o.rows.length && rows.length && rows[0][0] < o.rows[o.rows.length - 1][0] - 0.5) o.rows = [];   // its runner started again
    o.rows = o.rows.concat(rows);
    const t1 = o.rows.length ? o.rows[o.rows.length - 1][0] : 0;
    let i = 0; while (i < o.rows.length && o.rows[i][0] < t1 - TP.keep) i++;
    if (i) o.rows = o.rows.slice(i);
    TP.others[n] = o;
  }
}

function rebuildPlots() {  // the columns or the joints shown changed
  const r = plotRobot();
  if (r) { buildPlots(r); drawPlots(true); }
}

function plotsFor(name) {  // the live plots to another robot
  const r = st().teleop.robots.find((x) => x.name === name);
  if (!r || TP.robot === name) return;
  TP.robot = name; TP.states = []; TP.cmds = [];
  buildPlots(r); loadHistory();
}

function teleopCsv() {
  const r = plotRobot(), t0 = (TP.paused && TP.frozenEnd !== null ? TP.frozenEnd : tEnd()) - TP.window;
  const head = ["source", "t", ...["q", "dq", "tau"].flatMap((f) => r.joints.map((j) => `${f}_${j}`))];
  const rows = [head.join(",")];
  for (const row of TP.states) if (row[0] >= t0) rows.push(["measured", ...row].join(","));
  for (const row of TP.cmds) if (row[0] >= t0) rows.push(["commanded", ...row].join(","));
  const a = h("a", { href: URL.createObjectURL(new Blob([rows.join("\n")], { type: "text/csv" })), download: `${r.name}_live.csv` });
  a.click();
}

function robotSwitched() {  // another robot chosen (the robot bar): nothing of the last one's left in the fields
  if (tpBlank) tpBlank();
  if (typeof MN !== "undefined") { MN.rec = null; MN.data = null; }
}
const teleopStarted = () => {};  // (a teleop task started by a command: the studio's message says so)
var tpBlank;  // the teleop fields blanked (another robot or end-effector): tasks.js. No initializer: set before this line runs

function wireTeleop() {
  // another robot or end-effector: the fields are blank until its tool's pose fills them (no stale numbers sent)
  const blank = () => ["x", "y", "z", "r", "p", "w"].forEach((a) => { $("#tp-" + a).value = ""; });
  tpBlank = blank;  // (a var: wireTeleop runs before the rest of this file has, TP included)
  $("#tp-frame").addEventListener("change", (ev) => {   // (the fields filled again from this frame's pose, even the same frame chosen again)
    blank(); if (typeof TP !== "undefined") TP.filledFor = null; act("teleop_select", { frame: ev.target.value });
  });
  $("#tp-ori").addEventListener("change", (ev) => act("teleop_orientation", { on: ev.target.checked }));
  $("#tp-gizmo").addEventListener("change", (ev) => act("teleop_gizmo", { on: ev.target.checked }));
  $("#tp-trail").addEventListener("change", (ev) => act("teleop_trail", { on: ev.target.checked }));
  for (const b of ["#tp-clear", "#v-clear-path"]) $(b).addEventListener("click", () => act("teleop_clear"));
  $("#tp-csv").addEventListener("click", teleopCsv);
  $("#tp-from").addEventListener("click", () => act("teleop_from_tool").then(teleopStarted));
  $("#tp-send").addEventListener("click", () => {
    const r = tpRobot();
    if (!r || st().selected !== st().teleop.selected || $("#tp-frame").value !== r.frame
        || ["x", "y", "z", "r", "p", "w"].some((a) => $("#tp-" + a).value.trim() === "")) {
      return toast("error", "the target is not filled in yet");
    }
    const pos = ["x", "y", "z"].map((a) => +$("#tp-" + a).value);
    const rpy = ["r", "p", "w"].map((a) => +$("#tp-" + a).value / DEG);
    act("teleop_target", { pos, rpy, orientation: $("#tp-ori").checked }).then(teleopStarted);
  });
  for (const id of ["#tp-x", "#tp-y", "#tp-z", "#tp-r", "#tp-p", "#tp-w"]) {
    $(id).addEventListener("keydown", (ev) => { if (ev.key === "Enter") $("#tp-send").click(); });
  }
  const jog = [["x", "−x"], ["x", "+x"], ["y", "−y"], ["y", "+y"], ["z", "−z"], ["z", "+z"], ["roll", "−r"], ["roll", "+r"], ["pitch", "−p"], ["pitch", "+p"], ["yaw", "−yaw"], ["yaw", "+yaw"]];
  $("#tp-jog").replaceChildren(...jog.map(([axis, label]) => h("button", {
    title: `${axis} ${label[0] === "+" ? "up" : "down"} one step`,
    onclick: () => {
      const v = +$("#tp-step").value, sign = label[0] === "+" ? 1 : -1;
      const step = ["x", "y", "z"].includes(axis) ? v : (v * 100) / DEG;  // 0.01: 1 cm or 1 degree
      act("teleop_jog", { axis, step: sign * step }).then(teleopStarted);
    },
  }, label)));
  $$("#tp-window button").forEach((b) => b.addEventListener("click", () => {
    TP.window = +b.dataset.w;
    $$("#tp-window button").forEach((x) => x.classList.toggle("active", x === b));
    drawPlots(true);
  }));
  window.addEventListener("resize", () => drawPlots(true));
}
