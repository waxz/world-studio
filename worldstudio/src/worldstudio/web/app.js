// World Studio's panel. Talks to worldstudio/web.py: GET /api/state, POST /api/<action>, events from /api/events.
// The helpers (h, the token on every fetch, api, toasts, the splitter) are copied from robot_studio's studio/web/app.js.
"use strict";

const S = { state: null, live: null, tab: "explore", type: "all", search: "", collapsed: new Set(), dragging: false };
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
  return el;
}

// The server takes a POST to /api/ only with this page's token (web.py): every fetch of ours carries it.
const TOKEN = document.querySelector('meta[name="studio-token"]')?.content || "";
{
  const plainFetch = window.fetch.bind(window);
  window.fetch = (url, opt = {}) => {
    if (typeof url === "string" && url.startsWith("/api/")) opt = { ...opt, headers: { ...(opt.headers || {}), "X-Studio-Token": TOKEN } };
    return plainFetch(url, opt);
  };
}

async function api(path, body) {
  const opt = body === undefined ? {} : { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) };
  const r = await fetch(path, opt);
  if (r.status === 401) { location.href = "/login"; return {}; }
  let j;
  try { j = await r.json(); } catch { j = { ok: false, error: `${r.status} ${r.statusText}` }; }
  if (j && j.ok === false) toast("error", j.error || "failed");
  return j;
}
const act = (name, body = {}) => api("/api/" + name, body);

function toast(kind, text) {
  const t = h("div", { class: `toast ${kind}`, onclick: () => t.remove() }, text);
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

// the pose shown, per joint (the live event's, else the state's)
const qShown = () => (S.live && S.live.q_shown) || (st() && st().q_shown) || [];
const mode = () => (S.live && S.live.mode) || (st() && st().mode);

// ---------- the top bar, the link bar ----------
function renderTop() {
  const s = st();
  const path = s.config.path || "";
  $("#cfg-name").textContent = path.split("/").pop() || "(no file)";
  $("#cfg-meta").textContent = `${s.robot.name} · ${s.robot.joints.length} joints · ${fmt(s.robot.mass, 2)} kg (compiled) · ${path}`;
  $("#cfg-dirty").classList.toggle("hidden", !s.config.dirty);
  $("#tab-dirty").textContent = s.config.dirty ? "•" : "";
  $("#tab-dirty").className = "count" + (s.config.dirty ? " warn" : "");
  $("#btn-save").classList.toggle("primary", !!s.config.dirty);
  const rep = s.report;
  const ti = $("#tab-issues");
  ti.textContent = rep ? (rep.errors || rep.warnings || "") : "";
  ti.className = "count" + (rep && rep.errors ? " err" : rep && rep.warnings ? " warn" : "");
  if (s.message && s.message !== S.lastMessage) { toast("info", s.message); }
  S.lastMessage = s.message;
}

function renderLinkbar() {
  const L = S.live || st();
  const link = L.link;
  const dot = $("#link-dot"), txt = $("#link-text"), pill = $("#run-pill");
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
  $$("#mode-seg button").forEach((b) => {
    b.classList.toggle("active", b.dataset.mode === mode());
    if (b.dataset.mode === "follow") b.disabled = !st().has_link;
  });
  const d = $("#drive");
  d.checked = !!L.drive;
  d.disabled = !st().has_link;
  const tl = $("#tab-link");
  tl.textContent = L.drive ? "drive" : "";
  tl.className = "count" + (L.drive ? " warn" : "");
  // the clearances at the pose shown
  const c = L.clearance || {}, margin = L.margin || 0.005;
  const pill2 = (label, x) => {
    if (!x) return null;
    const cls = x[2] <= 0 ? "bad" : x[2] < margin ? "mid" : "good";
    return h("span", { class: `pill ${cls}`, title: `${label}: ${x[0]} - ${x[1]}` }, `${label} ${mm(x[2])}`);
  };
  $("#clear-pills").replaceChildren(...[pill2("self", c.self), pill2("world", c.world)].filter(Boolean));
}

// ---------- Explore ----------
function treeRows() {
  const s = st(), rows = [];
  const byParent = {};
  for (const j of s.robot.urdf_joints) (byParent[j.parent] = byParent[j.parent] || []).push(j);
  const moving = new Set(s.robot.joints.map((j) => j.name));
  rows.push({ kind: "robot", name: s.robot.name, depth: 0, meta: `${fmt(s.robot.mass, 2)} kg` });
  const visit = (link, depth) => {
    const L = s.robot.links.find((l) => l.name === link);
    rows.push({ kind: "link", name: link, depth, meta: L && L.mass ? `${fmt(L.mass, 3)} kg` : "", has: !!(byParent[link] || []).length });
    if (S.collapsed.has("link:" + link)) return;
    for (const j of byParent[link] || []) {
      if (j.type !== "fixed") rows.push({ kind: "joint", name: j.name, depth: depth + 1, moving: moving.has(j.name), meta: j.type });
      visit(j.child, depth + (j.type === "fixed" ? 1 : 2));
    }
  };
  if (s.robot.root) visit(s.robot.root, 1);
  rows.push({ kind: "world", name: "World", depth: 0, meta: `${s.world.objects.length} objects${s.world.ground ? " + ground" : ""}` });
  for (const o of s.world.objects) rows.push({ kind: "object", name: o.name, depth: 1, meta: o.shape, color: o.color });
  return rows;
}

function renderTree() {
  const s = st(), sel = s.selection;
  let rows = treeRows();
  const q = S.search.toLowerCase();
  if (S.type !== "all" || q) rows = rows.filter((r) => (S.type === "all" ? r.kind !== "robot" && r.kind !== "world" : r.kind === S.type) && r.name.toLowerCase().includes(q)).map((r) => ({ ...r, depth: 0 }));
  const shown = qShown();
  const jIdx = Object.fromEntries(s.robot.joints.map((j, k) => [j.name, k]));
  const icon = { robot: "◆", link: "▣", joint: "⟳", world: "▦", object: "■" };
  $("#tree").replaceChildren(...rows.map((r) => {
    const selected = sel && sel.kind === r.kind && sel.name === r.name;
    const ji = r.kind === "joint" ? jIdx[r.name] : undefined;
    const meta = ji !== undefined ? jfmt(s.robot.joints[ji], shown[ji]) : r.meta;
    const twisty = r.kind === "link" && r.has ? (S.collapsed.has("link:" + r.name) ? "▸" : "▾") : "";
    return h("div", {
      class: `row ${r.kind}${selected ? " selected" : ""}`, style: `padding-left:${10 + r.depth * 14}px`,
      onclick: (ev) => {
        if (ev.target.classList.contains("twisty") && twisty) {
          const k = "link:" + r.name;
          S.collapsed.has(k) ? S.collapsed.delete(k) : S.collapsed.add(k);
          return renderTree();
        }
        if (r.kind === "robot" || r.kind === "world") return select(null);
        select(selected ? null : { kind: r.kind, name: r.name });
      },
    }, h("span", { class: "twisty" }, twisty),
      r.kind === "object" ? h("span", { class: "dot", style: `background:${hex(r.color)}` }) : h("span", { class: "icon" }, icon[r.kind]),
      h("span", { class: "name" }, r.name),
      r.kind === "joint" && !r.moving ? h("span", { class: "tag" }, "not driven") : null,
      h("span", { class: "meta", "data-joint": ji !== undefined ? r.name : null }, meta));
  }));
}

async function select(sel) {
  await act("select", sel || {});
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

function poseCard() {
  const s = st();
  return h("div", {},
    h("div", { class: "d-head" }, h("span", { class: "d-kind" }, "pose"), h("span", { class: "d-title" }, s.robot.name),
      h("span", { class: "hint" }, mode() === "follow" ? "following the runner: a slider switches to Sliders" : "from the sliders")),
    ...s.robot.joints.map((j, k) => jointRow(j, k)),
    h("div", { class: "sel-actions" },
      h("button", { class: "btn small", onclick: () => act("initial") }, "Initial pose"),
      h("button", { class: "btn small", disabled: !s.has_link, onclick: () => act("from_robot"), title: "the sliders to the runner's measured pose" }, "From the robot")));
}

function renderDetails() {
  const s = st(), sel = s.selection, d = $("#details");
  if (!sel) return d.replaceChildren(poseCard());
  if (sel.kind === "joint") {
    const uj = s.robot.urdf_joints.find((j) => j.name === sel.name);
    const k = s.robot.joints.findIndex((j) => j.name === sel.name);
    const j = s.robot.joints[k];
    return d.replaceChildren(
      h("div", { class: "d-head" }, h("span", { class: "d-kind" }, "joint"), h("span", { class: "d-title" }, sel.name)),
      j ? jointRow(j, k) : h("div", { class: "hint" }, "not driven by the config (robot.joints)"),
      kv(["type", uj.type], ["parent → child", `${uj.parent} → ${uj.child}`], ["axis", vec(uj.axis, 3)], ["origin xyz", vec(uj.xyz, 4)],
        ["origin rpy", vec(uj.rpy, 4)], ["limits", j ? `${jfmt(j, j.lower)} … ${jfmt(j, j.upper)}${j.placeholder ? " ⚠ full turn" : ""}` : `${fmt(uj.lower)} … ${fmt(uj.upper)}`],
        ["effort", uj.effort !== null ? `${fmt(uj.effort, 1)} N m` : "–"], ["velocity", uj.velocity !== null ? `${fmt(uj.velocity, 2)} rad/s` : "–"],
        ["initial", j ? jfmt(j, j.initial) : "–"]));
  }
  if (sel.kind === "link") {
    const L = s.robot.links.find((l) => l.name === sel.name);
    const up = s.robot.urdf_joints.find((j) => j.child === sel.name);
    const I = L.inertia;
    return d.replaceChildren(
      h("div", { class: "d-head" }, h("span", { class: "d-kind" }, "link"), h("span", { class: "d-title" }, sel.name)),
      kv(["mass", `${fmt(L.mass, 4)} kg`], ["centre of mass", vec(L.com, 4)],
        ["inertia", I ? `ixx ${I[0].toExponential(2)}, iyy ${I[1].toExponential(2)}, izz ${I[2].toExponential(2)}` : "–"],
        ["products", I ? `ixy ${I[3].toExponential(2)}, ixz ${I[4].toExponential(2)}, iyz ${I[5].toExponential(2)}` : "–"],
        ["shapes", `${L.visuals} visual, ${L.collisions} collision`], ["parent joint", up ? `${up.name} (${up.type})` : "root"]));
  }
  if (sel.kind === "object") {
    const o = s.world.objects.find((x) => x.name === sel.name);
    if (!o) return d.replaceChildren(poseCard());
    return d.replaceChildren(
      h("div", { class: "d-head" }, h("span", { class: "d-kind" }, "object"), h("span", { class: "d-title" }, o.name)),
      kv(["shape", o.shape], ["size", vec(o.size, 3)], ["position", vec(o.pos, 3)], ["rpy", vec(o.rpy.map((x) => x * DEG), 1) + "°"],
        ["collision", o.collision ? "yes" : "no (shown only)"]),
      h("div", { class: "sel-actions" }, h("button", { class: "btn small primary", onclick: () => openTab("design") }, "Edit in Design")));
  }
  d.replaceChildren(poseCard());
}

// the live values without rebuilding the controls (a slider being dragged keeps its place)
function updateLiveValues() {
  const s = st();
  if (!s) return;
  const q = qShown();
  s.robot.joints.forEach((j, k) => {
    for (const el of $$(`[data-jv="${CSS.escape(j.name)}"]`)) el.textContent = jfmt(j, q[k]);
    for (const el of $$(`[data-joint="${CSS.escape(j.name)}"]`)) el.textContent = jfmt(j, q[k]);
    if (!S.dragging) for (const el of $$(`[data-jr="${CSS.escape(j.name)}"]`)) el.value = q[k];
  });
}

// ---------- Project ----------
function renderProject() {
  const s = st(), c = s.config, r = s.robot;
  $("#proj-file").replaceChildren(h("div", { class: "card-title" }, "File ", h("span", { class: "hint" }, c.dirty ? "the world has unsaved changes" : "saved")),
    kv(["config", c.path || "–"]),
    h("div", { class: "row-actions" }, h("button", { class: "btn small" + (c.dirty ? " primary" : ""), onclick: () => act("save") }, "Save the world"),
      h("button", { class: "btn small", onclick: () => act("reload") }, "Reload")));
  $("#proj-robot").replaceChildren(h("div", { class: "card-title" }, "Robot"),
    kv(["name", r.name], ["URDF", r.urdf], ["mass (compiled)", `${fmt(r.mass, 3)} kg`], ["joints", r.joints.map((j) => j.name).join(", ")],
      ["tip frame", r.tip || "–"], ["base position", vec(r.base_pos, 3)], ["collision shapes", r.collision_shapes]));
  const ru = c.runner;
  $("#proj-runner").replaceChildren(h("div", { class: "card-title" }, "Runner"),
    kv(["simulator", ru.kind], ["time step", `${fmt(ru.dt * 1000, 2)} ms, state every ${ru.publish_every}`], ["speed", `${ru.speed}×`],
      ["actuator", `${ru.actuator.name || "(unnamed)"} · ${ru.actuator.kind}`], ["no command", `hold after ${ru.command_timeout} s`],
      ["collision check", `${ru.collision.check}, margin ${mm(ru.collision.margin)}, on a hit: ${ru.collision.on_hit}`],
      ["self-contacts", ru.collision.simulator ? "in the simulator" : "off in the simulator"]));
  const co = c.controller;
  $("#proj-controller").replaceChildren(h("div", { class: "card-title" }, "Controller"),
    kv(["kind", `${co.kind} (${co.path} path)`], ["rate", `${co.rate} Hz`], ["limits", `${co.max_speed} rad/s, ${co.max_acc} rad/s²`],
      ["points", `${co.points.length} × ${co.cycles} cycles, hold ${co.hold} s`]),
    s.plan_error ? h("div", { class: "issue error" }, h("b", {}, "plan"), s.plan_error) : null);
  const labels = { visual: "visual meshes", collision: "collision shapes", world: "world", points: "points", plan: "planned path", tip: "tool frame" };
  $("#display").replaceChildren(...Object.entries(s.display).map(([k, v]) =>
    h("label", { class: "switch mini" }, h("input", { type: "checkbox", checked: v, onchange: (ev) => act("display", { [k]: ev.target.checked }) }), h("span"), labels[k] || k)));
  $("#proj-text").textContent = c.text || "";
}

// ---------- Design ----------
function renderDesign() {
  const s = st(), sel = s.selection;
  $("#ground").checked = s.world.ground;
  const objs = s.world.objects;
  $("#objects").replaceChildren(...(objs.length ? objs.map((o) => h("div", {
    class: "el-row" + (sel && sel.kind === "object" && sel.name === o.name ? " selected" : ""),
    onclick: () => select(sel && sel.kind === "object" && sel.name === o.name ? null : { kind: "object", name: o.name }),
  }, h("span", { class: "swatch", style: `background:${hex(o.color)}` }), h("span", { class: "name" }, o.name),
    h("span", { class: "hint" }, o.shape + (o.collision ? "" : " · no collision")), h("span", { class: "meta" }, vec(o.pos, 2)))) :
    [h("div", { class: "empty" }, "No objects: add a box, a cylinder or a sphere.")]));
  const o = sel && sel.kind === "object" ? objs.find((x) => x.name === sel.name) : null;
  const form = $("#obj-form");
  form.classList.toggle("hidden", !o);
  if (!o) return form.replaceChildren();
  const upd = (fields) => act("world_update", { name: o.name, fields });
  const xyz = (vals, step, onset, scale = 1) => h("span", { class: "xyz" }, ...vals.map((v, i) => [
    h("span", { class: "ax" }, "xyz"[i]),
    h("input", { class: "num", type: "number", step, value: +(v * scale).toFixed(4), onchange: (ev) => { const nv = vals.map((x) => x * scale); nv[i] = +ev.target.value; onset(nv.map((x) => x / scale)); } })]).flat());
  const sizeLabels = { box: ["x", "y", "z"], cylinder: ["radius", "height"], sphere: ["radius"] }[o.shape];
  form.replaceChildren(h("div", { class: "card-title" }, `Object: ${o.name}`),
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

// ---------- Kinematics ----------
function renderKin() {
  const s = st(), tip = (S.live && S.live.tip) || s.tip;
  if (!tip) {
    $("#kin-tip").replaceChildren(h("div", { class: "card-title" }, "Tool frame"), h("div", { class: "hint" }, "no tip frame (robot.tip) in the config"));
  } else {
    $("#kin-tip").replaceChildren(h("div", { class: "card-title" }, `Tool frame: ${tip.frame} `, h("span", { class: "hint" }, "in the robot's base frame, at the pose shown")),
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
function renderLink() {
  const s = st(), L = S.live || s, link = L.link, c = s.config.link;
  const mode = link && link.broadcast === true ? "broadcast (every reader gets every state)" : link && link.broadcast === false ? "queue (one reader)" : "–";
  $("#link-card").replaceChildren(h("div", { class: "card-title" }, "Data link ", h("span", { class: "hint" }, "linkmsg on fastmq")),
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
  $("#drive-card").replaceChildren(h("div", { class: "card-title" }, "Drive ", h("span", { class: "hint" }, "the sliders as JointCommand, at most controller.max_speed")),
    h("label", { class: "switch" }, h("input", { type: "checkbox", checked: !!L.drive, disabled: !s.has_link, onchange: (ev) => act("drive", { on: ev.target.checked }) }), h("span"),
      L.drive ? "driving the robot" : "not driving"),
    h("div", { class: "hint" }, s.drive_note || "fastmq allows one writer a topic: refused while a controller runs (and a controller started later is refused while this drives)."));
}

// ---------- Checks ----------
function renderChecks() {
  const s = st(), rep = s.report;
  $("#btn-verify").disabled = s.verifying;
  $("#verify-state").textContent = s.verifying ? "verifying…" : rep ? `${rep.errors} errors, ${rep.warnings} warnings` : "not run";
  const cls = { ok: "info", warn: "warning", error: "error" };
  $("#report").classList.toggle("hidden", !rep);
  if (!rep) return;
  $("#report").replaceChildren(h("div", { class: "card-title" }, "Report"),
    ...rep.findings.map((f) => h("div", { class: `issue ${cls[f.level]}` }, h("b", {}, f.check), h("span", {}, f.message))));
}

// ---------- state and events ----------
function renderAll() {
  if (!st()) return;
  renderTop(); renderLinkbar(); renderTree(); renderDetails(); renderProject(); renderDesign(); renderKin(); renderLink(); renderChecks();
}

async function loadState() {
  const s = await api("/api/state");
  if (!s || !s.robot) return;
  S.state = s;
  S.live = null;
  renderAll();
}

let stateTimer = null;
function onEvent(ev) {
  if (ev.type === "state") {  // something changed: read it once (several close together are one read)
    clearTimeout(stateTimer);
    stateTimer = setTimeout(loadState, 30);
  } else if (ev.type === "live") {
    const modeBefore = mode();
    S.live = ev;
    renderLinkbar();
    updateLiveValues();
    if (modeBefore !== ev.mode) renderDetails();
    if (S.tab === "kin") renderKin();
    if (S.tab === "link") renderLink();
  }
}

function openTab(name) {
  $$(".tab").forEach((x) => x.classList.toggle("active", x.dataset.tab === name));
  $$(".tabpane").forEach((p) => p.classList.toggle("active", p.id === "tab-" + name));
  S.tab = name;
  if (name === "design" || name === "explore") { renderTree(); renderDetails(); renderDesign(); }
}

// ---------- wiring ----------
function wire() {
  $$(".tab").forEach((t) => t.addEventListener("click", () => openTab(t.dataset.tab)));
  $$("#type-seg button").forEach((b) => b.addEventListener("click", () => {
    S.type = b.dataset.type;
    $$("#type-seg button").forEach((x) => x.classList.toggle("active", x === b));
    renderTree();
  }));
  $("#search").addEventListener("input", (ev) => { S.search = ev.target.value; renderTree(); });
  $$("#mode-seg button").forEach((b) => b.addEventListener("click", () => act("mode", { mode: b.dataset.mode })));
  $("#drive").addEventListener("change", (ev) => act("drive", { on: ev.target.checked }).then(() => loadState()));
  $$("#views button").forEach((b) => b.addEventListener("click", () => act("view", { view: b.dataset.v })));
  $("#btn-save").addEventListener("click", () => act("save"));
  $("#btn-reload").addEventListener("click", () => act("reload"));
  $$("[data-add]").forEach((b) => b.addEventListener("click", () => act("world_add", { shape: b.dataset.add })));
  $("#ground").addEventListener("change", (ev) => act("ground", { on: ev.target.checked }));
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
  const cfg = await api("/api/config");
  $("#viser").src = cfg.viser_path;   // the 3D view, through this page's own port
  $("#btn-logout").classList.toggle("hidden", !cfg.signed_in);
  await loadState();
  const es = new EventSource("/api/events");
  es.onmessage = (m) => onEvent(JSON.parse(m.data));
  es.onerror = () => { $("#link-text").textContent = "the studio is not answering"; $("#link-dot").className = "dot-lg off"; };
  es.onopen = () => loadState();
})();
