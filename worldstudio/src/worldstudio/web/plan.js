// World Studio: the plan editor (the Layout tab's 2D view, over the 3D view), where the floor plan is drawn top-down on
// a canvas and the sketches are edited in the browser, the way CAD does:
//   - drawn: the grid, the drawings (DXF, their layers' colours), the equipment's outlines, the robots, the sketches
//     with their grips (the active sketch bright; the others, and those at another height, faded)
//   - as the pointer moves: the crosshair and the pickbox, the snap (CAD's marks: □ endpoint, △ midpoint, ○ centre,
//     ✕ intersection, ⧗ nearest), tracking guides (aligned x or y, polar angles), ortho, the tool's rubber band with
//     its dimensions, a box by the pointer (dynamic input)
//   - the sketches are edited here (SK): line chains, rectangles (turned, or by 3 points), circles, arcs, trim,
//     extend, erase (a selection, then confirmed), the sketch manager (names, heights, shown or not, each line and
//     arc's numbers); undo and redo here; sent to the server (layout_sketches) a moment after an edit is done, and
//     before what needs them there (placing along a line, Save, another project): the 3D view then shows them
//   - placing equipment and a drawing's position: the server's tools (each click a snapped point, layout_point)
// Wheel: zoom at the pointer · middle or right drag: pan · Home, Fit or a middle double-click: all of it · a click
// with no tool: the robot, the equipment or the object under it chosen; a drag (Edit) moves it.
"use strict";

const PL = { on: true, parts: { drawings: null, sketches: null, assets: null }, extent: null, versions: {},
  loading: false, cx: 0, cy: 0, k: 20, W: 0, H: 0, mouse: null, hit: null, pan: null, raf: 0, idxS: null, idxK: null,
  pickPx: 12, box: null, fitted: false, drag: null, objOf: null, objs: [], objV: 0 };   // drag: a thing held {kind, name, from, down, at, moving}
const SK = { list: [], active: 0, base: null, dirty: false, syncing: false, sent: 0, lost: [], timer: null, undo: [], redo: [], open: null };
let CT = null;   // the tool in the browser: {mode, points, start, chain, angle, sel: Map, note}
const SK_MODES = new Set(["line", "rect", "rect3", "circle", "arc", "trim", "extend", "erase", "point", "angle", "length"]);

const D = (dark, light) => (document.documentElement.dataset.theme === "light" ? light : dark);
const plCanvas = () => $("#plan-canvas");
const plW2S = (x, y) => [PL.W / 2 + (x - PL.cx) * PL.k, PL.H / 2 - (y - PL.cy) * PL.k];
const plS2W = (sx, sy) => [PL.cx + (sx - PL.W / 2) / PL.k, PL.cy - (sy - PL.H / 2) / PL.k];
const plCursor = () => (PL.hit ? PL.hit.point : null);
const skActive = () => SK.list[SK.active];
const skZ = () => (skActive() ? +skActive().z || 0 : 0);
const sameZ = (z) => Math.abs((+z || 0) - skZ()) < 0.05;
const serverTool = () => st() && st().layout && st().layout.tool;
function curTool() {   // the tool on: the browser's (a sketch's) or the server's (placing)
  if (CT) return { ...CT, local: true, hint: ctHint(), segments: CT.chain.length, kind: null, asset: null };
  return serverTool();
}

// ---------- show it, its geometry (in parts: only what changed is read again) ----------
function planShow() {
  const show = S.tab === "layout" && PL.on;
  $("#plan").classList.toggle("hidden", !show);
  $("#viser").style.visibility = show ? "hidden" : "";   // behind the plan: not drawn (its frames cost the page's time)
  $("#plan-3d").classList.toggle("active", !show);
  $("#plan-2d").classList.toggle("active", show);
  const sw = $("#plan-switch");   // the viewer's one view toolbar: the camera's views always; the plan's own (2D, Fit, position) in Layout
  sw.classList.remove("hidden");
  sw.classList.toggle("in-layout", S.tab === "layout");
  sw.classList.toggle("on-plan", show);
  if (show) { planResize(); planSync(); }
  if (S.tab !== "layout") skFlush();
}
async function planSync() {
  const L = st() && st().layout;
  if (!L || PL.loading) { planDraw(); return; }
  const v = L.versions || {}, want = ["drawings", "sketches", "assets"].filter((p) => PL.versions[p] !== v[p] && !(p === "sketches" && (SK.dirty || SK.syncing)));
  if (!want.length) { planDraw(); return; }
  PL.loading = true;
  const r = await api("/api/layout_plan", { parts: want });
  PL.loading = false;
  if (!r || r.ok === false) return;
  PL.extent = r.extent;
  for (const p of want) { if (r[p] !== undefined) { PL.parts[p] = r[p]; PL.versions[p] = r.versions[p]; } }
  if (want.includes("sketches") && !SK.dirty && !SK.syncing) {   // the server's sketches (another page, an undo there): ours anew
    SK.list = JSON.parse(JSON.stringify(r.sketches)); SK.active = Math.min(r.active || 0, SK.list.length - 1); SK.base = r.versions.sketches;
    SK.undo = []; SK.redo = [];
    renderSketches();
  }
  if (want.includes("drawings") || want.includes("assets")) {
    planIndexStatic();
    if (PL.fitted) { SK.undo = []; SK.redo = []; }   // other steps since: Ctrl+Z goes to the server's undo (in order)
  }
  planIndexSketch();
  if (!PL.fitted) { PL.fitted = true; planFit(); }
  planDraw();
  if (PL.versions.drawings !== (st().layout.versions || {}).drawings || PL.versions.assets !== (st().layout.versions || {}).assets) planSync();
}
function planFit() {
  const P = [...plRobots().flatMap((r) => [[r.pos[0] - 0.7, r.pos[1] - 0.7], [r.pos[0] + 0.7, r.pos[1] + 0.7]]), ...plObjects().flatMap((o) => o.outline)];
  if (PL.extent) P.push([PL.extent[0], PL.extent[1]], [PL.extent[2], PL.extent[3]]);
  const [x0, y0, x1, y1] = P.length ? [0, 1].map((i) => Math.min(...P.map((p) => p[i]))).concat([0, 1].map((i) => Math.max(...P.map((p) => p[i])))) : [-5, -5, 5, 5];
  PL.cx = (x0 + x1) / 2; PL.cy = (y0 + y1) / 2;
  PL.k = 0.9 * Math.min(PL.W / Math.max(x1 - x0, 2), PL.H / Math.max(y1 - y0, 2));
  planDraw();
}
function planResize() {
  const c = plCanvas(), r = c.parentElement.getBoundingClientRect(), dpr = window.devicePixelRatio || 1;
  if (!r.width || (Math.round(r.width) === PL.W && Math.round(r.height) === PL.H && c.width === Math.round(PL.W * dpr))) return;   // (dpr: another screen, or the browser's zoom)
  PL.W = Math.round(r.width); PL.H = Math.round(r.height);
  c.width = Math.round(PL.W * dpr); c.height = Math.round(PL.H * dpr); c.style.width = `${PL.W}px`; c.style.height = `${PL.H}px`;
}

// ---------- the sketches, edited here and sent when an edit is done ----------
function skCommit(mutate, note) {   // one edit: undo kept, the plan drawn, sent a moment later
  SK.undo.push(JSON.stringify({ list: SK.list, active: SK.active })); SK.undo.splice(0, SK.undo.length - 200); SK.redo = [];
  mutate();
  SK.dirty = true;
  if (CT && note) CT.note = note;
  planIndexSketch(); planDraw(); renderSketches(); renderLayoutTool();
  clearTimeout(SK.timer); SK.timer = setTimeout(skSync, 800);
}
function skUndo(redo = false) {
  const from = redo ? SK.redo : SK.undo, to = redo ? SK.undo : SK.redo;
  if (!from.length) return false;
  to.push(JSON.stringify({ list: SK.list, active: SK.active }));
  const s = JSON.parse(from.pop()); SK.list = s.list; SK.active = s.active;
  SK.dirty = true; if (CT) { CT.points = []; CT.chain = []; CT.start = null; }
  planIndexSketch(); planDraw(); renderSketches(); renderLayoutTool();
  clearTimeout(SK.timer); SK.timer = setTimeout(skSync, 800);
  return true;
}
async function skSync() {
  clearTimeout(SK.timer);
  if (!SK.dirty || SK.syncing) return;
  SK.syncing = true; SK.dirty = false; renderSketches();
  const id = `${LIVE.id}-${++SK.sent}`;
  const r = await api("/api/layout_sketches", { sketches: SK.list, active: SK.active, base: SK.base, id, after: SK.lost });
  SK.syncing = false;
  if (r && r.ok !== false) { SK.lost = []; SK.base = r.versions.sketches; PL.versions.sketches = r.versions.sketches; }
  else if (r && r.lost) {   // no answer: the drawing stays here, and goes again a little later
    SK.lost = [...SK.lost, id].slice(-50); SK.dirty = true; clearTimeout(SK.timer); SK.timer = setTimeout(skSync, 3000);
    return renderSketches();
  } else { SK.lost = []; SK.dirty = false; PL.versions.sketches = null; toast("error", "the sketches were changed elsewhere: read again"); planSync(); }
  if (SK.dirty) skSync();
  renderSketches();
}
async function skFlush() { if (SK.dirty) await skSync(); while (SK.syncing) await new Promise((r) => setTimeout(r, 50)); }

// ---------- the snap index: the drawings and the equipment (once), the sketches (after each edit) ----------
function plGridIndex(pts, segs, cellHint) {
  const cell = Math.max(cellHint, 1e-3), pc = new Map(), sc = new Map();
  pts.forEach((p, i) => { const k = `${Math.floor(p[0] / cell)},${Math.floor(p[1] / cell)}`; (pc.get(k) || pc.set(k, []).get(k)).push(i); });
  segs.forEach((s, i) => {
    const [cx0, cx1] = [Math.floor(Math.min(s[0], s[2]) / cell), Math.floor(Math.max(s[0], s[2]) / cell)];
    const [cy0, cy1] = [Math.floor(Math.min(s[1], s[3]) / cell), Math.floor(Math.max(s[1], s[3]) / cell)];
    if ((cx1 - cx0 + 1) * (cy1 - cy0 + 1) > 4000) { (sc.get("*") || sc.set("*", []).get("*")).push(i); return; }
    for (let x = cx0; x <= cx1; x++) for (let y = cy0; y <= cy1; y++) { const k = `${x},${y}`; (sc.get(k) || sc.set(k, []).get(k)).push(i); }
  });
  return { pts, segs, cell, pc, sc };
}
function plCellSize() { const e = PL.extent || [-5, -5, 5, 5]; return Math.max((e[2] - e[0]) + (e[3] - e[1]), 1) / 150; }
function planIndexStatic() {
  const pts = [], segs = [];
  for (const d of PL.parts.drawings || []) {
    for (const s of d.segments) { segs.push(s); pts.push([s[0], s[1], "endpoint"], [s[2], s[3], "endpoint"], [(s[0] + s[2]) / 2, (s[1] + s[3]) / 2, "midpoint"]); }
    for (const p of d.inserts) pts.push([p[0], p[1], "block"]);
  }
  for (const a of PL.parts.assets || []) { for (const e of a.ends) pts.push([e[0], e[1], "endpoint", a.name]); if (a.centre) pts.push([a.centre[0], a.centre[1], "center", a.name]); }
  PL.idxS = plGridIndex(pts, segs, plCellSize());
}
function planIndexSketch() {
  const pts = [], segs = [];
  for (const x of SK.list) {
    if (x.visible === false) continue;
    for (const [x0, y0, x1, y1] of x.lines) { segs.push([x0, y0, x1, y1]); pts.push([x0, y0, "endpoint"], [x1, y1, "endpoint"], [(x0 + x1) / 2, (y0 + y1) / 2, "midpoint"]); }
    for (const a of x.arcs) {
      const P = CAD.arcPolyline(a, 4);
      for (let i = 0; i + 1 < P.length; i++) segs.push([...P[i], ...P[i + 1]]);
      pts.push([a[0], a[1], "center"]);
      if (!CAD.isCircle(a)) pts.push([...P[0], "endpoint"], [...P[P.length - 1], "endpoint"], [...P[Math.floor(P.length / 2)], "midpoint"]);
    }
  }
  PL.idxK = plGridIndex(pts, segs, plCellSize());
}
function plNear(idx, map, x, y, r) {
  if (!idx) return [];
  const out = new Set(idx[map].get("*") || []);
  for (let i = Math.floor((x - r) / idx.cell); i <= Math.floor((x + r) / idx.cell); i++)
    for (let j = Math.floor((y - r) / idx.cell); j <= Math.floor((y + r) / idx.cell); j++) for (const n of idx[map].get(`${i},${j}`) || []) out.add(n);
  return [...out];
}
function plNearPts(x, y, r) { const o = []; for (const idx of [PL.idxS, PL.idxK]) for (const i of plNear(idx, "pc", x, y, r)) { const q = idx.pts[i]; if (!(PL.drag && PL.drag.kind === "asset" && q[3] === PL.drag.name)) o.push(q); } return o; }   // a thing in the hand does not snap to itself
function plNearSegs(x, y, r) { const o = []; for (const idx of [PL.idxS, PL.idxK]) for (const i of plNear(idx, "sc", x, y, r)) o.push(idx.segs[i]); return o; }

function plObjects() {   // the world's boxes, cylinders and spheres seen from above: {name, pos, outline, area, color, z}
  const list = (st() && st().world && st().world.objects) || [];
  if (PL.objOf !== list) {
    PL.objOf = list; PL.objV++;
    PL.objs = list.map((o) => { const outline = CAD.footprint(o); return { name: o.name, pos: o.pos, z: o.pos[2], color: o.color, outline, area: CAD.area(outline) }; }).sort((a, b) => b.area - a.area);
  }
  return PL.objs;
}
const plRobots = () => (st() ? st().robots.map((r) => ({ name: r.name, pos: r.base_pos })) : []);
function plMinor() { return [0.001, 0.005, 0.01, 0.05, 0.1, 0.5, 1, 5, 10, 50, 100, 500, 1000].find((s) => s * PL.k >= 10) || 1000; }   // the finest grid drawn at this zoom (m)
// A coordinate on the grid. The step (5 cm) can be finer than the lines drawn (50 cm): then steps of 3 pixels, which nobody sees. So while a thing
// is placed or moved the drawn lines hold it too: within 10 pixels (at most 0.3 of a cell) it goes onto the line, between them onto the step.
function plOnGrid(v, g, hold) {
  const m = plMinor(), n = m / g, line = Math.round(v / m) * m;
  const q = hold && n > 1.001 && Math.abs(n - Math.round(n)) < 1e-6 && Math.abs(v - line) * PL.k < Math.min(10, 0.3 * m * PL.k) ? line : Math.round(v / g) * g;
  return +q.toFixed(6);
}

// ---------- snapping: ortho, object snaps, nearest, tracking, grid ----------
function plSnap(p) {
  const L = st().layout, t = curTool(), on = L.on ? new Set(L.snaps) : new Set(L.snaps.filter((k) => k === "grid")), r = PL.pickPx / PL.k;   // SNAP (F3) is the object snaps; GRID (F9) snaps on its own
  const last = t && t.points && t.points.length ? t.points[t.points.length - 1] : null;
  const hold = !!PL.drag || (!!t && ["place", "robot", "drawing"].includes(t.mode));
  let [x, y] = p;
  if (L.ortho && last) { const dx = x - last[0], dy = y - last[1]; if (Math.abs(dx) >= Math.abs(dy)) y = last[1]; else x = last[0]; }
  const raw = [x, y];
  const kindOn = (k) => on.has(k === "block" || k === "first point" ? "endpoint" : k);
  let best = null;
  const consider = (px, py, kind) => {
    const d = Math.hypot(px - x, py - y), rank = kind === "midpoint" ? 1 : kind === "intersection" ? 0.5 : 0;
    if (d < r && (!best || rank < best.rank || (rank === best.rank && d < best.d))) best = { point: [px, py], snap: kind, d, rank };
  };
  for (const q of plNearPts(x, y, r)) if (kindOn(q[2])) consider(q[0], q[1], q[2]);
  if (t && t.start) consider(t.start[0], t.start[1], "first point");
  const nearSegs = plNearSegs(x, y, Math.max(r * 4, 0.2)).slice(0, 400);
  if (on.has("intersection")) {
    const close = nearSegs.filter((s) => CAD.distLine([x, y], s) < r * 2).slice(0, 60);
    for (let a = 0; a < close.length; a++) for (let b = a + 1; b < close.length; b++) {
      const h = CAD.segSeg(close[a], close[b]);
      if (h) consider(close[a][0] + h[0] * (close[a][2] - close[a][0]), close[a][1] + h[0] * (close[a][3] - close[a][1]), "intersection");
    }
  }
  if (best) return { point: best.point, snap: best.snap, raw };
  if (on.has("nearest")) {
    let nb = null;
    for (const s of nearSegs) {
      const dx = s[2] - s[0], dy = s[3] - s[1], L2 = dx * dx + dy * dy, u = L2 > 1e-18 ? Math.min(Math.max(((x - s[0]) * dx + (y - s[1]) * dy) / L2, 0), 1) : 0;
      const q = [s[0] + u * dx, s[1] + u * dy], d = Math.hypot(q[0] - x, q[1] - y);
      if (d < r && (!nb || d < nb.d)) nb = { point: q, d };
    }
    if (nb) return { point: nb.point, snap: "on a line", raw };
  }
  const tr = plTrack([x, y], r, on, last, L.grid, L.ortho, hold);
  if (tr) return { ...tr, raw };
  if (on.has("grid")) {
    const g = L.grid;
    if (L.ortho && last) { const dx = x - last[0], dy = y - last[1], Ln = Math.hypot(dx, dy), s = Ln > 1e-12 ? Math.round(Ln / g) * g / Ln : 0; return { point: [last[0] + dx * s, last[1] + dy * s], snap: "ortho", raw }; }
    const q = [plOnGrid(x, g, hold), plOnGrid(y, g, hold)], m = plMinor(), line = (v) => Math.abs(v / m - Math.round(v / m)) < 1e-6;
    return { point: q, snap: hold && line(q[0]) && line(q[1]) ? "grid point" : hold && (line(q[0]) || line(q[1])) ? "grid line" : "grid", raw };
  }
  return { point: [x, y], snap: L.ortho && last ? "ortho" : "free", raw };
}
function plTrack(p, r, on, last, g, ortho, hold) {
  const snapG = (v) => (on.has("grid") ? Math.round(v / g) * g : v);
  let ax = null, ay = null;
  if (on.has("align")) {
    const cand = plNearPts(p[0], p[1], 40 * r);
    if (last) cand.push([last[0], last[1], "last"]);
    let bx = null, by = null;
    for (const q of cand) {
      const d = Math.hypot(q[0] - p[0], q[1] - p[1]);
      if (d < 1e-9) continue;
      if (Math.abs(q[0] - p[0]) < 0.6 * r && (!bx || d < bx.d)) bx = { q, d };
      if (Math.abs(q[1] - p[1]) < 0.6 * r && (!by || d < by.d)) by = { q, d };
    }
    ax = bx && bx.q; ay = by && by.q;
  }
  let polar = null;
  if (on.has("polar") && last && !ortho) {
    const vx = p[0] - last[0], vy = p[1] - last[1], len = Math.hypot(vx, vy);
    if (len > r) {
      const ang = Math.atan2(vy, vx) * 180 / Math.PI, tA = Math.round(ang / 15) * 15;
      if (Math.abs(len * Math.sin((ang - tA) * Math.PI / 180)) < 0.6 * r) polar = { a: tA, u: [Math.cos(tA * Math.PI / 180), Math.sin(tA * Math.PI / 180)] };
    }
  }
  const deg = (a) => `${((a % 360) + 360) % 360}°`;
  if (ax && ay) return { point: [ax[0], ay[1]], snap: "aligned x and y", track: [[ax, [ax[0], ay[1]]], [ay, [ax[0], ay[1]]]] };
  if ((ax || ay) && polar) {
    const f = ax || ay, axis = ax ? 0 : 1;
    if (Math.abs(polar.u[axis]) > 0.05) {
      const s = (f[axis] - last[axis]) / polar.u[axis];
      if (s > 0) { const q = [last[0] + s * polar.u[0], last[1] + s * polar.u[1]]; return { point: q, snap: `polar ${deg(polar.a)} and aligned`, track: [[f, q], [last, q]] }; }
    }
  }
  if (ax) { const q = [ax[0], on.has("grid") ? plOnGrid(p[1], g, hold) : p[1]]; return { point: q, snap: "aligned x", track: [[ax, q]] }; }
  if (ay) { const q = [on.has("grid") ? plOnGrid(p[0], g, hold) : p[0], ay[1]]; return { point: q, snap: "aligned y", track: [[ay, q]] }; }
  if (polar) {
    const s = Math.max(snapG((p[0] - last[0]) * polar.u[0] + (p[1] - last[1]) * polar.u[1]), 0);
    return { point: [last[0] + s * polar.u[0], last[1] + s * polar.u[1]], snap: `polar ${deg(polar.a)}`, track: [[last, [last[0] + s * polar.u[0], last[1] + s * polar.u[1]]]] };
  }
  return null;
}

// ---------- placing a free-standing part: its place, its direction, then a confirmation (a preview all along) ----------
const PLC = { pos: null, yaw: 0, fixed: false, fp: {} };   // pos: the chosen place; yaw (rad); fixed: the direction chosen too
const PLC_FREE = (t) => t && t.mode === "place" && !["belt", "roller", "diverter", "wheel_sorter", "curved_belt", "curved_roller", "ir_sensor", "laser_banner", "source"].includes(t.kind);
function plcActive() { const t = serverTool(), f = PLC_FREE(t) ? t : null; if (!f && PLC.pos) { PLC.pos = null; PLC.fixed = false; } return f; }
function plcReset() { PLC.pos = null; PLC.fixed = false; renderLayoutTool(); planDraw(); }
function plcHint() {
  if (!plcActive()) return "";
  return !PLC.pos ? "its place: click (the preview follows the pointer)" : !PLC.fixed ? "its direction: move the pointer, click to fix it (Left/Right: 15°)" : "Enter or Place it: put it there · turn it with the buttons · Esc: back";
}
async function plcFootprint(asset) {
  if (!(asset in PLC.fp)) { PLC.fp[asset] = []; const r = await act("layout_footprint", { asset }); PLC.fp[asset] = r.ok ? r.outlines : []; planDraw(); }
}
function plcTurn(deg) { if (!PLC.pos) return; PLC.yaw += deg * Math.PI / 180; PLC.fixed = true; renderLayoutTool(); planDraw(); }
function plcPoint(hit) {   // a click while placing a free-standing part
  if (!PLC.pos) { PLC.pos = hit.point; PLC.fixed = false; renderLayoutTool(); planDraw(); return; }
  if (!PLC.fixed) { PLC.yaw = plcYawTo(hit.point); PLC.fixed = true; renderLayoutTool(); planDraw(); return; }
  plcConfirm();
}
function plcYawTo(q) {
  const dx = q[0] - PLC.pos[0], dy = q[1] - PLC.pos[1];
  if (Math.hypot(dx, dy) < 0.05) return PLC.yaw;
  const a = Math.atan2(dy, dx), s = Math.PI / 12;
  return Math.round(a / s) * s;
}
async function plcConfirm() {
  const t = plcActive();
  if (!t || !PLC.pos || !PLC.fixed) return;
  const [x, y] = PLC.pos, yaw = ((PLC.yaw * 180 / Math.PI) % 360 + 360) % 360;
  PLC.pos = null; PLC.fixed = false;
  await act("layout_tool", { mode: "place", asset: t.asset, yaw_deg: yaw });
  await act("layout_point", { x, y, snap: "free", radius: 0 });
  PLC.yaw = yaw * Math.PI / 180;   // the next one starts turned the same way
  renderLayoutTool(); planDraw();
}
function plRobotGhost(g, p, set, name = LY.robot ? LY.robot.name : "robot") {   // a robot to add or in the hand: where its base goes
  const s = plW2S(p[0], p[1]), r = Math.max(6, 0.25 * PL.k), c = set ? "#22b35a" : D("#a78bfa", "#7c3aed");
  g.save(); g.strokeStyle = c; g.lineWidth = 2; g.fillStyle = set ? "rgba(34,179,90,.18)" : "rgba(124,58,237,.12)"; if (!set) g.setLineDash([5, 3]);
  g.beginPath(); g.arc(s[0], s[1], r, 0, 2 * Math.PI); g.fill(); g.stroke();
  g.setLineDash([]); plCentre(g, s); plText(g, `${name}  ${p[0].toFixed(2)}, ${p[1].toFixed(2)}`, s[0] + r + 4, s[1] + 4, c, 12, "left"); g.restore();
}
function plCentre(g, s) { g.lineWidth = 1.5; g.beginPath(); g.moveTo(s[0] - 5, s[1]); g.lineTo(s[0] + 5, s[1]); g.moveTo(s[0], s[1] - 5); g.lineTo(s[0], s[1] + 5); g.stroke(); }
function plcGhost(g, hit) {   // the preview: the part's outline at the place and direction, an arrow for its direction
  const t = plcActive();
  if (!t) return;
  plcFootprint(t.asset);
  const pos = PLC.pos || hit.point, yaw = PLC.pos && !PLC.fixed ? plcYawTo(hit.point) : PLC.yaw;
  if (PLC.pos && !PLC.fixed) PLC.yaw = yaw;
  const c = Math.cos(yaw), s = Math.sin(yaw), W = (p) => plW2S(pos[0] + p[0] * c - p[1] * s, pos[1] + p[0] * s + p[1] * c);
  g.save();
  g.lineWidth = 2; g.strokeStyle = PLC.fixed ? "#22b35a" : D("#7cc0f8", "#2563eb"); g.fillStyle = PLC.fixed ? "rgba(34,179,90,.18)" : "rgba(63,160,240,.15)";
  for (const poly of PLC.fp[t.asset] || []) {
    if (poly.length < 2) continue;
    g.beginPath(); poly.forEach((p, i) => { const q = W(p); i ? g.lineTo(q[0], q[1]) : g.moveTo(q[0], q[1]); }); g.closePath(); g.fill(); g.stroke();
  }
  const o = plW2S(pos[0], pos[1]), len = Math.max(0.5, ...(PLC.fp[t.asset] || []).flat().map((p) => Math.hypot(p[0], p[1]))) * 0.9, e = W([len, 0]);
  g.beginPath(); g.moveTo(o[0], o[1]); g.lineTo(e[0], e[1]); g.stroke();
  const ang = Math.atan2(e[1] - o[1], e[0] - o[0]);
  g.beginPath(); g.moveTo(e[0], e[1]); g.lineTo(e[0] - 10 * Math.cos(ang - 0.4), e[1] - 10 * Math.sin(ang - 0.4)); g.lineTo(e[0] - 10 * Math.cos(ang + 0.4), e[1] - 10 * Math.sin(ang + 0.4)); g.closePath(); g.fillStyle = g.strokeStyle; g.fill();
  plText(g, `${(((yaw * 180 / Math.PI) % 360 + 360) % 360).toFixed(0)}°  ${pos[0].toFixed(2)}, ${pos[1].toFixed(2)}`, o[0] + 10, o[1] - 10, g.strokeStyle, 12, "left");
  g.restore();
}

// ---------- the browser's tools: the sketches' ----------
function ctHint() {
  const n = CT.points.length, m = CT.mode, sel = CT.sel.size;
  const H = { line: ["line: its first point", "line: the next point · U undo · C close · Enter or Esc: done"],
    rect: [`rectangle turned ${CT.angle}°: a corner`, "rectangle: the opposite corner (or @width,height)"],
    rect3: ["rectangle by 3 points: a corner", "its first side's end (direction and length)", "its width: a point, or type it"],
    circle: ["circle: its centre", "circle: a point on it, or type the radius"],
    arc: ["arc: its centre", "arc: its start (or type the radius)", "arc: its end (the shorter way)"],
    trim: ["trim: click the piece to cut away (at its crossings)"], extend: ["extend: click near the end of a line"],
    erase: [sel ? `erase: ${sel} chosen · click more, or drag a window · Enter or Delete: erase them · Esc: none` : "erase: click lines and arcs, or drag a window (left to right: inside; right to left: crossing)"],
    point: ["measure: click a point", "measure: the next point (the path adds up) · Esc: start again"],
    angle: ["angle: the first point", "angle: the vertex", "angle: the last point"],
    length: [sel ? `length: ${sel} chosen · click more to add, again to drop · Esc: none` : "length: click lines and arcs, their lengths add up"] }[m];
  return H[Math.min(n, H.length - 1)];
}
function ctStart(mode) {
  if (S.tab === "layout" && serverTool()) act("layout_stop");
  CT = { mode, points: [], start: null, chain: [], angle: +(($("#ly-rect-angle") || {}).value || 0) || 0, sel: new Map(), note: "" };
  renderLayoutTool(); planDraw();
}
function ctStop() { CT = null; PL.box = null; renderLayoutTool(); planDraw(); }
function ctPoint(hit) {   // a point for the browser's tool
  const m = CT.mode, q = hit.point, pts = CT.points;
  const sk = skActive();
  if (m === "point") {
    const prev = pts[pts.length - 1], seg = prev ? Math.hypot(q[0] - prev[0], q[1] - prev[1]) : 0;
    CT.total = (CT.total || 0) + seg;
    CT.note = `${q[0].toFixed(4)}, ${q[1].toFixed(4)} m (${hit.snap})` + (prev ? ` · segment ${seg.toFixed(4)} m < ${(((Math.atan2(q[1] - prev[1], q[0] - prev[0]) * 180 / Math.PI) % 360 + 360) % 360).toFixed(2)}° · path ${CT.total.toFixed(4)} m` : "");
    CT.points = [q];
    if (prev) CT.result = { value: `${CT.total.toFixed(3)} m`, label: `path length (last segment ${seg.toFixed(3)} m)` };
  } else if (m === "angle") {
    pts.push(q);
    if (pts.length === 3) {
      const [a, b, c] = pts, u = [a[0] - b[0], a[1] - b[1]], v = [c[0] - b[0], c[1] - b[1]];
      const ang = Math.abs(Math.atan2(u[0] * v[1] - u[1] * v[0], u[0] * v[0] + u[1] * v[1])) * 180 / Math.PI;
      CT.note = `angle ${ang.toFixed(3)}° (${(360 - ang).toFixed(3)}° the other way) · arms ${Math.hypot(...u).toFixed(4)} m and ${Math.hypot(...v).toFixed(4)} m`;
      CT.result = { value: `${ang.toFixed(2)}°`, label: `angle (${(360 - ang).toFixed(2)}° the other way)` };
      CT.points = [];
    }
  } else if (m === "length") {
    const h2 = plPick(hit.raw);
    if (h2) { const key = `${h2.sketch}:${h2.kind}:${h2.index}`; CT.sel.has(key) ? CT.sel.delete(key) : CT.sel.set(key, h2); }
    let tot = 0;
    for (const it of CT.sel.values()) {
      const x = SK.list[it.sketch], e = x && (it.kind === "line" ? x.lines[it.index] : x.arcs[it.index]);
      if (!e) continue;
      tot += it.kind === "line" ? Math.hypot(e[2] - e[0], e[3] - e[1]) : e[2] * (CAD.isCircle(e) ? 2 * Math.PI : (((e[4] - e[3]) % 360 + 360) % 360) * Math.PI / 180);
    }
    CT.note = CT.sel.size ? `${CT.sel.size} chosen · total length ${tot.toFixed(4)} m` : "nothing chosen";
    CT.result = CT.sel.size ? { value: `${tot.toFixed(3)} m`, label: `total length of ${CT.sel.size} chosen` } : null;
  } else if (m === "line") {
    if (!CT.start) CT.start = q;
    if (pts.length) {
      const a = pts[pts.length - 1];
      if (Math.hypot(q[0] - a[0], q[1] - a[1]) > 1e-4) skCommit(() => { sk.lines.push([a[0], a[1], q[0], q[1]]); CT.chain.push(sk.lines.length - 1); });
    }
    CT.points = [q];
  } else if ((m === "rect" && pts.length === 1) || (m === "rect3" && pts.length === 2)) {
    const c = CAD.rectCorners(m, [...pts, q], CT.angle);
    if (c) skCommit(() => { for (let i = 0; i < 4; i++) sk.lines.push([...c[i], ...c[(i + 1) % 4]]); });
    CT.points = [];
  } else if (m === "circle" && pts.length === 1) {
    const r = Math.hypot(q[0] - pts[0][0], q[1] - pts[0][1]);
    if (r > 1e-3) skCommit(() => sk.arcs.push([pts[0][0], pts[0][1], r, 0, 0]));
    CT.points = [];
  } else if (m === "arc" && pts.length === 2) {
    const [c, a] = pts, r = Math.hypot(a[0] - c[0], a[1] - c[1]), a0 = Math.atan2(a[1] - c[1], a[0] - c[0]) * 180 / Math.PI;
    const sweep = ((Math.atan2(q[1] - c[1], q[0] - c[0]) * 180 / Math.PI - a0 + 180) % 360 + 360) % 360 - 180;
    if (r > 1e-3 && Math.abs(sweep) > 0.5) {
      const [s0, s1] = sweep > 0 ? [a0, a0 + sweep] : [a0 + sweep, a0];
      skCommit(() => sk.arcs.push([c[0], c[1], r, ((s0 % 360) + 360) % 360, ((s1 % 360) + 360) % 360]));
    }
    CT.points = [];
  } else if (m === "trim" || m === "extend") {
    const hit2 = plPick(hit.raw);
    if (!hit2) { CT.note = "nothing there"; renderLayoutTool(); return; }
    const x = SK.list[hit2.sketch], res = CAD[m](x.lines, x.arcs, hit.raw, PL.pickPx / PL.k);
    if (JSON.stringify(res.lines) !== JSON.stringify(x.lines) || JSON.stringify(res.arcs) !== JSON.stringify(x.arcs)) skCommit(() => { x.lines = res.lines; x.arcs = res.arcs; }, res.note);
    else { CT.note = res.note; renderLayoutTool(); }
  } else if (m === "erase") {
    const h2 = plPick(hit.raw);
    if (h2) { const key = `${h2.sketch}:${h2.kind}:${h2.index}`; CT.sel.has(key) ? CT.sel.delete(key) : CT.sel.set(key, h2); }
    renderLayoutTool();
  } else pts.push(q);
  renderLayoutTool(); planDraw();
}
function plPick(p) {   // the visible sketches' line or arc nearest p (within the pick radius): {sketch, kind, index}
  let best = null;
  SK.list.forEach((x, k) => {
    if (x.visible === false) return;
    const n = CAD.nearest(x.lines, x.arcs, p, PL.pickPx / PL.k);
    if (n && (!best || n.d < best.d)) best = { sketch: k, kind: n.kind, index: n.index, d: n.d };
  });
  return best;
}
async function ctEraseChosen() {
  if (!CT || !CT.sel.size) return;
  const n = CT.sel.size;
  if (!(await confirmErase(n))) return;
  const by = new Map();
  for (const it of CT.sel.values()) { const k = `${it.sketch}:${it.kind}`; (by.get(k) || by.set(k, new Set()).get(k)).add(it.index); }
  skCommit(() => { for (const [key, idx] of by) { const [k, kind] = key.split(":"), x = SK.list[+k], a = kind === "line" ? "lines" : "arcs"; x[a] = x[a].filter((_, i) => !idx.has(i)); } }, `erased ${n}`);
  CT.sel = new Map(); renderLayoutTool(); planDraw();
}
function confirmErase(n) {   // a small dialog: Enter yes, Esc no
  return new Promise((resolve) => {
    const done = (v) => { back.remove(); document.removeEventListener("keydown", key, true); resolve(v); };
    const key = (ev) => { if (ev.key === "Escape") { ev.preventDefault(); ev.stopPropagation(); done(false); } else if (ev.key === "Enter") { ev.preventDefault(); ev.stopPropagation(); done(true); } };
    const back = h("div", { class: "modal-back", onclick: (ev) => { if (ev.target === back) done(false); } },
      h("div", { class: "modal" }, h("div", { class: "modal-title" }, `Erase ${n} ${n === 1 ? "piece" : "pieces"}?`),
        h("div", { class: "modal-text" }, "The chosen lines and arcs (red) go; Ctrl+Z brings them back."),
        h("div", { class: "modal-actions" }, h("button", { class: "btn small", onclick: () => done(false) }, "Cancel"),
          h("button", { class: "btn small danger-solid", onclick: () => done(true) }, "Erase"))));
    document.body.append(back);
    setTimeout(() => {   // after the key that opened it (its Enter is not the answer)
      document.addEventListener("keydown", key, true);
      back.querySelector(".modal-actions button:last-child").focus();
    }, 0);
  });
}
function ctInput(text) {   // the command line for the browser's tools
  const t = text.replace(/\s/g, ""), pts = CT.points, last = pts[pts.length - 1];
  let q = null;
  const num = (v) => { const x = Number(v); if (!Number.isFinite(x)) throw new Error(); return x; };
  try {
    if (t.startsWith("a") && CT.mode === "rect") { CT.angle = num(t.slice(1)); $("#ly-rect-angle").value = CT.angle; renderLayoutTool(); planDraw(); return true; }
    if (t.includes("<")) { if (!last) throw new Error("needs"); const [L, a] = t.split("<").map(num); q = [last[0] + L * Math.cos(a * Math.PI / 180), last[1] + L * Math.sin(a * Math.PI / 180)]; }
    else if (t.startsWith("@")) { if (!last) throw new Error("needs"); const [dx, dy] = t.slice(1).split(",").map(num); q = [last[0] + dx, last[1] + dy]; }
    else if (t.includes(",")) q = t.split(",").map(num).slice(0, 2);
    else {
      const v = num(t);
      if (!last) throw new Error("needs");
      if (pts.length === 1 && (CT.mode === "circle" || CT.mode === "arc")) q = [last[0] + v, last[1]];
      else if (CT.mode === "rect3" && pts.length === 2) { const ex = last[0] - pts[0][0], ey = last[1] - pts[0][1], L = Math.hypot(ex, ey) || 1; q = [last[0] - v * ey / L, last[1] + v * ex / L]; }
      else { const to = PL.hit ? PL.hit.point : [last[0] + 1, last[1]], dx = to[0] - last[0], dy = to[1] - last[1], L = Math.hypot(dx, dy) || 1; q = [last[0] + v * dx / L, last[1] + v * dy / L]; }
    }
  } catch (e) { toast("error", String(e.message).includes("needs") ? `'${text}': needs a point first` : `'${text}': x,y · @dx,dy · length<angle · a length${CT.mode === "rect" ? " · a<angle> (the rectangle's turn)" : ""}`); return false; }
  ctPoint({ point: q, snap: "typed", raw: q });
  return true;
}
// the keys' actions, for both kinds of tools (layout.js calls them)
function toolEsc() {
  if (plcActive() && PLC.pos) { PLC.fixed ? (PLC.fixed = false) : (PLC.pos = null); renderLayoutTool(); planDraw(); return; }
  if (CT) {
    if ((CT.mode === "erase" || CT.mode === "length") && CT.sel.size) { CT.sel = new Map(); CT.note = ""; CT.result = null; renderLayoutTool(); planDraw(); return; }
    if (CT.points.length) { CT.points = []; CT.chain = []; CT.start = null; CT.total = 0; CT.result = null; CT.note = "cancelled"; renderLayoutTool(); planDraw(); return; }
    ctStop(); return;
  }
  if (serverTool()) act("layout_cancel");
}
function toolEnter() {
  if (plcActive() && PLC.fixed) { plcConfirm(); return; }
  if (CT) {
    if (CT.mode === "erase") { ctEraseChosen(); return; }
    if (CT.points.length || CT.chain.length) { CT.points = []; CT.chain = []; CT.start = null; renderLayoutTool(); planDraw(); return; }
    ctStop(); return;
  }
  if (serverTool() && serverTool().mode === "robot") { lyRobotAdd(); return; }
  if (serverTool()) act("layout_finish"); else lyRepeat();
}
function toolUndoPoint() {
  if (CT) {
    if (CT.mode === "line" && CT.chain.length) {
      const k = CT.chain.pop(), sk = skActive(), seg = sk.lines[k];
      skCommit(() => sk.lines.splice(k, 1));
      CT.points = [[seg[0], seg[1]]]; if (!CT.chain.length) CT.start = CT.points[0];
    } else if (CT.points.length) CT.points.pop();
    renderLayoutTool(); planDraw(); return;
  }
  if (serverTool()) act("layout_undo_point");
}
function toolClose() {
  if (CT && CT.mode === "line" && CT.chain.length >= 2 && CT.start) { ctPoint({ point: CT.start, snap: "first point", raw: CT.start }); CT.points = []; CT.chain = []; CT.start = null; renderLayoutTool(); planDraw(); return; }
  if (serverTool()) act("layout_close");
}
function toolInput(text) { if (CT) return ctInput(text); act("layout_input", { text, toward: plCursor() }); return true; }

// ---------- the tool's preview (what the next click makes) ----------
const PL_LINEAR = new Set(["belt", "roller", "diverter", "wheel_sorter"]), PL_CURVED = new Set(["curved_belt", "curved_roller"]);
function plPreview(q) {
  const t = curTool(), out = { segs: [], guides: [], labels: [] };
  if (!t || !t.points || !t.points.length) return out;
  const a = t.points[t.points.length - 1], mode = t.mode, kind = t.kind;
  const lineLike = mode === "line" || (mode === "place" && PL_LINEAR.has(kind)) || mode === "point" || mode === "angle" || (mode === "rect3" && t.points.length === 1);
  const curveLike = mode === "circle" || mode === "arc" || (mode === "place" && PL_CURVED.has(kind));
  const f3 = (v) => v.toFixed(3);
  if (lineLike) {
    const vx = q[0] - a[0], vy = q[1] - a[1], L = Math.hypot(vx, vy);
    if (L > 1e-9) {
      (mode === "point" || mode === "angle" ? out.guides : out.segs).push([...a, ...q]);
      if (mode === "angle" && t.points.length === 2) {
        const b = t.points[1], p0 = t.points[0], u = [p0[0] - b[0], p0[1] - b[1]], w = [q[0] - b[0], q[1] - b[1]];
        out.labels.push([`${(Math.abs(Math.atan2(u[0] * w[1] - u[1] * w[0], u[0] * w[0] + u[1] * w[1])) * 180 / Math.PI).toFixed(1)}°`, [b[0] + (u[0] + w[0]) * 0.25, b[1] + (u[1] + w[1]) * 0.25], 0]);
      }
      out.labels.push([`${f3(L)} m < ${(((Math.atan2(vy, vx) * 180 / Math.PI) % 360 + 360) % 360).toFixed(1)}°`, [(a[0] + q[0]) / 2, (a[1] + q[1]) / 2], Math.atan2(vy, vx)]);
    }
  } else if (mode === "rect" || mode === "rect3") {
    const c = CAD.rectCorners(mode, [...t.points, q], CT ? CT.angle : 0);
    if (c) {
      for (let i = 0; i < 4; i++) out.segs.push([...c[i], ...c[(i + 1) % 4]]);
      const side = (i) => [Math.hypot(c[i + 1][0] - c[i][0], c[i + 1][1] - c[i][1]), [(c[i][0] + c[i + 1][0]) / 2, (c[i][1] + c[i + 1][1]) / 2], Math.atan2(c[i + 1][1] - c[i][1], c[i + 1][0] - c[i][0])];
      for (const i of [0, 1]) { const [L, at, an] = side(i); out.labels.push([`${f3(L)} m`, at, an]); }
    }
  } else if (curveLike && t.points.length === 1) {
    const r = Math.hypot(q[0] - a[0], q[1] - a[1]);
    if (r > 1e-9) {
      out.guides.push([...a, ...q]);
      out.labels.push([`R ${f3(r)} m`, [(a[0] + q[0]) / 2, (a[1] + q[1]) / 2], Math.atan2(q[1] - a[1], q[0] - a[0])]);
      const P = CAD.arcPolyline([a[0], a[1], r, 0, 0], 5);
      for (let i = 0; i + 1 < P.length; i++) (mode === "circle" ? out.segs : out.guides).push([...P[i], ...P[i + 1]]);
    }
  } else if (curveLike && t.points.length === 2) {
    const [c, b] = t.points, r = Math.hypot(b[0] - c[0], b[1] - c[1]), a0 = Math.atan2(b[1] - c[1], b[0] - c[0]) * 180 / Math.PI;
    const sweep = ((Math.atan2(q[1] - c[1], q[0] - c[0]) * 180 / Math.PI - a0 + 180) % 360 + 360) % 360 - 180, dq = Math.hypot(q[0] - c[0], q[1] - c[1]) || 1;
    out.guides.push([...c, ...b], [...c, c[0] + r * (q[0] - c[0]) / dq, c[1] + r * (q[1] - c[1]) / dq]);
    if (Math.abs(sweep) > 0.5) {
      const lo = sweep > 0 ? a0 : a0 + sweep, P = CAD.arcPolyline([c[0], c[1], r, lo, lo + Math.abs(sweep)], 3);
      for (let i = 0; i + 1 < P.length; i++) out.segs.push([...P[i], ...P[i + 1]]);
      const mid = (a0 + sweep / 2) * Math.PI / 180;
      out.labels.push([`R ${f3(r)} m · ${sweep >= 0 ? "+" : ""}${sweep.toFixed(1)}°`, [c[0] + r * Math.cos(mid), c[1] + r * Math.sin(mid)], 0]);
    }
  }
  return out;
}

// ---------- drawing ----------
function planDraw() { if (!PL.raf) PL.raf = requestAnimationFrame(() => { PL.raf = 0; planPaint(); }); }
function planPaint() {
  planResize();
  const c = plCanvas();
  if (!c || $("#plan").classList.contains("hidden")) return;
  const g = c.getContext("2d"), dpr = window.devicePixelRatio || 1;
  // the grid, the drawings, the equipment, the robots: drawn once per view (a bitmap); the pointer redraws the rest
  const sel = st() && st().selection, selId = sel ? `${sel.kind}:${sel.name}` : "", held = PL.drag && PL.drag.moving ? `${PL.drag.kind}:${PL.drag.name}` : "";
  plObjects();
  const key = [PL.cx, PL.cy, PL.k, PL.W, PL.H, dpr, PL.versions.drawings, PL.versions.assets, PL.objV, skZ(), selId, held, D(1, 0), plRobots().map((r) => r.name + r.pos.join()).join()].join("|");
  if (!PL.bg || PL.bgKey !== key) {
    PL.bg = PL.bg || document.createElement("canvas");
    if (PL.bg.width !== c.width || PL.bg.height !== c.height) { PL.bg.width = c.width; PL.bg.height = c.height; }
    const b = PL.bg.getContext("2d");
    b.setTransform(dpr, 0, 0, dpr, 0, 0);
    planPaintStatic(b, selId, held);
    PL.bgKey = key;
  }
  g.setTransform(1, 0, 0, 1, 0, 0); g.drawImage(PL.bg, 0, 0);
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  SK.list.forEach((x, k) => { if (x.visible !== false) plSketch(g, x, k); });
  plToolLayer(g);
}
function planPaintStatic(g, selId, held) {
  g.fillStyle = D("#14171b", "#fbfbfc"); g.fillRect(0, 0, PL.W, PL.H);
  plGrid(g);
  for (const d of PL.parts.drawings || []) {
    const by = new Map();
    const [vx0, vy1] = plS2W(0, 0), [vx1, vy0] = plS2W(PL.W, PL.H), tiny = 0.5 / PL.k;
    d.segments.forEach((s, i) => {
      if (Math.max(s[0], s[2]) < vx0 || Math.min(s[0], s[2]) > vx1 || Math.max(s[1], s[3]) < vy0 || Math.min(s[1], s[3]) > vy1) return;
      if (Math.abs(s[2] - s[0]) < tiny && Math.abs(s[3] - s[1]) < tiny) return;
      const col = d.colors[d.layer[i]] || [90, 90, 90]; const k = col[0] + col[1] + col[2] > 600 ? "90,90,90" : col.join(",");
      (by.get(k) || by.set(k, []).get(k)).push(s);
    });
    g.globalAlpha = sameZ(d.z) ? 1 : 0.3; g.lineWidth = 1;
    for (const [col, segs] of by) { g.strokeStyle = `rgb(${col})`; g.beginPath(); for (const s of segs) { const p = plW2S(s[0], s[1]), q = plW2S(s[2], s[3]); g.moveTo(p[0], p[1]); g.lineTo(q[0], q[1]); } g.stroke(); }
    g.globalAlpha = 1;
  }
  for (const o of plObjects()) {   // the big ones first: what stands on a bench is over it
    const chosen = selId === `object:${o.name}`, c = (o.color || [0.6, 0.6, 0.6]).map((v) => Math.round(v * 255)).join(",");
    g.globalAlpha = held === `object:${o.name}` ? 0.3 : 1;
    g.fillStyle = `rgba(${c},0.3)`; g.strokeStyle = chosen ? D("#3fa0f0", "#2563eb") : D("#8f9aa8", "#64748b"); g.lineWidth = chosen ? 2.5 : 1;
    g.beginPath(); o.outline.forEach((p, i) => { const s = plW2S(p[0], p[1]); i ? g.lineTo(s[0], s[1]) : g.moveTo(s[0], s[1]); }); g.closePath(); g.fill();
    if (chosen) { g.fillStyle = "rgba(63,160,240,0.15)"; g.fill(); }
    g.stroke();
    const xs = o.outline.map((p) => p[0]), ys = o.outline.map((p) => p[1]);
    if (chosen || (Math.max(...xs) - Math.min(...xs)) * PL.k > 7 * o.name.length + 12) { const s = plW2S(Math.min(...xs), Math.min(...ys)); plText(g, o.name, s[0] + 5, s[1] - 6, chosen ? D("#7cc0f8", "#1d4ed8") : D("#9aa6b6", "#475569"), 11); }
    g.globalAlpha = 1;
  }
  for (const a of PL.parts.assets || []) {
    const chosen = selId === `asset:${a.name}`;
    g.globalAlpha = held === `asset:${a.name}` ? 0.3 : Math.abs((a.z || 0) - skZ()) < 0.5 ? 1 : 0.4;
    g.fillStyle = chosen ? D("rgba(63,160,240,0.22)", "rgba(37,99,235,0.18)") : D("rgba(160,174,192,0.07)", "rgba(100,116,139,0.10)"); g.strokeStyle = chosen ? D("#3fa0f0", "#2563eb") : D("#9fb0c4", "#64748b"); g.lineWidth = chosen ? 1.6 : 0.8;
    for (const o of a.outlines) { g.beginPath(); o.forEach((p, i) => { const s = plW2S(p[0], p[1]); i ? g.lineTo(s[0], s[1]) : g.moveTo(s[0], s[1]); }); g.closePath(); g.fill(); g.stroke(); }
    if (PL.k > 25 || chosen) { const s = plW2S(a.pos[0], a.pos[1]); plText(g, a.name + (a.z ? ` (z ${a.z.toFixed(2)})` : ""), s[0] + 4, s[1] - 4, chosen ? D("#7cc0f8", "#1d4ed8") : D("#9aa6b6", "#475569"), 11); }
    g.globalAlpha = 1;
  }
  for (const r of plRobots()) {
    const chosen = selId === `robot:${r.name}`;
    if (held === `robot:${r.name}`) g.globalAlpha = 0.35;   // where it was, while it is moved
    const s = plW2S(r.pos[0], r.pos[1]), rad = Math.max(4, 0.25 * PL.k);
    g.fillStyle = chosen ? D("rgba(63,160,240,0.3)", "rgba(37,99,235,0.22)") : "rgba(124,58,237,0.15)"; g.strokeStyle = chosen ? D("#3fa0f0", "#2563eb") : D("#a78bfa", "#7c3aed"); g.lineWidth = chosen ? 2.5 : 1.5;
    g.beginPath(); g.arc(s[0], s[1], rad, 0, 2 * Math.PI); g.fill(); g.stroke(); plCentre(g, s);
    plText(g, r.name, s[0] + rad + 3, s[1] + 4, chosen ? D("#7cc0f8", "#1d4ed8") : D("#c4a5ff", "#6d28d9"), 12);
    g.globalAlpha = 1;
  }
}
function plGrid(g) {
  const minor = plMinor(), major = minor * (String(minor).startsWith("5") ? 2 : 5);
  const [x0, y1] = plS2W(0, 0), [x1, y0] = plS2W(PL.W, PL.H);
  const lines = (step, color) => {
    g.strokeStyle = color; g.lineWidth = 1; g.beginPath();
    for (let x = Math.ceil(x0 / step) * step; x <= x1; x += step) { const s = plW2S(x, 0)[0]; g.moveTo(s, 0); g.lineTo(s, PL.H); }
    for (let y = Math.ceil(y0 / step) * step; y <= y1; y += step) { const s = plW2S(0, y)[1]; g.moveTo(0, s); g.lineTo(PL.W, s); }
    g.stroke();
  };
  lines(minor, D("#1d2127", "#eef0f3")); lines(major, D("#2a3038", "#dde1e7"));
  const o = plW2S(0, 0);
  g.lineWidth = 1.5;
  g.strokeStyle = "rgba(220,38,38,0.55)"; g.beginPath(); g.moveTo(o[0], o[1]); g.lineTo(o[0] + 40, o[1]); g.stroke();
  g.strokeStyle = "rgba(22,163,74,0.55)"; g.beginPath(); g.moveTo(o[0], o[1]); g.lineTo(o[0], o[1] - 40); g.stroke();
}
function plSketch(g, x, k) {
  const active = k === SK.active;
  g.globalAlpha = active ? 1 : sameZ(x.z) ? 0.6 : 0.3;
  const sel = CT && (CT.mode === "erase" || CT.mode === "length") ? CT.sel : null, hov = PL.hover;
  const strokeOf = (kind, i) => (sel && sel.has(`${k}:${kind}:${i}`) ? [CT.mode === "length" ? "#2563eb" : "#dc2626", 3] : hov && hov.sketch === k && hov.kind === kind && hov.index === i ? ["#2563eb", 3.5] : [active ? D("#ffffff", "#ea580c") : D("#b8a56a", "#a16207"), 2]);
  const path = (kind, i, e) => {
    const [col, w] = strokeOf(kind, i);
    g.strokeStyle = col; g.lineWidth = w; g.beginPath();
    if (kind === "line") { const p = plW2S(e[0], e[1]), q = plW2S(e[2], e[3]); g.moveTo(p[0], p[1]); g.lineTo(q[0], q[1]); }
    else CAD.arcPolyline(e, 3).map((p) => plW2S(p[0], p[1])).forEach((p, j) => (j ? g.lineTo(p[0], p[1]) : g.moveTo(p[0], p[1])));
    g.stroke();
  };
  x.lines.forEach((e, i) => path("line", i, e));
  x.arcs.forEach((e, i) => path("arc", i, e));
  if (active) {   // the grips
    g.strokeStyle = "#7c2d12"; g.lineWidth = 1;
    const sq = (px, py) => { const s = plW2S(px, py); g.strokeRect(s[0] - 3, s[1] - 3, 6, 6); };
    for (const [x0, y0, x1, y1] of x.lines) { sq(x0, y0); sq(x1, y1); }
    for (const a of x.arcs) {
      const s = plW2S(a[0], a[1]);
      g.beginPath(); g.moveTo(s[0] - 4, s[1]); g.lineTo(s[0] + 4, s[1]); g.moveTo(s[0], s[1] - 4); g.lineTo(s[0], s[1] + 4); g.stroke();
      if (!CAD.isCircle(a)) { const P = CAD.arcPolyline(a, 90); sq(...P[0]); sq(...P[P.length - 1]); }
    }
  }
  g.globalAlpha = 1;
}
function plToolLayer(g) {
  const t = curTool(), hit = PL.hit;
  if (t && t.points) {
    g.strokeStyle = "#2563eb"; g.lineWidth = 1.5;
    for (const p of t.points) { const s = plW2S(p[0], p[1]); g.strokeRect(s[0] - 4, s[1] - 4, 8, 8); }
  }
  if (t && t.mode === "robot" && (t.points.length || hit)) plRobotGhost(g, t.points.length ? t.points[0] : hit.point, !!t.points.length);
  if (PL.drag && PL.drag.moving) { plThingGhost(g, PL.drag); if (hit) plMark(g, hit); }
  if (PL.box) {   // the erase window: left to right inside (solid blue), right to left crossing (dashed green)
    const [a, b] = PL.box, cross = b[0] < a[0];
    g.save(); g.fillStyle = cross ? "rgba(22,163,74,0.08)" : "rgba(37,99,235,0.08)"; g.strokeStyle = cross ? "#16a34a" : "#2563eb";
    if (cross) g.setLineDash([5, 4]);
    g.fillRect(Math.min(a[0], b[0]), Math.min(a[1], b[1]), Math.abs(b[0] - a[0]), Math.abs(b[1] - a[1]));
    g.strokeRect(Math.min(a[0], b[0]), Math.min(a[1], b[1]), Math.abs(b[0] - a[0]), Math.abs(b[1] - a[1])); g.restore();
  }
  if (t && hit && !["erase", "trim", "extend"].includes(t.mode)) {
    if (hit.track) {
      g.save(); g.setLineDash([4, 4]); g.strokeStyle = "#d97706"; g.lineWidth = 1; g.beginPath();
      for (const [a, b] of hit.track) {
        const p = plW2S(a[0], a[1]), q = plW2S(b[0], b[1]), dx = q[0] - p[0], dy = q[1] - p[1], n = Math.hypot(dx, dy) || 1;
        g.moveTo(p[0], p[1]); g.lineTo(q[0] + dx / n * 60, q[1] + dy / n * 60);
      }
      g.stroke(); g.restore();
    }
    plcGhost(g, hit);
    const pv = plPreview(hit.point);
    const strokeSegs = (segs, color, w, dash) => {
      if (!segs.length) return;
      g.save(); if (dash) g.setLineDash(dash); g.strokeStyle = color; g.lineWidth = w; g.beginPath();
      for (const s of segs) { const p = plW2S(s[0], s[1]), q = plW2S(s[2], s[3]); g.moveTo(p[0], p[1]); g.lineTo(q[0], q[1]); }
      g.stroke(); g.restore();
    };
    strokeSegs(pv.guides, "#64748b", 1, [6, 4]);
    strokeSegs(pv.segs, D("#7cc0f8", "#2563eb"), 2);
    for (const [text, at, ang] of pv.labels) {
      const s = plW2S(at[0], at[1]);
      let a = -(ang || 0); if (a > Math.PI / 2) a -= Math.PI; if (a < -Math.PI / 2) a += Math.PI;
      g.save(); g.translate(s[0], s[1]); g.rotate(a); plText(g, text, 0, -6, D("#7cc0f8", "#1d4ed8"), 12, "center"); g.restore();
    }
    plMark(g, hit);
  }
  if (PL.mouse) {
    const picking = t && ["erase", "trim", "extend"].includes(t.mode);
    const [mx, my] = hit && t && !picking ? plW2S(hit.point[0], hit.point[1]) : PL.mouse;
    g.strokeStyle = t ? D("rgba(230,235,245,0.5)", "rgba(15,23,42,0.45)") : D("rgba(230,235,245,0.28)", "rgba(15,23,42,0.25)"); g.lineWidth = 1; g.beginPath();
    g.moveTo(0, my + 0.5); g.lineTo(PL.W, my + 0.5); g.moveTo(mx + 0.5, 0); g.lineTo(mx + 0.5, PL.H); g.stroke();
    if (!t || picking) g.strokeRect(PL.mouse[0] - 5, PL.mouse[1] - 5, 10, 10);   // the pickbox
  }
}
function plMark(g, hit) {
  const [x, y] = plW2S(hit.point[0], hit.point[1]), r = 7, k = ["block", "first point"].includes(hit.snap) ? "endpoint" : hit.snap;
  g.strokeStyle = "#16a34a"; g.lineWidth = 2; g.beginPath();
  if (k === "endpoint") g.rect(x - r, y - r, 2 * r, 2 * r);
  else if (k === "midpoint") { g.moveTo(x - r, y + 0.7 * r); g.lineTo(x + r, y + 0.7 * r); g.lineTo(x, y - r); g.closePath(); }
  else if (k === "center") g.arc(x, y, r, 0, 2 * Math.PI);
  else if (k === "intersection") { g.moveTo(x - r, y - r); g.lineTo(x + r, y + r); g.moveTo(x - r, y + r); g.lineTo(x + r, y - r); }
  else if (k === "on a line") { g.moveTo(x - r, y - r); g.lineTo(x + r, y - r); g.lineTo(x - r, y + r); g.lineTo(x + r, y + r); g.closePath(); }
  else if (k === "grid point") { g.moveTo(x - r, y); g.lineTo(x + r, y); g.moveTo(x, y - r); g.lineTo(x, y + r); }
  else { g.strokeStyle = "#94a3b8"; g.lineWidth = 1; g.moveTo(x - 4, y); g.lineTo(x + 4, y); g.moveTo(x, y - 4); g.lineTo(x, y + 4); }
  g.stroke();
}
function plText(g, text, x, y, color, size = 11, align = "left") {
  g.font = `${size}px ui-sans-serif, system-ui, sans-serif`; g.textAlign = align; g.textBaseline = "alphabetic";
  g.lineWidth = 3; g.strokeStyle = D("rgba(20,23,27,0.9)", "rgba(255,255,255,0.9)"); g.strokeText(text, x, y);
  g.fillStyle = color; g.fillText(text, x, y);
}
function plDyn(sx, sy) {
  const box = $("#ly-dyn"), t = curTool(), hit = PL.hit;
  if (!PL.mouse || !t) { box.classList.add("hidden"); return; }
  const p = hit ? hit.point : plS2W(sx, sy), picking = ["erase", "trim", "extend"].includes(t.mode);
  const dims = hit && !picking ? plPreview(hit.point).labels.map((l) => l[0]) : [];
  box.replaceChildren(h("div", { class: "mono" }, `${p[0].toFixed(3)}, ${p[1].toFixed(3)}`),
    hit && !picking ? h("div", { class: "ly-dyn-snap" }, hit.snap) : null, ...dims.map((d) => h("div", { class: "mono ly-dyn-dim" }, d)));
  box.style.left = `${sx + 20}px`; box.style.top = `${sy + 20}px`;
  box.classList.remove("hidden");
}

// ---------- the sketch manager (the Layout tab's Sketches card) ----------
function renderSketches() {
  const box = $("#ly-sketches");
  if (!box) return;
  const st_ = SK.syncing ? ["syncing…", "mid"] : SK.dirty ? ["not sent yet", "mid"] : ["saved to the project", "good"];
  $("#ly-sk-sync").textContent = st_[0]; $("#ly-sk-sync").className = "pill " + st_[1];
  const sig = JSON.stringify([SK.list.map((x) => [x.name, x.z, x.visible, x.lines.length, x.arcs.length]), SK.active, SK.open, SK.open !== null ? SK.list[SK.open] : null]);
  if (box.dataset.sig === sig) return;
  box.dataset.sig = sig;
  const edit = (k, f) => skCommit(() => f(SK.list[k]));
  box.replaceChildren(...SK.list.map((x, k) => {
    const row = h("div", { class: "sk-row" + (k === SK.active ? " active" : "") },
      h("input", { type: "radio", name: "sk-active", checked: k === SK.active, title: "draw into this one (its height: where placed equipment goes)", onchange: () => skCommit(() => { SK.active = k; }) }),
      h("input", { class: "text sk-name", type: "text", value: x.name, spellcheck: "false", onchange: (ev) => {
        const n = ev.target.value.trim();
        if (!n || SK.list.some((o, j) => j !== k && o.name === n)) { toast("error", "a name of its own"); ev.target.value = x.name; return; }
        edit(k, (o) => { o.name = n; });
      } }),
      h("span", { class: "hint" }, "z"), h("input", { class: "num tiny", type: "number", step: "0.1", value: x.z, title: "its height (m): a floor's, a mezzanine's", onchange: (ev) => edit(k, (o) => { o.z = +ev.target.value || 0; }) }),
      h("label", { class: "chk", title: "shown (and snapped to)" }, h("input", { type: "checkbox", checked: x.visible !== false, onchange: (ev) => edit(k, (o) => { o.visible = ev.target.checked; }) })),
      h("span", { class: "hint sk-count" }, `${x.lines.length} lines · ${x.arcs.length} arcs`),
      h("button", { class: "btn small ghost", title: "its lines and arcs, each editable", onclick: () => { SK.open = SK.open === k ? null : k; renderSketches(); } }, SK.open === k ? "▾" : "▸"),
      h("button", { class: "btn small ghost", title: "remove this sketch", disabled: SK.list.length <= 1, onclick: () => {
        if (!confirm(`Remove the sketch ${x.name} (${x.lines.length} lines, ${x.arcs.length} arcs)? Ctrl+Z brings it back.`)) return;
        skCommit(() => { SK.list.splice(k, 1); if (SK.active >= k) SK.active = Math.max(0, SK.active - 1); SK.open = null; });
      } }, "✕"));
    if (SK.open !== k) return row;
    const items = [...x.lines.map((e, i) => ["line", i, e]), ...x.arcs.map((e, i) => ["arc", i, e])];
    const cell = (kind, i, j, v) => h("input", { class: "num tiny", type: "number", step: "0.01", value: +v.toFixed(3), onchange: (ev) => edit(k, (o) => { o[kind === "line" ? "lines" : "arcs"][i][j] = +ev.target.value; }) });
    const table = h("div", { class: "sk-items" }, ...(items.length ? items.map(([kind, i, e]) => h("div", { class: "sk-item",
      onmouseenter: () => { PL.hover = { sketch: k, kind, index: i }; planDraw(); }, onmouseleave: () => { PL.hover = null; planDraw(); } },
      h("span", { class: "hint mono" }, kind === "line" ? `L${i + 1}` : `A${i + 1}`),
      ...e.map((v, j) => cell(kind, i, j, v)),
      h("button", { class: "btn small ghost", title: "remove it", onclick: () => edit(k, (o) => { o[kind === "line" ? "lines" : "arcs"].splice(i, 1); }) }, "✕")))
      : [h("div", { class: "hint" }, "empty")]),
    h("div", { class: "hint" }, "a line: x0 y0 x1 y1 · an arc: cx cy r a0° a1° (a circle: 0 0) · hover a row: it shows in the plan"));
    return h("div", {}, row, table);
  }));
}
function skNew() {
  const name = prompt("The new sketch's name", `level_${SK.list.length + 1}`);
  if (!name) return;
  const z = Number(prompt("Its height (m)", String(skZ())));
  skCommit(() => { SK.list.push({ name: SK.list.some((x) => x.name === name) ? `${name}_${SK.list.length + 1}` : name, z: Number.isFinite(z) ? z : 0, visible: true, lines: [], arcs: [] }); SK.active = SK.list.length - 1; });
}

// ---------- the pointer ----------
function plAssetAt(x, y) {
  const inside = (o) => { let c = false; for (let i = 0, j = o.length - 1; i < o.length; j = i++) { const [xi, yi] = o[i], [xj, yj] = o[j]; if ((yi > y) !== (yj > y) && x < (xj - xi) * (y - yi) / (yj - yi) + xi) c = !c; } return c; };
  const A = PL.parts.assets || [];
  for (let i = A.length - 1; i >= 0; i--) if (A[i].outlines.some(inside)) return A[i].name;
  return null;
}
function plObjectAt(x, y) {   // the box, cylinder or sphere under a point: the smallest one (a crate on the bench, not the bench)
  let best = null;
  for (const o of plObjects()) if (CAD.inside(o.outline, x, y) && (!best || o.area < best.area)) best = o;
  return best;
}
function plThingAt(sx, sy) {   // what a click takes: a robot (its circle, the nearest), a piece of equipment, an object: {kind, name, pos}
  let best = null;
  for (const r of plRobots()) {
    const s = plW2S(r.pos[0], r.pos[1]), d = Math.hypot(s[0] - sx, s[1] - sy);
    if (d <= Math.max(0.25 * PL.k, 10) && (!best || d < best.d)) best = { r, d };
  }
  if (best) return { kind: "robot", name: best.r.name, pos: best.r.pos };
  const [x, y] = plS2W(sx, sy), n = plAssetAt(x, y);
  if (n) { const a = (st().world.assets || []).find((v) => v.name === n); return a ? { kind: "asset", name: n, pos: a.pos } : null; }
  const o = plObjectAt(x, y);
  return o ? { kind: "object", name: o.name, pos: o.pos } : null;
}
function plOutlines(kind, name) {
  if (kind === "asset") { const a = (PL.parts.assets || []).find((v) => v.name === name); return a ? a.outlines : []; }
  const o = plObjects().find((v) => v.name === name);
  return o ? [o.outline] : [];
}
function plDragMove(sx, sy) {
  const d = PL.drag;
  if (!d.moving && Math.hypot(sx - d.down[0], sy - d.down[1]) < 4) return;   // a click, not a drag
  if (st().mode !== "edit") { if (!d.told) toast("info", "Play: things stay where they are. Choose Edit to move them."); d.told = true; return; }
  d.moving = true;
  const [wx, wy] = plS2W(sx, sy), [w0x, w0y] = plS2W(...d.down);
  PL.hit = plSnap([d.from[0] + wx - w0x, d.from[1] + wy - w0y]); d.at = PL.hit.point;
  $("#plan-xy").textContent = `${d.at[0].toFixed(3)}, ${d.at[1].toFixed(3)} m`;
  plCanvas().style.cursor = "grabbing"; planDraw();
}
function plDragEnd(keep) {   // let go: there it stands (keep false, Esc: back where it was)
  const d = PL.drag; PL.drag = null; PL.hit = null; plCanvas().style.cursor = "";
  if (d && keep && d.moving && (d.at[0] !== d.from[0] || d.at[1] !== d.from[1])) {
    const pos = [d.at[0], d.at[1], d.from[2]], w = st().world;
    const x = d.kind === "robot" ? robotCard(d.name) : (d.kind === "asset" ? w.assets : w.objects).find((v) => v.name === d.name);
    if (x) {   // shown there at once; the studio's answer follows
      if (d.kind === "robot") x.base_pos = pos; else x.pos = pos;
      if (d.kind === "object") PL.objOf = null;
      const a = d.kind === "asset" && (PL.parts.assets || []).find((v) => v.name === d.name);
      if (a) { a.outlines = a.outlines.map((o) => o.map((p) => [p[0] + pos[0] - d.from[0], p[1] + pos[1] - d.from[1]])); a.pos = [pos[0], pos[1]]; PL.bg = null; }
      act(...(d.kind === "robot" ? ["robot_base", { robot: d.name, pos }] : [d.kind === "asset" ? "asset_update" : "world_update", { name: d.name, fields: { pos } }]))
        .then((r) => { if (r.ok === false) { PL.versions.assets = null; loadState(); } else { SK.undo = []; SK.redo = []; } });   // Ctrl+Z: this step first
    }
  }
  planDraw();
}
function plThingGhost(g, d) {   // a thing in the hand: its outline where it goes
  if (d.kind === "robot") { plRobotGhost(g, d.at, false, d.name); return; }
  const dx = d.at[0] - d.from[0], dy = d.at[1] - d.from[1], s = plW2S(d.at[0], d.at[1]);
  g.save(); g.lineWidth = 2; g.strokeStyle = D("#7cc0f8", "#2563eb"); g.fillStyle = "rgba(63,160,240,.15)";
  for (const o of plOutlines(d.kind, d.name)) { g.beginPath(); o.forEach((p, i) => { const q = plW2S(p[0] + dx, p[1] + dy); i ? g.lineTo(q[0], q[1]) : g.moveTo(q[0], q[1]); }); g.closePath(); g.fill(); g.stroke(); }
  plCentre(g, s); plText(g, `${d.name}  ${d.at[0].toFixed(2)}, ${d.at[1].toFixed(2)}`, s[0] + 10, s[1] - 10, g.strokeStyle, 12); g.restore();
}
function plWindowSelect(a, b) {   // the erase window: inside (left to right) or crossing (right to left)
  const [x0, y1] = plS2W(Math.min(a[0], b[0]), Math.min(a[1], b[1])), [x1, y0] = plS2W(Math.max(a[0], b[0]), Math.max(a[1], b[1]));
  const cross = b[0] < a[0], inBox = (q) => q[0] >= x0 && q[0] <= x1 && q[1] >= y0 && q[1] <= y1;
  SK.list.forEach((x, k) => {
    if (x.visible === false) return;
    for (const [kind, list] of [["line", x.lines], ["arc", x.arcs]]) list.forEach((e, i) => {
      const P = kind === "line" ? [[e[0], e[1]], [e[2], e[3]]] : CAD.arcPolyline(e, 10);
      const hit = cross ? P.some(inBox) || (kind === "line" && [[x0, y0, x1, y0], [x1, y0, x1, y1], [x1, y1, x0, y1], [x0, y1, x0, y0]].some((s) => CAD.segSeg(e, s))) : P.every(inBox);
      if (hit) CT.sel.set(`${k}:${kind}:${i}`, { sketch: k, kind, index: i });
    });
  });
}
function wirePlan() {
  const c = plCanvas();
  const local = (e) => { const r = c.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top]; };
  c.addEventListener("pointermove", (e) => {
    const [sx, sy] = local(e);
    if (PL.pan) { PL.cx = PL.pan.cx - (sx - PL.pan.x) / PL.k; PL.cy = PL.pan.cy + (sy - PL.pan.y) / PL.k; planDraw(); return; }
    if (PL.drag) { PL.mouse = [sx, sy]; plDragMove(sx, sy); return; }
    if (PL.down && CT && CT.mode === "erase" && Math.hypot(sx - PL.down[0], sy - PL.down[1]) > 5) { PL.box = [PL.down, [sx, sy]]; planDraw(); return; }
    PL.mouse = [sx, sy];
    const t = curTool(), w = plS2W(sx, sy);
    PL.hit = t ? plSnap(w) : null;
    PL.hover = t && ["erase", "trim", "extend"].includes(t.mode) ? plPick(w) : PL.hover && PL.hover.fromTable ? PL.hover : null;
    if (!t) c.style.cursor = plThingAt(sx, sy) ? (st() && st().mode === "edit" ? "grab" : "pointer") : ""; else c.style.cursor = "";
    plDyn(sx, sy);
    const p = PL.hit ? PL.hit.point : w;
    $("#plan-xy").textContent = `${p[0].toFixed(3)}, ${p[1].toFixed(3)} m · z ${skZ()}`;
    planDraw();
  });
  c.addEventListener("pointerleave", () => { PL.mouse = null; PL.hit = null; $("#ly-dyn").classList.add("hidden"); planDraw(); });
  c.addEventListener("pointerdown", (e) => {
    c.focus();
    const [sx, sy] = local(e);
    if (PL.drag) return;
    if (e.button === 1 || e.button === 2) { c.setPointerCapture(e.pointerId); PL.pan = { x: sx, y: sy, cx: PL.cx, cy: PL.cy }; c.style.cursor = "grabbing"; e.preventDefault(); return; }
    if (e.button !== 0) return;
    if (CT && CT.mode === "erase") { PL.down = [sx, sy]; c.setPointerCapture(e.pointerId); return; }
    const hit = PL.hit || plSnap(plS2W(sx, sy));
    if (CT) ctPoint(hit);
    else if (plcActive()) plcPoint(hit);
    else if (serverTool()) act("layout_point", { x: hit.point[0], y: hit.point[1], snap: hit.snap, radius: PL.pickPx / PL.k });
    else {
      const x = plThingAt(sx, sy);
      if (x) { PL.drag = { ...x, from: [...x.pos], at: [...x.pos], down: [sx, sy], moving: false }; c.setPointerCapture(e.pointerId); }
      act("select", x ? { kind: x.kind, name: x.name } : {});
    }
  });
  c.addEventListener("pointercancel", () => { if (PL.drag) plDragEnd(false); });
  c.addEventListener("pointerup", (e) => {
    if (PL.drag && e.button === 0) { plDragEnd(true); return; }
    if (PL.pan) { PL.pan = null; c.style.cursor = ""; c.releasePointerCapture(e.pointerId); return; }
    if (PL.down && CT && CT.mode === "erase") {
      if (PL.box) plWindowSelect(PL.box[0], PL.box[1]);
      else { const [sx, sy] = local(e), w = plS2W(sx, sy); ctPoint({ point: w, snap: "pick", raw: w }); }
      PL.down = null; PL.box = null; renderLayoutTool(); planDraw();
    }
  });
  c.addEventListener("auxclick", (e) => { if (e.button === 1 && e.detail === 2) planFit(); });
  c.addEventListener("contextmenu", (e) => e.preventDefault());
  c.addEventListener("wheel", (e) => {
    e.preventDefault();
    const [sx, sy] = local(e), [wx, wy] = plS2W(sx, sy);
    PL.k = Math.min(Math.max(PL.k * Math.exp(-e.deltaY * 0.0015), 0.05), 20000);
    PL.cx = wx - (sx - PL.W / 2) / PL.k; PL.cy = wy + (sy - PL.H / 2) / PL.k;
    if (PL.mouse && curTool()) PL.hit = plSnap(plS2W(sx, sy));
    planDraw();
  }, { passive: false });
  window.addEventListener("keydown", (e) => { if (e.key === "Home" && S.tab === "layout") { e.preventDefault(); planFit(); } });
  window.addEventListener("resize", () => { if (!$("#plan").classList.contains("hidden")) { planResize(); planDraw(); } });
  window.addEventListener("beforeunload", (e) => { if (SK.dirty || SK.syncing) { skSync(); e.preventDefault(); e.returnValue = ""; } });
  $("#plan-2d").addEventListener("click", () => { PL.on = true; planShow(); });
  $("#plan-3d").addEventListener("click", () => { PL.on = false; planShow(); });
  $("#plan-fit").addEventListener("click", planFit);
  $("#ly-sk-new").addEventListener("click", skNew);
}

wirePlan();
