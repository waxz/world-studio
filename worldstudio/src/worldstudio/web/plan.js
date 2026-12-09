// World Studio: the plan editor (the Layout tab's 2D view, over the 3D view). The floor plan drawn top-down on a
// canvas, the way CAD draws a drawing: the grid, the drawings (DXF, their layers' colours), the equipment's outlines,
// the robots, the sketch with its grips; and, as the pointer moves, all in the browser: the crosshair and the pickbox,
// the snap (CAD's marks: □ endpoint, △ midpoint, ○ centre, ✕ intersection, ⧗ nearest), tracking guides (aligned x
// or y, polar angles), ortho, the rubber band of the tool with its dimensions, and a box by the pointer (dynamic
// input). A click sends the snapped point to the server (layout_point), which keeps the tools' steps and the project.
// Wheel: zoom at the pointer · middle or right drag: pan · Home, Fit or a middle double-click: all of it · a click
// with no tool: the equipment under it chosen.
"use strict";

const PL = { on: true, geom: null, version: null, loading: false, cx: 0, cy: 0, k: 20, W: 0, H: 0, mouse: null, hit: null,
  pan: null, raf: 0, idx: null, pickPx: 12 };

const plCanvas = () => $("#plan-canvas");
const plW2S = (x, y) => [PL.W / 2 + (x - PL.cx) * PL.k, PL.H / 2 - (y - PL.cy) * PL.k];
const plS2W = (sx, sy) => [PL.cx + (sx - PL.W / 2) / PL.k, PL.cy - (sy - PL.H / 2) / PL.k];
const plCursor = () => (PL.hit ? PL.hit.point : null);

// ---------- show it (the Layout tab), its geometry ----------
function planShow() {
  const show = S.tab === "layout" && PL.on;
  $("#plan").classList.toggle("hidden", !show);
  $("#plan-3d").classList.toggle("active", !show);
  $("#plan-2d").classList.toggle("active", show);
  $("#plan-switch").classList.toggle("hidden", S.tab !== "layout");
  if (show) { planResize(); planSync(); }
}
async function planSync() {   // the plan read again when its geometry changed (layout.version)
  const L = st() && st().layout;
  if (!L || PL.loading || PL.version === L.version) { planDraw(); return; }
  PL.loading = true;
  const r = await api("/api/layout_plan", {});
  PL.loading = false;
  if (!r || r.ok === false) return;
  const first = !PL.geom;
  PL.geom = r; PL.version = r.version;
  planIndex();
  if (first) planFit();
  planDraw();
}
function planFit() {
  const e = PL.geom && PL.geom.extent;
  const [x0, y0, x1, y1] = e || [-5, -5, 5, 5];
  PL.cx = (x0 + x1) / 2; PL.cy = (y0 + y1) / 2;
  PL.k = 0.9 * Math.min(PL.W / Math.max(x1 - x0, 2), PL.H / Math.max(y1 - y0, 2));
  planDraw();
}
function planResize() {
  const c = plCanvas(), r = c.parentElement.getBoundingClientRect(), dpr = window.devicePixelRatio || 1;
  if (Math.round(r.width) === PL.W && Math.round(r.height) === PL.H) return;
  PL.W = Math.round(r.width); PL.H = Math.round(r.height);
  c.width = PL.W * dpr; c.height = PL.H * dpr;
  c.style.width = `${PL.W}px`; c.style.height = `${PL.H}px`;
}

// ---------- the snap index: points by kind, line pieces, in a grid of cells ----------
function planIndex() {
  const g = PL.geom, pts = [], segs = [];   // pts: [x, y, kind]; segs: [x0, y0, x1, y1]
  for (const d of g.drawings) {
    for (const s of d.segments) { segs.push(s); pts.push([s[0], s[1], "endpoint"], [s[2], s[3], "endpoint"], [(s[0] + s[2]) / 2, (s[1] + s[3]) / 2, "midpoint"]); }
    for (const p of d.inserts) pts.push([p[0], p[1], "block"]);
  }
  for (const [x0, y0, x1, y1] of g.sketch.lines) { segs.push([x0, y0, x1, y1]); pts.push([x0, y0, "endpoint"], [x1, y1, "endpoint"], [(x0 + x1) / 2, (y0 + y1) / 2, "midpoint"]); }
  for (const [cx, cy, r, a0, a1] of g.sketch.arcs) {
    const P = plArc(cx, cy, r, a0, a1, 4);
    for (let i = 0; i + 1 < P.length; i++) segs.push([...P[i], ...P[i + 1]]);
    pts.push([cx, cy, "center"]);
    if (((a1 - a0) % 360 + 360) % 360 > 1e-6) { pts.push([...P[0], "endpoint"], [...P[P.length - 1], "endpoint"], [...P[Math.floor(P.length / 2)], "midpoint"]); }
  }
  for (const a of g.assets) {
    for (const e of a.ends) pts.push([e[0], e[1], "endpoint"]);
    if (a.centre) pts.push([a.centre[0], a.centre[1], "center"]);
  }
  const e = g.extent || [-5, -5, 5, 5], cell = Math.max((e[2] - e[0]) + (e[3] - e[1]), 1) / 150;
  const key = (x, y) => `${Math.floor(x / cell)},${Math.floor(y / cell)}`;
  const pc = new Map(), sc = new Map();
  pts.forEach((p, i) => { const k = key(p[0], p[1]); (pc.get(k) || pc.set(k, []).get(k)).push(i); });
  segs.forEach((s, i) => {   // a piece in every cell its box covers (long pieces: many cells, capped)
    const [cx0, cx1] = [Math.floor(Math.min(s[0], s[2]) / cell), Math.floor(Math.max(s[0], s[2]) / cell)];
    const [cy0, cy1] = [Math.floor(Math.min(s[1], s[3]) / cell), Math.floor(Math.max(s[1], s[3]) / cell)];
    if ((cx1 - cx0 + 1) * (cy1 - cy0 + 1) > 4000) { (sc.get("*") || sc.set("*", []).get("*")).push(i); return; }
    for (let x = cx0; x <= cx1; x++) for (let y = cy0; y <= cy1; y++) { const k = `${x},${y}`; (sc.get(k) || sc.set(k, []).get(k)).push(i); }
  });
  PL.idx = { pts, segs, cell, pc, sc };
}
function plNear(map, x, y, r) {   // the indices in the cells within r of x, y
  const { cell } = PL.idx, out = new Set(map.get("*") || []);
  for (let i = Math.floor((x - r) / cell); i <= Math.floor((x + r) / cell); i++)
    for (let j = Math.floor((y - r) / cell); j <= Math.floor((y + r) / cell); j++) for (const n of map.get(`${i},${j}`) || []) out.add(n);
  return [...out];
}

// ---------- snapping (layout.py's snap, in the browser): ortho, object snaps, nearest, tracking, grid ----------
function plSnap(p) {
  const L = st().layout, t = L.tool, on = L.on ? new Set(L.snaps) : new Set(), r = PL.pickPx / PL.k;
  const last = t && t.points.length ? t.points[t.points.length - 1] : null;
  let [x, y] = p;
  if (L.ortho && last) { const dx = x - last[0], dy = y - last[1]; if (Math.abs(dx) >= Math.abs(dy)) y = last[1]; else x = last[0]; }
  const raw = [x, y];
  if (!PL.idx) return { point: raw, snap: "free", raw };
  const { pts, segs } = PL.idx;
  const kindOn = (k) => on.has(k === "block" || k === "first point" ? "endpoint" : k);
  let best = null;
  const consider = (px, py, kind) => {
    const d = Math.hypot(px - x, py - y), rank = kind === "midpoint" ? 1 : kind === "intersection" ? 0.5 : 0;
    if (d < r && (!best || rank < best.rank || (rank === best.rank && d < best.d))) best = { point: [px, py], snap: kind, d, rank };
  };
  for (const i of plNear(PL.idx.pc, x, y, r)) { const q = pts[i]; if (kindOn(q[2])) consider(q[0], q[1], q[2]); }
  if (t && t.start) consider(t.start[0], t.start[1], "first point");
  const nearSegs = plNear(PL.idx.sc, x, y, Math.max(r * 4, 0.2)).slice(0, 400);
  if (on.has("intersection")) {
    const close = nearSegs.filter((i) => plSegDist(segs[i], x, y) < r * 2).slice(0, 60);
    for (let a = 0; a < close.length; a++) for (let b = a + 1; b < close.length; b++) {
      const q = plCross(segs[close[a]], segs[close[b]]);
      if (q) consider(q[0], q[1], "intersection");
    }
  }
  if (best) return { point: best.point, snap: best.snap, raw };
  if (on.has("nearest")) {
    let nb = null;
    for (const i of nearSegs) { const q = plSegNearest(segs[i], x, y), d = Math.hypot(q[0] - x, q[1] - y); if (d < r && (!nb || d < nb.d)) nb = { point: q, d }; }
    if (nb) return { point: nb.point, snap: "on a line", raw };
  }
  const tr = plTrack([x, y], r, on, last, L.grid);
  if (tr) return { ...tr, raw };
  if (on.has("grid")) {
    const g = L.grid;
    if (L.ortho && last) { const dx = x - last[0], dy = y - last[1], Ln = Math.hypot(dx, dy); const s = Ln > 1e-12 ? Math.round(Ln / g) * g / Ln : 0; return { point: [last[0] + dx * s, last[1] + dy * s], snap: "ortho", raw }; }
    return { point: [Math.round(x / g) * g, Math.round(y / g) * g], snap: "grid", raw };
  }
  return { point: [x, y], snap: L.ortho && last ? "ortho" : "free", raw };
}
function plTrack(p, r, on, last, g) {   // CAD's object tracking: aligned with a point (x or y), polar angles from the last
  const snapG = (v) => (on.has("grid") ? Math.round(v / g) * g : v);
  let ax = null, ay = null;
  if (on.has("align") && PL.idx) {
    const cand = plNear(PL.idx.pc, p[0], p[1], 40 * r).map((i) => PL.idx.pts[i]).filter((q) => q[2] !== "intersection");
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
  if (on.has("polar") && last && !st().layout.ortho) {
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
  if (ax) { const q = [ax[0], snapG(p[1])]; return { point: q, snap: "aligned x", track: [[ax, q]] }; }
  if (ay) { const q = [snapG(p[0]), ay[1]]; return { point: q, snap: "aligned y", track: [[ay, q]] }; }
  if (polar) {
    const s = Math.max(snapG((p[0] - last[0]) * polar.u[0] + (p[1] - last[1]) * polar.u[1]), 0);
    const q = [last[0] + s * polar.u[0], last[1] + s * polar.u[1]];
    return { point: q, snap: `polar ${deg(polar.a)}`, track: [[last, q]], polar: true };
  }
  return null;
}
function plSegNearest(s, x, y) {
  const dx = s[2] - s[0], dy = s[3] - s[1], L2 = dx * dx + dy * dy;
  const u = L2 > 1e-18 ? Math.min(Math.max(((x - s[0]) * dx + (y - s[1]) * dy) / L2, 0), 1) : 0;
  return [s[0] + u * dx, s[1] + u * dy];
}
function plSegDist(s, x, y) { const q = plSegNearest(s, x, y); return Math.hypot(q[0] - x, q[1] - y); }
function plCross(a, b) {
  const d1x = a[2] - a[0], d1y = a[3] - a[1], d2x = b[2] - b[0], d2y = b[3] - b[1], den = d1x * d2y - d1y * d2x;
  if (Math.abs(den) < 1e-12) return null;
  const t = ((b[0] - a[0]) * d2y - (b[1] - a[1]) * d2x) / den, u = ((b[0] - a[0]) * d1y - (b[1] - a[1]) * d1x) / den;
  if (t < -1e-9 || t > 1 + 1e-9 || u < -1e-9 || u > 1 + 1e-9) return null;
  return [a[0] + t * d1x, a[1] + t * d1y];
}
function plArc(cx, cy, r, a0, a1, step = 4) {
  const sweep = (((a1 - a0) % 360) + 360) % 360 || 360, n = Math.max(2, Math.ceil(sweep / step) + 1), out = [];
  for (let i = 0; i < n; i++) { const a = (a0 + sweep * i / (n - 1)) * Math.PI / 180; out.push([cx + r * Math.cos(a), cy + r * Math.sin(a)]); }
  return out;
}

// ---------- the tool's preview (what the next click makes) ----------
const PL_LINEAR = new Set(["belt", "roller", "diverter", "wheel_sorter"]), PL_CURVED = new Set(["curved_belt", "curved_roller"]);
function plPreview(q) {
  const t = st().layout.tool, out = { segs: [], guides: [], labels: [] };
  if (!t || !t.points.length) return out;
  const a = t.points[t.points.length - 1], mode = t.mode, kind = t.kind;
  const lineLike = mode === "line" || (mode === "place" && PL_LINEAR.has(kind)) || mode === "point";
  const curveLike = mode === "circle" || mode === "arc" || (mode === "place" && PL_CURVED.has(kind));
  const fmt3 = (v) => v.toFixed(3);
  if (lineLike) {
    const vx = q[0] - a[0], vy = q[1] - a[1], L = Math.hypot(vx, vy);
    if (L > 1e-9) {
      (mode === "point" ? out.guides : out.segs).push([...a, ...q]);
      out.labels.push([`${fmt3(L)} m < ${(((Math.atan2(vy, vx) * 180 / Math.PI) % 360 + 360) % 360).toFixed(1)}°`, [(a[0] + q[0]) / 2, (a[1] + q[1]) / 2], Math.atan2(vy, vx)]);
    }
  } else if (mode === "rect") {
    const [x0, y0] = a, [x1, y1] = q;
    if (Math.abs(x1 - x0) > 1e-9 && Math.abs(y1 - y0) > 1e-9) {
      const c = [[x0, y0], [x1, y0], [x1, y1], [x0, y1]];
      for (let i = 0; i < 4; i++) out.segs.push([...c[i], ...c[(i + 1) % 4]]);
      out.labels.push([`${fmt3(Math.abs(x1 - x0))} m`, [(x0 + x1) / 2, y0], 0], [`${fmt3(Math.abs(y1 - y0))} m`, [x1, (y0 + y1) / 2], Math.PI / 2]);
    }
  } else if (curveLike && t.points.length === 1) {
    const r = Math.hypot(q[0] - a[0], q[1] - a[1]);
    if (r > 1e-9) {
      out.guides.push([...a, ...q]);
      out.labels.push([`R ${fmt3(r)} m`, [(a[0] + q[0]) / 2, (a[1] + q[1]) / 2], Math.atan2(q[1] - a[1], q[0] - a[0])]);
      const P = plArc(a[0], a[1], r, 0, 0, 5);
      for (let i = 0; i + 1 < P.length; i++) (mode === "circle" ? out.segs : out.guides).push([...P[i], ...P[i + 1]]);
    }
  } else if (curveLike && t.points.length === 2) {
    const [c, b] = t.points, r = Math.hypot(b[0] - c[0], b[1] - c[1]);
    const a0 = Math.atan2(b[1] - c[1], b[0] - c[0]) * 180 / Math.PI;
    const sweep = ((Math.atan2(q[1] - c[1], q[0] - c[0]) * 180 / Math.PI - a0 + 180) % 360 + 360) % 360 - 180;
    const dq = Math.hypot(q[0] - c[0], q[1] - c[1]) || 1;
    out.guides.push([...c, ...b], [...c, c[0] + r * (q[0] - c[0]) / dq, c[1] + r * (q[1] - c[1]) / dq]);
    if (Math.abs(sweep) > 0.5) {
      const lo = sweep > 0 ? a0 : a0 + sweep, P = plArc(c[0], c[1], r, lo, lo + Math.abs(sweep), 3);
      for (let i = 0; i + 1 < P.length; i++) out.segs.push([...P[i], ...P[i + 1]]);
      const mid = (a0 + sweep / 2) * Math.PI / 180;
      out.labels.push([`R ${fmt3(r)} m · ${sweep >= 0 ? "+" : ""}${sweep.toFixed(1)}°`, [c[0] + r * Math.cos(mid), c[1] + r * Math.sin(mid)], 0]);
    }
  }
  return out;
}

// ---------- drawing ----------
function planDraw() {
  if (PL.raf) return;
  PL.raf = requestAnimationFrame(() => { PL.raf = 0; planPaint(); });
}
function planPaint() {
  const c = plCanvas();
  if (!c || $("#plan").classList.contains("hidden")) return;
  const g = c.getContext("2d"), dpr = window.devicePixelRatio || 1;
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.fillStyle = "#fbfbfc"; g.fillRect(0, 0, PL.W, PL.H);
  plGrid(g);
  const G = PL.geom;
  if (G) {
    for (const d of G.drawings) {   // by colour: one path each
      const by = new Map();
      d.segments.forEach((s, i) => { const col = d.colors[d.layer[i]] || [90, 90, 90]; const k = col[0] + col[1] + col[2] > 600 ? "90,90,90" : col.join(","); (by.get(k) || by.set(k, []).get(k)).push(s); });
      g.lineWidth = 1;
      for (const [col, segs] of by) { g.strokeStyle = `rgb(${col})`; g.beginPath(); for (const s of segs) { const p = plW2S(s[0], s[1]), q = plW2S(s[2], s[3]); g.moveTo(p[0], p[1]); g.lineTo(q[0], q[1]); } g.stroke(); }
    }
    const sel = st().selection, selName = sel && sel.kind === "asset" ? sel.name : null;
    for (const a of G.assets) {
      const chosen = a.name === selName;
      g.fillStyle = chosen ? "rgba(37,99,235,0.18)" : "rgba(100,116,139,0.10)"; g.strokeStyle = chosen ? "#2563eb" : "#64748b"; g.lineWidth = chosen ? 1.6 : 0.8;
      for (const o of a.outlines) { g.beginPath(); o.forEach((p, i) => { const s = plW2S(p[0], p[1]); i ? g.lineTo(s[0], s[1]) : g.moveTo(s[0], s[1]); }); g.closePath(); g.fill(); g.stroke(); }
      if (PL.k > 25 || chosen) { const s = plW2S(a.pos[0], a.pos[1]); plText(g, a.name, s[0] + 4, s[1] - 4, chosen ? "#1d4ed8" : "#475569", 11); }
    }
    for (const r of G.robots) {
      const s = plW2S(r.pos[0], r.pos[1]), rad = Math.max(4, 0.25 * PL.k);
      g.fillStyle = "rgba(124,58,237,0.15)"; g.strokeStyle = "#7c3aed"; g.lineWidth = 1.5;
      g.beginPath(); g.arc(s[0], s[1], rad, 0, 2 * Math.PI); g.fill(); g.stroke();
      plText(g, r.name, s[0] + rad + 3, s[1] + 4, "#6d28d9", 12);
    }
    plSketch(g, G.sketch);
  }
  plToolLayer(g);
}
function plGrid(g) {
  const steps = [0.001, 0.005, 0.01, 0.05, 0.1, 0.5, 1, 5, 10, 50, 100, 500, 1000];
  const minor = steps.find((s) => s * PL.k >= 10) || 1000, major = minor * (String(minor).startsWith("5") ? 2 : 5);
  const [x0, y1] = plS2W(0, 0), [x1, y0] = plS2W(PL.W, PL.H);
  const lines = (step, color) => {
    g.strokeStyle = color; g.lineWidth = 1; g.beginPath();
    for (let x = Math.ceil(x0 / step) * step; x <= x1; x += step) { const s = plW2S(x, 0)[0]; g.moveTo(s, 0); g.lineTo(s, PL.H); }
    for (let y = Math.ceil(y0 / step) * step; y <= y1; y += step) { const s = plW2S(0, y)[1]; g.moveTo(0, s); g.lineTo(PL.W, s); }
    g.stroke();
  };
  lines(minor, "#eef0f3"); lines(major, "#dde1e7");
  const o = plW2S(0, 0);   // the origin: x red, y green (the 3D view's)
  g.lineWidth = 1.5;
  g.strokeStyle = "rgba(220,38,38,0.55)"; g.beginPath(); g.moveTo(o[0], o[1]); g.lineTo(o[0] + 40, o[1]); g.stroke();
  g.strokeStyle = "rgba(22,163,74,0.55)"; g.beginPath(); g.moveTo(o[0], o[1]); g.lineTo(o[0], o[1] - 40); g.stroke();
  PL.gridStep = minor;
}
function plSketch(g, sk) {
  g.strokeStyle = "#ea580c"; g.lineWidth = 2; g.beginPath();
  for (const [x0, y0, x1, y1] of sk.lines) { const p = plW2S(x0, y0), q = plW2S(x1, y1); g.moveTo(p[0], p[1]); g.lineTo(q[0], q[1]); }
  for (const [cx, cy, r, a0, a1] of sk.arcs) { const P = plArc(cx, cy, r, a0, a1, 3).map((p) => plW2S(p[0], p[1])); P.forEach((p, i) => (i ? g.lineTo(p[0], p[1]) : g.moveTo(p[0], p[1]))); }
  g.stroke();
  // the grips: the ends (squares), the arcs' centres (+)
  g.strokeStyle = "#7c2d12"; g.lineWidth = 1;
  const sq = (x, y) => { const s = plW2S(x, y); g.strokeRect(s[0] - 3, s[1] - 3, 6, 6); };
  for (const [x0, y0, x1, y1] of sk.lines) { sq(x0, y0); sq(x1, y1); }
  for (const [cx, cy, r, a0, a1] of sk.arcs) {
    const s = plW2S(cx, cy);
    g.beginPath(); g.moveTo(s[0] - 4, s[1]); g.lineTo(s[0] + 4, s[1]); g.moveTo(s[0], s[1] - 4); g.lineTo(s[0], s[1] + 4); g.stroke();
    if (((a1 - a0) % 360 + 360) % 360 > 1e-6) for (const a of [a0, a1]) sq(cx + r * Math.cos(a * Math.PI / 180), cy + r * Math.sin(a * Math.PI / 180));
  }
}
function plToolLayer(g) {
  const L = st() && st().layout, t = L && L.tool, hit = PL.hit;
  if (t) {   // the points so far (blue)
    g.strokeStyle = "#2563eb"; g.lineWidth = 1.5;
    for (const p of t.points) { const s = plW2S(p[0], p[1]); g.strokeRect(s[0] - 4, s[1] - 4, 8, 8); }
  }
  if (t && hit) {
    if (hit.track) {   // the tracking guides: dotted, out past the point
      g.save(); g.setLineDash([4, 4]); g.strokeStyle = "#d97706"; g.lineWidth = 1; g.beginPath();
      for (const [a, b] of hit.track) {
        const p = plW2S(a[0], a[1]), q = plW2S(b[0], b[1]), dx = q[0] - p[0], dy = q[1] - p[1], n = Math.hypot(dx, dy) || 1;
        g.moveTo(p[0], p[1]); g.lineTo(q[0] + dx / n * 60, q[1] + dy / n * 60);
      }
      g.stroke(); g.restore();
    }
    const pv = plPreview(hit.point);
    const strokeSegs = (segs, color, w, dash) => {
      if (!segs.length) return;
      g.save(); if (dash) g.setLineDash(dash); g.strokeStyle = color; g.lineWidth = w; g.beginPath();
      for (const s of segs) { const p = plW2S(s[0], s[1]), q = plW2S(s[2], s[3]); g.moveTo(p[0], p[1]); g.lineTo(q[0], q[1]); }
      g.stroke(); g.restore();
    };
    strokeSegs(pv.guides, "#64748b", 1, [6, 4]);
    strokeSegs(pv.segs, "#2563eb", 2);
    for (const [text, at, ang] of pv.labels) {   // the dimensions, along what they measure, kept upright
      const s = plW2S(at[0], at[1]);
      let a = -(ang || 0); if (a > Math.PI / 2) a -= Math.PI; if (a < -Math.PI / 2) a += Math.PI;
      g.save(); g.translate(s[0], s[1]); g.rotate(a); plText(g, text, 0, -6, "#1d4ed8", 12, "center"); g.restore();
    }
    plMark(g, hit);
  }
  if (PL.mouse) {   // CAD's crosshair and pickbox
    const [mx, my] = hit && t ? plW2S(hit.point[0], hit.point[1]) : PL.mouse;
    g.strokeStyle = t ? "rgba(15,23,42,0.45)" : "rgba(15,23,42,0.25)"; g.lineWidth = 1; g.beginPath();
    g.moveTo(0, my + 0.5); g.lineTo(PL.W, my + 0.5); g.moveTo(mx + 0.5, 0); g.lineTo(mx + 0.5, PL.H); g.stroke();
    if (!t) g.strokeRect(PL.mouse[0] - 5, PL.mouse[1] - 5, 10, 10);
  }
}
function plMark(g, hit) {   // the snap's mark (green), CAD's glyphs
  const [x, y] = plW2S(hit.point[0], hit.point[1]), r = 7, k = ["block", "first point"].includes(hit.snap) ? "endpoint" : hit.snap;
  g.strokeStyle = "#16a34a"; g.lineWidth = 2; g.beginPath();
  if (k === "endpoint") g.rect(x - r, y - r, 2 * r, 2 * r);
  else if (k === "midpoint") { g.moveTo(x - r, y + 0.7 * r); g.lineTo(x + r, y + 0.7 * r); g.lineTo(x, y - r); g.closePath(); }
  else if (k === "center") g.arc(x, y, r, 0, 2 * Math.PI);
  else if (k === "intersection") { g.moveTo(x - r, y - r); g.lineTo(x + r, y + r); g.moveTo(x - r, y + r); g.lineTo(x + r, y - r); }
  else if (k === "on a line") { g.moveTo(x - r, y - r); g.lineTo(x + r, y - r); g.lineTo(x - r, y + r); g.lineTo(x + r, y + r); g.closePath(); }
  else { g.strokeStyle = "#94a3b8"; g.lineWidth = 1; g.moveTo(x - 4, y); g.lineTo(x + 4, y); g.moveTo(x, y - 4); g.lineTo(x, y + 4); }
  g.stroke();
}
function plText(g, text, x, y, color, size = 11, align = "left") {
  g.font = `${size}px ui-sans-serif, system-ui, sans-serif`; g.textAlign = align; g.textBaseline = "alphabetic";
  g.lineWidth = 3; g.strokeStyle = "rgba(255,255,255,0.9)"; g.strokeText(text, x, y);
  g.fillStyle = color; g.fillText(text, x, y);
}
function plDyn(sx, sy) {   // the box by the pointer (CAD's dynamic input)
  const box = $("#ly-dyn"), t = st().layout.tool, hit = PL.hit;
  if (!PL.mouse || (!t && !hit)) { box.classList.add("hidden"); return; }
  const p = hit ? hit.point : plS2W(sx, sy), dims = t && hit ? plPreview(hit.point).labels.map((l) => l[0]) : [];
  box.replaceChildren(h("div", { class: "mono" }, `${p[0].toFixed(3)}, ${p[1].toFixed(3)}`),
    hit && t ? h("div", { class: "ly-dyn-snap" }, hit.snap) : null, ...dims.map((d) => h("div", { class: "mono ly-dyn-dim" }, d)));
  box.style.left = `${sx + 20}px`; box.style.top = `${sy + 20}px`;
  box.classList.remove("hidden");
}

// ---------- the pointer ----------
function plAssetAt(x, y) {   // the equipment under a point: inside one of its outlines (the last drawn, on top)
  const inside = (o) => { let c = false; for (let i = 0, j = o.length - 1; i < o.length; j = i++) { const [xi, yi] = o[i], [xj, yj] = o[j]; if ((yi > y) !== (yj > y) && x < (xj - xi) * (y - yi) / (yj - yi) + xi) c = !c; } return c; };
  const G = PL.geom;
  if (!G) return null;
  for (let i = G.assets.length - 1; i >= 0; i--) if (G.assets[i].outlines.some(inside)) return G.assets[i].name;
  return null;
}
function wirePlan() {
  const c = plCanvas();
  const local = (e) => { const r = c.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top]; };
  c.addEventListener("pointermove", (e) => {
    const [sx, sy] = local(e);
    if (PL.pan) { PL.cx = PL.pan.cx - (sx - PL.pan.x) / PL.k; PL.cy = PL.pan.cy + (sy - PL.pan.y) / PL.k; planDraw(); return; }
    PL.mouse = [sx, sy];
    const L = st() && st().layout;
    PL.hit = L && L.tool ? plSnap(plS2W(sx, sy)) : null;
    plDyn(sx, sy);
    $("#plan-xy").textContent = (() => { const p = PL.hit ? PL.hit.point : plS2W(sx, sy); return `${p[0].toFixed(3)}, ${p[1].toFixed(3)} m`; })();
    planDraw();
  });
  c.addEventListener("pointerleave", () => { PL.mouse = null; PL.hit = null; $("#ly-dyn").classList.add("hidden"); planDraw(); });
  c.addEventListener("pointerdown", (e) => {
    c.focus();
    const [sx, sy] = local(e);
    if (e.button === 1 || e.button === 2) {
      c.setPointerCapture(e.pointerId);
      PL.pan = { x: sx, y: sy, cx: PL.cx, cy: PL.cy }; c.style.cursor = "grabbing"; e.preventDefault(); return;
    }
    if (e.button !== 0) return;
    const L = st().layout;
    if (L.tool) {
      const hit = PL.hit || plSnap(plS2W(sx, sy));
      act("layout_point", { x: hit.point[0], y: hit.point[1], snap: hit.snap, radius: PL.pickPx / PL.k });
    } else {
      const [x, y] = plS2W(sx, sy), name = plAssetAt(x, y);
      act("select", name ? { kind: "asset", name } : {});
    }
  });
  c.addEventListener("pointerup", (e) => { if (PL.pan) { PL.pan = null; c.style.cursor = ""; c.releasePointerCapture(e.pointerId); } });
  c.addEventListener("auxclick", (e) => { if (e.button === 1 && e.detail === 2) planFit(); });   // a middle double-click: all of it (CAD's)
  c.addEventListener("contextmenu", (e) => e.preventDefault());
  c.addEventListener("wheel", (e) => {
    e.preventDefault();
    const [sx, sy] = local(e), [wx, wy] = plS2W(sx, sy);
    PL.k = Math.min(Math.max(PL.k * Math.exp(-e.deltaY * 0.0015), 0.05), 20000);
    PL.cx = wx - (sx - PL.W / 2) / PL.k; PL.cy = wy + (sy - PL.H / 2) / PL.k;   // the point under the pointer stays
    if (PL.mouse && st().layout.tool) PL.hit = plSnap(plS2W(sx, sy));
    planDraw();
  }, { passive: false });
  window.addEventListener("keydown", (e) => { if (e.key === "Home" && S.tab === "layout") { e.preventDefault(); planFit(); } });
  window.addEventListener("resize", () => { if (!$("#plan").classList.contains("hidden")) { planResize(); planDraw(); } });
  $("#plan-2d").addEventListener("click", () => { PL.on = true; planShow(); });
  $("#plan-3d").addEventListener("click", () => { PL.on = false; planShow(); });
  $("#plan-fit").addEventListener("click", planFit);
}

wirePlan();
