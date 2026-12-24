// World Studio: a sketch's geometry and its CAD edits in the browser (cad/sketch.py's, ported: the plan editor edits
// the sketches here and sends them when an edit is done). Lines [x0, y0, x1, y1], arcs [cx, cy, r, a0, a1] (degrees,
// counter-clockwise from a0 to a1; a circle 0 -> 360), metres. Each edit returns {lines, arcs, note}; inputs untouched.
"use strict";

const CAD = (() => {
  const EPS = 1e-9;
  const ang = (a) => ((a % 360) + 360) % 360;
  const sweep = (arc) => { const s = ang(arc[4] - arc[3]); return s < 1e-9 ? 360 : s; };
  const onArc = (arc, deg) => { const u = ang(deg - arc[3]) / sweep(arc); return u <= 1 + 1e-9 ? u : null; };
  const arcPoint = (arc, u) => { const a = (arc[3] + sweep(arc) * u) * Math.PI / 180; return [arc[0] + arc[2] * Math.cos(a), arc[1] + arc[2] * Math.sin(a)]; };
  const isCircle = (arc) => sweep(arc) >= 360 - 1e-6;

  function segSeg(a, b) {   // [t, u] where segments cross (0..1 along each), or null
    const rx = a[2] - a[0], ry = a[3] - a[1], sx = b[2] - b[0], sy = b[3] - b[1], den = rx * sy - ry * sx;
    if (Math.abs(den) < EPS) return null;
    const wx = b[0] - a[0], wy = b[1] - a[1], t = (wx * sy - wy * sx) / den, u = (wx * ry - wy * rx) / den;
    return t >= -1e-9 && t <= 1 + 1e-9 && u >= -1e-9 && u <= 1 + 1e-9 ? [t, u] : null;
  }
  function lineCircle(line, arc, ray = false) {   // [[t along the line, u along the arc]]
    const dx = line[2] - line[0], dy = line[3] - line[1], fx = line[0] - arc[0], fy = line[1] - arc[1];
    const A = dx * dx + dy * dy, B = 2 * (fx * dx + fy * dy), C = fx * fx + fy * fy - arc[2] * arc[2], disc = B * B - 4 * A * C;
    if (A < EPS || disc < 0) return [];
    const out = [];
    for (const t of new Set([(-B - Math.sqrt(disc)) / (2 * A), (-B + Math.sqrt(disc)) / (2 * A)])) {
      if (ray ? t < -1e-9 : (t < -1e-9 || t > 1 + 1e-9)) continue;
      const x = line[0] + t * dx, y = line[1] + t * dy, u = onArc(arc, Math.atan2(y - arc[1], x - arc[0]) * 180 / Math.PI);
      if (u !== null) out.push([t, u]);
    }
    return out;
  }
  function circleCircle(a, b) {   // [[u along a, u along b]]
    const dx = b[0] - a[0], dy = b[1] - a[1], d = Math.hypot(dx, dy), r0 = a[2], r1 = b[2];
    if (d < EPS || d > r0 + r1 || d < Math.abs(r0 - r1)) return [];
    const x = (d * d + r0 * r0 - r1 * r1) / (2 * d), hh = Math.sqrt(Math.max(r0 * r0 - x * x, 0)), ex = dx / d, ey = dy / d;
    const mx = a[0] + x * ex, my = a[1] + x * ey, out = [];
    for (const [px, py] of [[mx - hh * ey, my + hh * ex], [mx + hh * ey, my - hh * ex]]) {
      const ua = onArc(a, Math.atan2(py - a[1], px - a[0]) * 180 / Math.PI), ub = onArc(b, Math.atan2(py - b[1], px - b[0]) * 180 / Math.PI);
      if (ua !== null && ub !== null) out.push([ua, ub]);
    }
    return out;
  }
  function distLine(p, l) {
    const dx = l[2] - l[0], dy = l[3] - l[1], L2 = dx * dx + dy * dy;
    const t = L2 > EPS ? Math.min(Math.max(((p[0] - l[0]) * dx + (p[1] - l[1]) * dy) / L2, 0), 1) : 0;
    return Math.hypot(l[0] + t * dx - p[0], l[1] + t * dy - p[1]);
  }
  function distArc(p, arc) {
    if (onArc(arc, Math.atan2(p[1] - arc[1], p[0] - arc[0]) * 180 / Math.PI) !== null) return Math.abs(Math.hypot(p[0] - arc[0], p[1] - arc[1]) - arc[2]);
    return Math.min(...[0, 1].map((u) => { const q = arcPoint(arc, u); return Math.hypot(q[0] - p[0], q[1] - p[1]); }));
  }
  function nearest(lines, arcs, p, radius) {   // {kind, index, d} or null
    let best = null;
    lines.forEach((l, k) => { const d = distLine(p, l); if (d <= radius && (!best || d < best.d)) best = { kind: "line", index: k, d }; });
    arcs.forEach((a, k) => { const d = distArc(p, a); if (d <= radius && (!best || d < best.d)) best = { kind: "arc", index: k, d }; });
    return best;
  }
  function trim(lines0, arcs0, p, radius) {
    const lines = lines0.map((x) => [...x]), arcs = arcs0.map((x) => [...x]), hit = nearest(lines, arcs, p, radius);
    if (!hit) return { lines, arcs, note: "nothing there" };
    if (hit.kind === "line") {
      const a = lines[hit.index];
      let cuts = [];
      lines.forEach((b, j) => { if (j !== hit.index) { const h = segSeg(a, b); if (h) cuts.push(h[0]); } });
      for (const arc of arcs) for (const [t] of lineCircle(a, arc)) cuts.push(t);
      cuts = [...new Set(cuts.filter((t) => t > 1e-6 && t < 1 - 1e-6).map((t) => +t.toFixed(9)))].sort((x, y) => x - y);
      if (!cuts.length) return { lines, arcs, note: "it crosses nothing: nothing to trim (Erase removes it)" };
      const dx = a[2] - a[0], dy = a[3] - a[1], tp = Math.min(Math.max(((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / Math.max(dx * dx + dy * dy, EPS), 0), 1);
      const bounds = [0, ...cuts, 1];
      let i = 0;
      for (let j = 0; j < bounds.length - 1; j++) if (bounds[j] <= tp) i = j;
      const pt = (t) => [a[0] + t * dx, a[1] + t * dy];
      lines.splice(hit.index, 1);
      for (let j = 0; j < bounds.length - 1; j++) {
        if (j === i) continue;
        const piece = [...pt(bounds[j]), ...pt(bounds[j + 1])];
        if (Math.hypot(piece[2] - piece[0], piece[3] - piece[1]) > 1e-6) lines.push(piece);
      }
      return { lines, arcs, note: "trimmed a line" };
    }
    const arc = arcs[hit.index], full = isCircle(arc), sw = sweep(arc);
    let cuts = [];
    for (const l of lines) for (const [, u] of lineCircle(l, arc)) cuts.push(u);
    arcs.forEach((b, j) => { if (j !== hit.index) for (const [ua] of circleCircle(arc, b)) cuts.push(ua); });
    cuts = [...new Set(cuts.filter((u) => full || (u > 1e-6 && u < 1 - 1e-6)).map((u) => +((full ? u % 1 : u).toFixed(9))))].sort((x, y) => x - y);
    if (!cuts.length || (full && cuts.length < 2)) return { lines, arcs, note: "it crosses nothing to trim against (Erase removes it)" };
    const up = onArc(arc, Math.atan2(p[1] - arc[1], p[0] - arc[0]) * 180 / Math.PI) || 0;
    arcs.splice(hit.index, 1);
    if (full) {   // a circle: the rest of it, from the cut after p round to the cut before p
      const after = cuts.find((u) => u > up) ?? cuts[0], before = [...cuts].reverse().find((u) => u < up) ?? cuts[cuts.length - 1];
      arcs.push([arc[0], arc[1], arc[2], ang(arc[3] + sw * after), ang(arc[3] + sw * before)]);
    } else {
      const bounds = [0, ...cuts, 1];
      let i = 0;
      for (let j = 0; j < bounds.length - 1; j++) if (bounds[j] <= up) i = j;
      for (let j = 0; j < bounds.length - 1; j++) if (j !== i) arcs.push([arc[0], arc[1], arc[2], ang(arc[3] + sw * bounds[j]), ang(arc[3] + sw * bounds[j + 1])]);
    }
    return { lines, arcs, note: "trimmed an arc" };
  }
  function extend(lines0, arcs0, p, radius) {
    const lines = lines0.map((x) => [...x]), arcs = arcs0.map((x) => [...x]), hit = nearest(lines, [], p, radius);
    if (!hit) return { lines, arcs, note: "no line there" };
    const k = hit.index;
    let a = lines[k];
    const startEnd = Math.hypot(p[0] - a[0], p[1] - a[1]) < Math.hypot(p[0] - a[2], p[1] - a[3]);
    if (startEnd) a = [a[2], a[3], a[0], a[1]];
    let dx = a[2] - a[0], dy = a[3] - a[1];
    const n = Math.max(Math.hypot(dx, dy), EPS); dx /= n; dy /= n;
    const far = [a[2], a[3], a[2] + dx * 1e4, a[3] + dy * 1e4];
    let best = null;
    lines.forEach((b, j) => { if (j === k) return; const h = segSeg(far, b); if (h && h[0] * 1e4 > 1e-6 && (best === null || h[0] < best)) best = h[0]; });
    for (const arc of arcs) for (const [t] of lineCircle(far, arc)) if (t * 1e4 > 1e-6 && (best === null || t < best)) best = t;
    if (best === null) return { lines, arcs, note: "it meets nothing ahead" };
    const e = [a[2] + dx * best * 1e4, a[3] + dy * best * 1e4];
    const out = [a[0], a[1], e[0], e[1]];
    lines[k] = startEnd ? [out[2], out[3], out[0], out[1]] : out;
    return { lines, arcs, note: `extended by ${(best * 1e4).toFixed(3)} m` };
  }
  function rectCorners(mode, pts, angleDeg = 0) {   // layout.py's rect_corners
    const p = pts;
    if (mode === "rect") {
      const a = angleDeg * Math.PI / 180, u = [Math.cos(a), Math.sin(a)], n = [-Math.sin(a), Math.cos(a)];
      const dx = p[1][0] - p[0][0], dy = p[1][1] - p[0][1], w = dx * u[0] + dy * u[1], hh = dx * n[0] + dy * n[1];
      if (Math.abs(w) < 1e-6 || Math.abs(hh) < 1e-6) return null;
      return [p[0], [p[0][0] + w * u[0], p[0][1] + w * u[1]], [p[0][0] + w * u[0] + hh * n[0], p[0][1] + w * u[1] + hh * n[1]], [p[0][0] + hh * n[0], p[0][1] + hh * n[1]]];
    }
    const ex = p[1][0] - p[0][0], ey = p[1][1] - p[0][1], L = Math.hypot(ex, ey);
    if (L < 1e-6) return null;
    const nx = -ey / L, ny = ex / L, hh = (p[2][0] - p[0][0]) * nx + (p[2][1] - p[0][1]) * ny;
    if (Math.abs(hh) < 1e-6) return null;
    return [p[0], p[1], [p[1][0] + hh * nx, p[1][1] + hh * ny], [p[0][0] + hh * nx, p[0][1] + hh * ny]];
  }
  function arcPolyline(arc, step = 4) {
    const sw = sweep(arc), n = Math.max(2, Math.ceil(sw / step) + 1), out = [];
    for (let i = 0; i < n; i++) { const a = (arc[3] + sw * i / (n - 1)) * Math.PI / 180; out.push([arc[0] + arc[2] * Math.cos(a), arc[1] + arc[2] * Math.sin(a)]); }
    return out;
  }
  function bbox(kind, e) {   // [x0, y0, x1, y1]
    if (kind === "line") return [Math.min(e[0], e[2]), Math.min(e[1], e[3]), Math.max(e[0], e[2]), Math.max(e[1], e[3])];
    const P = arcPolyline(e, 10);
    return [Math.min(...P.map((q) => q[0])), Math.min(...P.map((q) => q[1])), Math.max(...P.map((q) => q[0])), Math.max(...P.map((q) => q[1]))];
  }
  function hull(P) {   // the convex hull, counter-clockwise (Andrew's chain)
    const pts = [...P].sort((a, b) => a[0] - b[0] || a[1] - b[1]), cr = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
    const half = (list) => { const h = []; for (const q of list) { while (h.length >= 2 && cr(h[h.length - 2], h[h.length - 1], q) <= 1e-12) h.pop(); h.push(q); } h.pop(); return h; };
    return [...half(pts), ...half([...pts].reverse())];
  }
  function footprint(o) {   // a world object (box, cylinder, sphere; its pose) seen from above: its outline [[x, y], ...]
    const ring = (r, z) => Array.from({ length: 32 }, (_, i) => [r * Math.cos(i * Math.PI / 16), r * Math.sin(i * Math.PI / 16), z]);
    const [x, y] = o.pos, sz = o.size;
    if (o.shape === "sphere") return ring(sz[0], 0).map((q) => [x + q[0], y + q[1]]);
    const P = o.shape === "cylinder" ? [...ring(sz[0], -sz[1] / 2), ...ring(sz[0], sz[1] / 2)]
      : [-0.5, 0.5].flatMap((i) => [-0.5, 0.5].flatMap((j) => [-0.5, 0.5].map((k) => [i * sz[0], j * sz[1], k * sz[2]])));
    const [r, p, w] = o.rpy || [0, 0, 0], [sr, cr, sp, cp, sw, cw] = [Math.sin(r), Math.cos(r), Math.sin(p), Math.cos(p), Math.sin(w), Math.cos(w)];
    return hull(P.map(([a, b, c]) => [x + cw * cp * a + (cw * sp * sr - sw * cr) * b + (cw * sp * cr + sw * sr) * c, y + sw * cp * a + (sw * sp * sr + cw * cr) * b + (sw * sp * cr - cw * sr) * c]));
  }
  const area = (P) => Math.abs(P.reduce((s, q, i) => { const n = P[(i + 1) % P.length]; return s + q[0] * n[1] - n[0] * q[1]; }, 0)) / 2;
  function inside(P, x, y) { let c = false; for (let i = 0, j = P.length - 1; i < P.length; j = i++) { const [xi, yi] = P[i], [xj, yj] = P[j]; if ((yi > y) !== (yj > y) && x < (xj - xi) * (y - yi) / (yj - yi) + xi) c = !c; } return c; }
  return { hull, footprint, area, inside, segSeg, lineCircle, circleCircle, nearest, trim, extend, rectCorners, arcPolyline, sweep, isCircle, bbox, distLine, distArc };
})();
