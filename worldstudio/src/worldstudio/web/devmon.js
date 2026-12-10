// World Studio: Monitor's Devices card. What Explore lists, live: each robot's joints and sensors, each line's
// equipment, conveyors, sensors and devices, grouped the same way (a robot, a line) with the same type filter. A row
// shows its value as it comes; a plot (the last minutes) is drawn only when its switch is on. A light curtain shows
// its beams, one cell a beam, and plots as a raster (beams against time) or as one wave (the beams blocked).
"use strict";

const DM = { on: new Set(), hist: {}, sig: "", filter: "all", closed: new Set(), mode: {}, els: {}, cur: null };
const DM_SPAN = 600;   // seconds of history a plot keeps
const DM_WINS = [[10, "10 s"], [30, "30 s"], [60, "1 min"], [180, "3 min"], [600, "10 min"]];
Object.assign(DM, { win: 30, back: 0, hold: false, ends: {} });   // the window (s) shown; scrolled back (s) from the newest; held there (not following)
// the window's right edge on a clock: the newest sample, or (held) where it was when the slider was moved
const dmT1 = (key, latest) => (DM.hold ? (DM.ends[key] ??= latest - DM.back) : latest);
function dmSpanAll() { let m = 0; for (const h_ of Object.values(DM.hist)) if (h_.length > 1) m = Math.max(m, h_[h_.length - 1][0] - h_[0][0]); return m; }
// time axis: grid lines and labels (s before the right edge), from the window's t0 to t1, in the rectangle x0..x1, y0..y1
function dmTimeAxis(g, x0, x1, y0, y1, t0, t1, col) {
  const span = t1 - t0, step = [1, 2, 5, 10, 15, 30, 60, 120, 300].find((k) => span / k <= 6) || 300;
  g.save(); g.font = "10px sans-serif"; g.textBaseline = "alphabetic"; g.lineWidth = 1;
  for (let k = 0; t1 - k * step >= t0 - 1e-9; k++) {
    const x = x1 - (k * step) / span * (x1 - x0);
    g.strokeStyle = col("--line", "#444"); g.globalAlpha = 0.6; g.beginPath(); g.moveTo(Math.round(x) + 0.5, y0); g.lineTo(Math.round(x) + 0.5, y1); g.stroke(); g.globalAlpha = 1;
    const lab = k === 0 ? (DM.hold ? "end" : "now") : k * step >= 120 ? `-${(k * step) / 60} min` : `-${k * step} s`;
    g.fillStyle = col("--muted", "#888"); g.textAlign = k === 0 ? "right" : "center"; g.fillText(lab, k === 0 ? x1 : Math.max(x0 + 8, x), y1 + 11);
  }
  g.restore();
}
const DM_TYPES = [["all", "All"], ["robot", "Robots"], ["equipment", "Equipment"], ["conveyor", "Conveyors"], ["sensor", "Sensors"], ["device", "Devices"]];

// the one number a line unit is watched by: [label, value] or null (nothing to plot)
function dmMain(u) {
  switch (u.kind) {
    case "ir_sensor": return ["blocked", u.blocked ? 1 : 0];
    case "laser_banner": return ["beams blocked", (u.beams || []).filter(Boolean).length];
    case "chute": return ["count", u.count];
    case "source": return ["on the line", u.active];
    case "wheel_sorter": return ["steer °", (u.steer || [0])[0]];
    case "elevator": return ["level", u.level];
    case "diverter": return ["stroke", u.stroke];
    case "control_panel": return ["lit leds", Object.values(u.leds || {}).filter(Boolean).length];
    default: return u.speed !== undefined ? ["speed m/s", u.speed] : null;
  }
}

// every row there is now: {id, group, type, name, sub, text(), num() -> [label, value, beams?], beams()}
function dmRows() {
  const s = st();
  if (!s) return [];
  const rows = [], L = (S.live && S.live.line) || s.line;
  for (const r of s.robots || []) {
    const joints = (robotCard(r.name) || r).joints || [];
    const q = () => { const lv = rLive(r.name); return lv && (lv.robot_q || lv.q); };
    joints.forEach((j, k) => rows.push({
      id: `rj:${r.name}/${j.name}`, group: `Robot ${r.name}`, type: "robot", name: j.name, sub: isRev(j) ? "revolute" : "prismatic", plottable: true,
      joint: { robot: r.name, k, n: joints.length, rev: isRev(j) },
      text: () => dmJointText(r.name, j, k, joints.length, q),
      num: () => (q() && q()[k] !== undefined ? [isRev(j) ? "°" : "mm", isRev(j) ? q()[k] * DEG : q()[k] * 1000] : null) }));
    const lv = rLive(r.name);
    const own = new Set((s.world.assets || []).map((x) => x.name));   // the world's devices are the line's rows, not the robot's
    for (const ch of Object.keys((lv && lv.sensors) || {}).filter((c) => !own.has(c.split(".")[0]))) rows.push({
      id: `rs:${r.name}/${ch}`, group: `Robot ${r.name}`, type: "sensor", name: ch, sub: "sensor", plottable: true,
      text: () => { const v = (rLive(r.name) || {}).sensors; return v && v[ch] !== undefined ? Number(v[ch]).toFixed(3) : "–"; },
      num: () => { const v = (rLive(r.name) || {}).sensors; return v && v[ch] !== undefined ? [ch, Number(v[ch])] : null; } });
  }
  if (L && L.units) {
    const byName = new Map((s.world.assets || []).map((a) => [a.name, a]));
    for (const ln of assetLines(s.world.assets || [])) for (const a of ln.assets) {
      const u = L.units[a.name];
      if (!u) continue;
      rows.push({ id: `u:${a.name}`, group: ln.name, type: typeof assetType === "function" ? assetType(byName.get(a.name)) : "equipment", name: a.name, sub: u.kind.replace(/_/g, " "),
        plottable: !!dmMain(u),
        text: () => { const x = dvUnit(a.name); return x && typeof lnValue === "function" ? lnValue(x) : ""; },
        num: () => { const x = dvUnit(a.name), m = x && dmMain(x); return m ? [m[0], m[1], x.kind === "laser_banner" ? (x.beams || []).slice() : null] : null; },
        beams: () => { const x = dvUnit(a.name); return x && x.kind === "laser_banner" ? x.beams || [] : null; } });
    }
  }
  return rows;
}

// a joint's channels: what was asked (command), where it is, how fast, the torque (when its controller reports one).
// The live stream (TP in app.js) carries them for the robot chosen: t, q, dq, tau a row; the commands the same.
const dmLast = (rows) => (rows && rows.length ? rows[rows.length - 1] : null);
function dmChosen(robot) { return typeof TP !== "undefined" && TP.robot === robot && TP.states.length; }
const DM_TAU = {};
function dmTauOn(robot, n) {   // a torque the controller reports: any of its recent samples not zero (looked at once a tick, not a row)
  const c = DM_TAU[robot];
  if (c && c.n === TP.states.length) return c.v;
  const v = dmTauScan(n);
  DM_TAU[robot] = { n: TP.states.length, v };
  return v;
}
function dmTauScan(n) {
  return TP.states.some((r, i) => i % 8 === 0 && r.slice(1 + 2 * n, 1 + 3 * n).some((v) => Math.abs(v) > 1e-9));
}
function dmJointText(robot, j, k, n, q) {
  const rev = isRev(j), u = rev ? "°" : " mm", u2 = rev ? "°/s" : " mm/s", K = rev ? DEG : 1000, f = (v, d = 1) => (v * K).toFixed(d);
  if (!dmChosen(robot)) return `${jfmt(j, q() ? q()[k] : null)} · choose ${robot} (Diagnose) for the command, velocity, torque`;
  const s = dmLast(TP.states), c = dmLast(TP.cmds), parts = [];
  parts.push(`pos ${f(s[1 + k])}${u}`);
  if (c) parts.push(`cmd ${f(c[1 + k])}${u}`);
  parts.push(`vel ${f(s[1 + n + k])}${u2}`);
  if (dmTauOn(robot, n)) parts.push(`τ ${s[1 + 2 * n + k].toFixed(2)} ${rev ? "N m" : "N"}`);
  return parts.join(" · ");
}
function dmDrawJoint(cv, r) {
  const { robot, k, n, rev } = r.joint, g = cv.getContext("2d"), W = cv.width, H = cv.height, css = getComputedStyle(document.documentElement);
  const col = (v, d) => css.getPropertyValue(v).trim() || d;
  g.clearRect(0, 0, W, H); g.fillStyle = col("--panel", "#222"); g.fillRect(0, 0, W, H); g.font = "11px sans-serif";
  if (!dmChosen(robot)) { g.fillStyle = col("--muted", "#888"); g.fillText(`choose ${robot} (Diagnose) to plot its channels`, 8, 16); return; }
  const K = rev ? DEG : 1000, tau = dmTauOn(robot, n);
  const panels = [["position", "°mm", 1 + k, K, true], ["velocity", "/s", 1 + n + k, K, false], ...(tau ? [["torque", "N m", 1 + 2 * n + k, 1, true]] : [])];
  const t1 = dmT1("j" + robot, dmLast(TP.states)[0]), t0 = t1 - DM.win, ph = (H - 14) / panels.length, pad = 5;
  panels.forEach(([title, unit, col_, kk, withCmd], pi) => {
    const y0 = pi * ph, pick = (rows) => rows.filter((x) => x[0] >= t0 && x[0] <= t1).map((x) => [x[0], x[col_] * kk]);
    const ms = pick(TP.states), cm = withCmd ? pick(TP.cmds) : [], all = ms.concat(cm);
    if (ms.length < 2) return;
    let lo = Math.min(...all.map((p) => p[1])), hi = Math.max(...all.map((p) => p[1]));
    if (hi - lo < 1e-9) { lo -= 0.5; hi += 0.5; }
    const X = (t) => pad + (t - t0) / (t1 - t0) * (W - 2 * pad), Y = (v) => y0 + ph - pad - (v - lo) / (hi - lo) * (ph - 2 * pad - 8);
    const line = (pts, color, dash) => { g.save(); g.setLineDash(dash ? [4, 3] : []); g.strokeStyle = color; g.lineWidth = 1.4; g.beginPath(); pts.forEach((p, i) => (i ? g.lineTo(X(p[0]), Y(p[1])) : g.moveTo(X(p[0]), Y(p[1])))); g.stroke(); g.restore(); };
    if (cm.length > 1) line(cm, SERIES.cmd, true);
    line(ms, col("--brand", "#3fa0f0"), false);
    g.fillStyle = col("--muted", "#888");
    const unitTxt = title === "position" ? (rev ? "°" : "mm") : title === "velocity" ? (rev ? "°/s" : "mm/s") : unit;
    g.fillText(`${title} ${ms[ms.length - 1][1].toFixed(2)} ${unitTxt}${cm.length ? " (dashed: command)" : ""}   ${lo.toFixed(2)} … ${hi.toFixed(2)}`, 8, y0 + 11);
    if (pi) { g.strokeStyle = col("--line", "#444"); g.beginPath(); g.moveTo(0, y0); g.lineTo(W, y0); g.stroke(); }
  });
  dmTimeAxis(g, pad, W - pad, 0, H - 14, t0, t1, col);
}

function dmSample(t, only) {   // one sample of every watched row (of the robots', or the line's)
  for (const r of DM.cur || []) {
    if (!DM.on.has(r.id) || r.joint || (only === "r") !== r.id.startsWith("r")) continue;
    const m = r.num();
    if (!m) continue;
    const h_ = DM.hist[r.id] || (DM.hist[r.id] = []);
    if (!h_.length || t > h_[h_.length - 1][0]) h_.push([t, m[1], m[2] || null]);
    while (h_.length && t - h_[0][0] > DM_SPAN) h_.shift();
    if (h_.length > 8000) h_.splice(0, h_.length - 8000);
  }
}

function dmLive(L) {
  L = L || (S.live && S.live.line) || (st() && st().line);
  if (L && L.time !== null && L.time !== undefined) dmSample(L.time, "u");
  if (S.tab === "monitor") dmRender();
}
function dmRobots() {   // the robots' live event (their own clock: the page's)
  if (!DM.cur || ![...DM.on].some((id) => id.startsWith("r"))) return;
  dmSample(performance.now() / 1000, "r");
  if (S.tab === "monitor") dmRender();
}

function dmRender() {
  const box = $("#dm-list");
  if (!box) return;
  const all = dmRows();
  DM.cur = all;
  dmTimeBar();
  const fl = $("#dm-filter");
  if (fl && !fl.firstChild) fl.replaceChildren(...DM_TYPES.map(([k, label]) => h("button", { "data-t": k, onclick: () => { DM.filter = k; dmRender(); } }, label)));
  if (fl) for (const b of fl.children) b.classList.toggle("active", b.dataset.t === DM.filter);
  const rows = all.filter((r) => DM.filter === "all" || r.type === DM.filter);
  const sig = DM.filter + "|" + [...DM.closed].join() + "|" + rows.map((r) => r.id + (DM.on.has(r.id) ? "+" : "") + (DM.mode[r.id] || "") + (r.beams && r.beams() ? "#" + r.beams().length : "")).join();
  if (DM.sig !== sig) {
    DM.sig = sig;
    DM.els = {};
    const groups = [...new Set(rows.map((r) => r.group))];
    box.replaceChildren(...(rows.length ? groups.flatMap((g) => {
      const list = rows.filter((r) => r.group === g), closed = DM.closed.has(g);
      return [h("div", { class: "grp-head dm-grp" + (closed ? " closed" : ""), onclick: () => { if (DM.closed.has(g)) DM.closed.delete(g); else DM.closed.add(g); dmRender(); } },
        h("span", {}, (closed ? "▸ " : "▾ ") + g), h("span", { class: "count-badge" }, String(list.length))),
      ...(closed ? [] : list.map((r) => dmRow(r)))];
    }) : [h("div", { class: "empty" }, "Nothing here: no robot or line is running.")]));
  }
  for (const r of rows) {
    const e = DM.els[r.id];
    if (!e) continue;
    e.val.textContent = r.text();
    if (e.strip) { const bs = r.beams ? r.beams() : null; if (bs) e.strip.forEach((c, i) => c.classList.toggle("blk", !!bs[i])); }
    if (e.cv && DM.on.has(r.id)) { if (r.joint) dmDrawJoint(e.cv, r); else dmDraw(e.cv, DM.hist[r.id] || [], r, DM.mode[r.id] || "beams"); }
  }
}

function dmRow(r) {
  const watched = DM.on.has(r.id), bs = r.beams ? r.beams() : null, banner = !!bs, mode = DM.mode[r.id] || "beams";
  const e = DM.els[r.id] = {};
  const el = h("div", { class: "dm-row" + (r.joint ? " dm-joint" : "") },
    h("span", { class: "nm", title: r.name }, h("span", { class: `cat-dot cat-${r.type}` }), r.name, h("small", {}, r.sub)),
    (e.val = h("span", { class: "val mono" }, "")),
    r.plottable ? h("label", { class: "switch mini", title: "plot it" }, h("input", { type: "checkbox", checked: watched ? true : null,
      onchange: (ev) => { if (ev.target.checked) DM.on.add(r.id); else DM.on.delete(r.id); dmRender(); } }), h("span"), "plot") : h("span", { class: "hint" }, "live only"));
  if (banner) {
    e.strip = bs.map((b, i) => h("i", { class: "bm" + (b ? " blk" : ""), title: `beam ${i + 1}` }));
    el.append(h("div", { class: "beam-strip", style: `grid-template-columns: repeat(${bs.length}, 1fr)`, title: `${bs.length} beams: a lit cell is a beam a parcel blocks` }, ...e.strip));
  }
  if (watched) {
    if (banner) el.append(h("span", { class: "seg small dm-mode" }, ...[["beams", `${bs.length} beams`], ["wave", "one wave"]].map(([k, label]) =>
      h("button", { class: mode === k ? "active" : "", onclick: () => { DM.mode[r.id] = k; dmRender(); } }, label))));
    e.cv = h("canvas", { class: "dm-plot", width: 460, height: r.joint ? 190 : banner && mode === "beams" ? 96 : 70 });
    el.append(e.cv);
  }
  return el;
}

function dmDraw(cv, pts, r, mode) {
  const g = cv.getContext("2d"), W = cv.width, H = cv.height, css = getComputedStyle(document.documentElement);
  const col = (n, d) => css.getPropertyValue(n).trim() || d;
  g.clearRect(0, 0, W, H);
  g.fillStyle = col("--panel", "#222"); g.fillRect(0, 0, W, H);
  g.font = "11px sans-serif";
  if (pts.length < 2) { g.fillStyle = col("--muted", "#888"); g.fillText("collecting…", 8, 16); return; }
  const t1 = dmT1(r.id, pts[pts.length - 1][0]), t0 = t1 - DM.win;
  const x0 = 34, x1 = W - 6, y0 = 4, y1 = H - 16, X = (t) => x0 + (t - t0) / (t1 - t0) * (x1 - x0);
  const lo_i = Math.max(0, firstAt(pts, t0) - 1);   // a sample before the window carries its state into it
  let hi_i = pts.length; while (hi_i > lo_i + 1 && pts[hi_i - 1][0] > t1) hi_i--;
  const vis = pts.slice(lo_i, hi_i);
  g.fillStyle = col("--bg", "#1a1a1a"); g.fillRect(x0, y0, x1 - x0, y1 - y0);
  g.strokeStyle = col("--line", "#444"); g.strokeRect(x0 + 0.5, y0 + 0.5, x1 - x0 - 1, y1 - y0 - 1);
  g.save(); g.beginPath(); g.rect(x0, y0, x1 - x0, y1 - y0); g.clip();
  g.fillStyle = col("--muted", "#888");
  let yTxt = null;
  if (mode === "beams" && pts[pts.length - 1][2]) {   // the raster: a row a beam, a column a moment, lit while blocked
    const n = pts[pts.length - 1][2].length, rh = (y1 - y0) / n;
    g.fillStyle = col("--brand", "#3fa0f0");
    for (let i = 0; i < vis.length; i++) {
      const b = vis[i][2];
      if (!b) continue;
      const a = Math.max(x0, X(vis[i][0])), z = Math.min(x1, i + 1 < vis.length ? X(vis[i + 1][0]) : X(Math.min(t1, vis[i][0] + 0.25)));
      for (let k = 0; k < n; k++) if (b[k]) g.fillRect(a, y0 + k * rh, Math.max(1, z - a), Math.max(1, rh - 0.5));
    }
    yTxt = [["1", y0 + 9], [String(n), y1 - 2]];
  } else {
    let lo = Infinity, hi = -Infinity;
    for (const p of vis) { lo = Math.min(lo, p[1]); hi = Math.max(hi, p[1]); }
    if (!isFinite(lo)) { lo = 0; hi = 1; }
    if (hi - lo < 1e-9) { lo -= 0.5; hi += 0.5; }
    const padv = (hi - lo) * 0.08; lo -= padv; hi += padv;
    const Y = (v) => y1 - (v - lo) / (hi - lo) * (y1 - y0);
    g.strokeStyle = col("--brand", "#3fa0f0"); g.lineWidth = 1.5; g.beginPath();
    vis.forEach((p, i) => { const x = X(p[0]), y = Y(p[1]); if (i) { g.lineTo(x, Y(vis[i - 1][1])); g.lineTo(x, y); } else g.moveTo(x, y); });
    g.lineTo(x1, Y(vis[vis.length - 1][1]));
    g.stroke();
    yTxt = [[hi.toFixed(2), y0 + 9], [lo.toFixed(2), y1 - 2]];
  }
  g.restore();
  g.fillStyle = col("--muted", "#888"); g.font = "10px sans-serif"; g.textAlign = "right";
  for (const [t, y] of yTxt) g.fillText(t, x0 - 3, y);
  g.textAlign = "left";
  dmTimeAxis(g, x0, x1, y0, y1, t0, t1, col);
}

// the time bar above the plots: the window, the slider back through the history, back to live
function dmTimeBar() {
  const bar = $("#dm-time");
  if (!bar) return;
  if (!bar.firstChild) {
    const slider = h("input", { type: "range", id: "dm-back", min: "0", max: "0", step: "0.5", "aria-label": "scroll back through the history",
      title: "scroll back through the history (right: now)", oninput: (ev) => {
        const max = Number(ev.target.max); DM.back = Math.max(0, max - Number(ev.target.value)); DM.hold = DM.back > 0.25; DM.ends = {}; dmRender(); } });
    bar.append(h("span", { class: "hint" }, "window"),
      h("span", { class: "seg small", id: "dm-win" }, ...DM_WINS.map(([w, label]) => h("button", { "data-w": String(w), onclick: () => { DM.win = w; dmRender(); } }, label))),
      slider,
      h("button", { class: "btn small", id: "dm-live", title: "follow the newest again", onclick: () => { DM.hold = false; DM.back = 0; DM.ends = {}; dmRender(); } }, "● Live"));
  }
  for (const b of $("#dm-win").children) b.classList.toggle("active", Number(b.dataset.w) === DM.win);
  const sl = $("#dm-back"), max = Math.max(0, Math.floor(dmSpanAll() - DM.win));
  sl.max = String(max); sl.disabled = max < 1;
  if (document.activeElement !== sl) sl.value = String(max - Math.min(DM.back, max));
  $("#dm-live").classList.toggle("primary", DM.hold);
  $("#dm-live").textContent = DM.hold ? `Live ↦ −${Math.round(DM.back)} s` : "● Live";
}
