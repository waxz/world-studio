"use strict";
// Monitor: a safety check of the selected recording (its slice): the command and the feedback of every joint against the
// robot's limits (the URDF's, the actuator's effort), the tracking error, the command's own speed. A check of what was
// recorded (a simulator run predicts a robot's, it does not certify it).

const SF_KEY = "ws.safety";
const SF_DEFAULT = { pos: 5, vel: 90, tau: 80, err: 3 };  // margin to a position limit, % of its range; speed and torque, % of the limit; tracking error, ° (mm)
const SF = { th: { ...SF_DEFAULT, ...(JSON.parse(localStorage.getItem(SF_KEY) || "null") || {}) }, sig: "" };

const SF_RANK = { na: 0, ok: 1, warn: 2, bad: 3 };
const sfWorst = (...a) => a.reduce((m, x) => (SF_RANK[x] > SF_RANK[m] ? x : m), "na");

// the report of a recording: d (monitor_data's arrays), lim [{lower, upper, effort, velocity, real}] per joint, th, range [t0, t1] in x, pr [prismatic]
function safetyReport(d, lim, th, range, pr) {
  const n = d.x.length, J = d.joints.length, out = { joints: [], issues: [], samples: 0, range };
  const ix = [];
  for (let k = 0; k < n; k++) if (d.x[k] >= range[0] - 1e-9 && d.x[k] <= range[1] + 1e-9) ix.push(k);
  out.samples = ix.length;
  const num = (v) => (typeof v === "number" && Number.isFinite(v) ? v : null);
  const level = (frac, warnAt) => (frac === null ? "na" : frac >= 1 ? "bad" : frac >= warnAt ? "warn" : "ok");
  for (let j = 0; j < J; j++) {
    const L = lim[j] || {}, u = pr[j] ? 1000 : 180 / Math.PI;  // display units: mm or °
    const r = { name: d.joints[j], unit: pr[j] ? "mm" : "°", u, q: [Infinity, -Infinity], c: [Infinity, -Infinity], v: 0, cv: 0, tau: 0, ff: 0, err: 0, rms: 0, ne: 0, tauKnown: false, ffKnown: false };
    let prevC = null, prevT = null;
    const when = {};
    const note = (key, k, val) => { if (!(key in when)) when[key] = { x: d.x[k], val }; };
    const check = (key, frac, warnAt, k) => { const lv = level(frac, warnAt); if (lv === "warn" || lv === "bad") note(key + ":" + lv, k, frac); };
    for (const k of ix) {
      const q = num(d.q[k]?.[j]), c = num(d.q_cmd[k]?.[j]), dq = num(d.dq[k]?.[j]), dc = num(d.dq_cmd[k]?.[j]), tau = num(d.tau[k]?.[j]), ff = num(d.tau_ff[k]?.[j]);
      if (q !== null) { r.q = [Math.min(r.q[0], q), Math.max(r.q[1], q)]; }
      if (c !== null) {
        r.c = [Math.min(r.c[0], c), Math.max(r.c[1], c)];
        if (prevC !== null && d.x[k] - prevT > 1e-6) { const s = Math.abs(c - prevC) / (d.x[k] - prevT); if (s > r.cv) r.cv = s; if (L.velocity) check("cv", s / L.velocity, th.vel / 100, k); }
        prevC = c; prevT = d.x[k];
      }
      if (dc !== null && Math.abs(dc) > r.cv) r.cv = Math.abs(dc);
      if (dq !== null) { r.v = Math.max(r.v, Math.abs(dq)); if (L.velocity) check("v", Math.abs(dq) / L.velocity, th.vel / 100, k); }
      if (tau !== null) { r.tauKnown = true; r.tau = Math.max(r.tau, Math.abs(tau)); if (L.torque) check("tau", Math.abs(tau) / L.torque, th.tau / 100, k); }
      if (ff !== null) { r.ffKnown = true; r.ff = Math.max(r.ff, Math.abs(ff)); if (L.torque) check("ff", Math.abs(ff) / L.torque, th.tau / 100, k); }
      if (q !== null && c !== null) { const e = Math.abs(c - q); r.err = Math.max(r.err, e); r.rms += e * e; r.ne++; if (e * u > th.err) note("err:warn", k, e * u / th.err); }
      if (L.real) {
        const span = L.upper - L.lower;
        if (q !== null) { const m = Math.min(q - L.lower, L.upper - q); if (m < 0) note("q:bad", k, m); else if (m < span * th.pos / 100) note("q:warn", k, m); }
        if (c !== null) { const m = Math.min(c - L.lower, L.upper - c); if (m < 0) note("c:bad", k, m); else if (m < span * th.pos / 100) note("c:warn", k, m); }
      }
    }
    r.rms = r.ne ? Math.sqrt(r.rms / r.ne) : 0;
    const marg = (lo, hi) => (!L.real || !Number.isFinite(lo) ? null : Math.min(lo - L.lower, L.upper - hi));
    r.qMargin = marg(r.q[0], r.q[1]); r.cMargin = marg(r.c[0], r.c[1]);
    const span = L.real ? L.upper - L.lower : null;
    const posLv = (m) => (m === null ? "na" : m < 0 ? "bad" : m < span * th.pos / 100 ? "warn" : "ok");
    r.st = {
      cpos: posLv(r.cMargin), cvel: L.velocity ? level(r.cv / L.velocity, th.vel / 100) : "na", cff: r.ffKnown && L.torque ? level(r.ff / L.torque, th.tau / 100) : "na",
      qpos: posLv(r.qMargin), qvel: L.velocity ? level(r.v / L.velocity, th.vel / 100) : "na", qtau: r.tauKnown && L.torque ? level(r.tau / L.torque, th.tau / 100) : "na",
      err: r.ne ? (r.err * u > th.err * 2 ? "bad" : r.err * u > th.err ? "warn" : "ok") : "na",
    };
    r.lim = L;
    for (const [key, w] of Object.entries(when)) {
      const [what, lv] = key.split(":");
      const text = { q: "position past or near its limit", c: "commanded position past or near its limit", v: "speed near or over its limit", cv: "commanded speed near or over the limit",
        tau: "torque near or over the rated limit", ff: "feed-forward torque near or over the rated limit", err: "tracking error over the threshold" }[what];
      out.issues.push({ joint: j, name: r.name, level: lv, what: text, x: w.x });
    }
    out.joints.push(r);
  }
  out.issues.sort((a, b) => SF_RANK[b.level] - SF_RANK[a.level] || a.x - b.x);
  const all = out.joints.flatMap((r) => Object.values(r.st));
  out.verdict = all.includes("bad") ? "bad" : all.includes("warn") ? "warn" : all.every((x) => x === "na") ? "na" : "ok";
  return out;
}

// the drives a joint has: the actuator file's motor data, and the Control tab's what-if values on top (DRV.over[robot][joint])
const DRV = { over: JSON.parse(localStorage.getItem("ws.drive") || "{}") };
const DRIVE_KEYS = ["motor_peak", "motor_rated", "current", "ratio", "efficiency"];
function driveParams(name, j) {
  const R = robotCard(name), a = (R && R.actuator && R.actuator.joints && R.actuator.joints[j]) || {}, o = (DRV.over[name] || {})[j] || {};
  const p = {};
  for (const k of DRIVE_KEYS) p[k] = k in o ? o[k] : Number.isFinite(a[k]) ? a[k] : null;
  p.changed = DRIVE_KEYS.filter((k) => k in o && o[k] !== (Number.isFinite(a[k]) ? a[k] : null));
  // the motor's two ratings through the gearing: peak = motor peak x current x ratio x efficiency, rated = motor rated x ratio x efficiency
  // (current and efficiency count 1 where not given); with no motor data the file's own output limits are shown (not editable here)
  const eff = p.efficiency ?? 1;
  p.peak = p.motor_peak > 0 && p.ratio > 0 ? p.motor_peak * (p.current ?? 1) * p.ratio * eff : Number.isFinite(a.effort_limit) ? a.effort_limit : null;
  p.rated = p.motor_rated > 0 && p.ratio > 0 ? p.motor_rated * p.ratio * eff : Number.isFinite(a.rated_torque) ? a.rated_torque : null;
  p.fromMotor = p.motor_peak > 0 && p.ratio > 0;
  return p;
}

function sfLimits(name, n) {
  const R = robotCard(name), A = (R && R.actuator && R.actuator.joints) || [];
  return Array.from({ length: n }, (_, i) => {
    const j = R && R.joints[i], a = A[i] || {}, dp = driveParams(name, i), what = dp.changed.length > 0 && dp.fromMotor;
    const eff = what ? dp.peak : Number.isFinite(a.effort_limit) && a.effort_limit > 0 ? a.effort_limit : j && j.effort > 0 ? j.effort : null;
    const vel = j && j.velocity > 0 ? j.velocity : null;
    const rated = what ? dp.rated : Number.isFinite(a.rated_torque) && a.rated_torque > 0 ? a.rated_torque : null;
    // effort: the peak the drive gives; rated: its continuous torque; torque: what the torque checks compare with (the rated one where known)
    return { lower: j ? j.lower : null, upper: j ? j.upper : null, real: !!j && !j.placeholder && Number.isFinite(j.lower) && Number.isFinite(j.upper), effort: eff, rated, torque: rated || eff, velocity: vel };
  });
}

function renderSafety() {
  const box = $("#rp-safety"), d = MN.data, x = mnRec();
  if (!box) return;
  if (!d || !x) { box.replaceChildren(); box.dataset.sig = ""; return; }
  const range = x.slice || [d.x[0], d.x[d.x.length - 1]];
  const sig = [x.id, d.x.length, range.join(), JSON.stringify(SF.th), mnRobotName()].join("|");
  if (box.dataset.sig === sig) return;
  box.dataset.sig = sig;
  const R = st().teleop.robots.find((r) => r.name === mnRobotName());
  const pr = R ? R.prismatic : d.joints.map(() => false);
  const rep = safetyReport(d, sfLimits(mnRobotName(), d.joints.length), SF.th, range, pr);
  const word = { ok: "within limits", warn: "close to limits: check", bad: "over a limit: not safe as recorded", na: "nothing to check" };
  const f = (v, u, dg) => (v === null || v === undefined || !Number.isFinite(v) ? "–" : (v * u).toFixed(dg));
  const pct = (v, lim) => (lim && Number.isFinite(v) ? `${Math.round((v / lim) * 100)} %` : "–");
  const cell = (lv, txt, title) => h("td", { class: "sf-" + lv, title: title || "" }, txt);
  const th = (key, label, unit, step) => h("label", { class: "sf-th", title: label }, label + " ", h("input", { class: "num tiny", type: "number", step: String(step), min: "0", value: String(SF.th[key]),
    onchange: (e) => { SF.th[key] = Math.max(0, +e.target.value || 0); localStorage.setItem(SF_KEY, JSON.stringify(SF.th)); box.dataset.sig = ""; renderSafety(); } }), " " + unit);
  const rows = rep.joints.map((r, i) => {
    const L = r.lim, u = r.u;
    const marg = (m) => (m === null ? "no limit" : `${m < 0 ? "over by " : ""}${Math.abs(m * u).toFixed(1)} ${r.unit}`);
    return h("tr", { class: "sf-row", onclick: () => zoomJoint(i), title: "a closer look" }, h("td", {}, r.name),
      cell(r.st.cpos, f(r.c[0], u, 1) + " … " + f(r.c[1], u, 1), "commanded range; margin to the nearest limit: " + marg(r.cMargin)),
      cell(r.st.cvel, pct(r.cv, L.velocity), `commanded speed peak ${f(r.cv, u, 1)} ${r.unit}/s of ${f(L.velocity, u, 0)}`),
      cell(r.st.cff, r.ffKnown ? pct(r.ff, L.torque) : "–", `feed-forward torque max ${r.ff.toFixed(2)} N m of the ${L.rated ? "rated" : "peak"} torque ${L.torque ? +L.torque.toFixed(2) : "–"}`),
      cell(r.st.qpos, f(r.q[0], u, 1) + " … " + f(r.q[1], u, 1), "measured range; margin to the nearest limit: " + marg(r.qMargin)),
      cell(r.st.qvel, pct(r.v, L.velocity), `speed peak ${f(r.v, u, 1)} ${r.unit}/s of ${f(L.velocity, u, 0)}`),
      cell(r.st.qtau, r.tauKnown ? pct(r.tau, L.torque) : "no torque", `max torque ${r.tau.toFixed(2)} N m of the ${L.rated ? "rated (continuous)" : "peak"} torque ${L.torque ? +L.torque.toFixed(2) : "–"}${L.rated && L.effort ? `; the peak limit is ${+L.effort.toFixed(2)} (${pct(r.tau, L.effort)})` : ""}`),
      cell(r.st.err, `${f(r.err, u, 2)} / ${f(r.rms, u, 2)}`, `peak / rms of command − measured, ${r.unit}`));
  });
  const issues = rep.issues.slice(0, 14).map((s) => h("div", { class: "sf-issue sf-" + s.level, onclick: () => setSlice(Math.max(0, s.x - 0.5), s.x + 0.5), title: "slice 1 s around it" },
    h("b", {}, s.level === "bad" ? "✕" : "!"), ` ${s.name}: ${s.what} at ${s.x.toFixed(2)} s`));
  box.replaceChildren(
    h("div", { class: "section-title" }, "Safety check ", h("span", { class: "hint" }, `${rep.samples} samples, ${(range[1] - range[0]).toFixed(2)} s: the command and the feedback against the robot's limits (set a slice to check a part)`)),
    h("div", { class: "sf-verdict sf-" + rep.verdict }, h("b", {}, { ok: "✔", warn: "!", bad: "✕", na: "–" }[rep.verdict]), " " + word[rep.verdict]),
    h("div", { class: "row-actions sf-ths" }, th("pos", "position margin", "% of range", 1), th("vel", "speed", "% of limit", 5), th("tau", "torque", "% of rated", 5), th("err", "tracking error", rep.joints.some((r) => r.unit === "mm") ? "° / mm" : "°", 0.5)),
    h("div", { class: "tscroll" }, h("table", { class: "t sf-t" },
      h("tr", {}, h("th", {}), h("th", { colspan: 3 }, "command"), h("th", { colspan: 3 }, "feedback"), h("th", {}, "tracking")),
      h("tr", {}, h("th", {}, "joint"), h("th", {}, "range"), h("th", {}, "speed"), h("th", { title: "the feed-forward torque, max, against the rated torque" }, "ff torque"), h("th", {}, "range"), h("th", {}, "speed"), h("th", { title: "the measured torque, max, against the rated (continuous) torque where the actuator has one" }, "max torque"), h("th", {}, "peak / rms")),
      ...rows)),
    ...(issues.length ? [h("div", { class: "hint" }, "first time at each limit (click: slice around it)"), ...issues] : []),
    h("div", { class: "hint" }, "Limits: the URDF's joint range and speed; torque against the actuator's rated (continuous) torque where it has one, else its effort limit, else the URDF's. A full-turn placeholder range is not checked. This checks the recorded run: a simulator run predicts what a robot will do, it does not certify it."));
}

// ---- live: the plots' newest samples against the limits (the Live window, the Control tab's table) ----
const liveLv = (frac, warnAt) => (frac === null || !Number.isFinite(frac) ? "na" : frac >= 1 ? "bad" : frac >= warnAt ? "warn" : "ok");

// the torque the drive is asked for, at each command of the window: kp (q* - q) + kd (dq* - dq) + feed-forward, the state taken at the
// command's time (the actuator's gains: an implicit actuator's are fixed). null: no gains known.
function liveDemand(name, n, j, t0) {
  const R = typeof robotCard === "function" ? robotCard(name) : null, a = R && R.actuator && R.actuator.joints && R.actuator.joints[j];
  if (!a || !Number.isFinite(a.kp) || !Number.isFinite(a.kd)) return null;
  const S = TP.states, C = TP.cmds, out = [];
  if (!S.length) return null;
  let k = 0;
  for (let i = firstAt(C, t0); i < C.length; i++) {
    const t = C[i][0];
    while (k + 1 < S.length && S[k + 1][0] <= t) k++;
    const q = S[k][1 + j], dq = S[k][1 + n + j], qc = C[i][1 + j], dc = C[i][1 + n + j], ff = C[i][1 + 2 * n + j];
    if (![q, qc].every(Number.isFinite)) continue;
    out.push([t, a.kp * (qc - q) + a.kd * ((Number.isFinite(dc) ? dc : 0) - (Number.isFinite(dq) ? dq : 0)) + (Number.isFinite(ff) ? ff : 0)]);
  }
  return out;
}

// the state of a joint over the samples from t0: torque against the rated (else the peak) torque, speed, the margin to a position limit
function liveStatus(n, j, t0, L) {
  const th = SF.th, r = { tau: 0, vel: 0, margin: null, tauK: false };
  for (let i = firstAt(TP.states, t0); i < TP.states.length; i++) {
    const row = TP.states[i], q = row[1 + j], dq = row[1 + n + j], tau = row[1 + 2 * n + j];
    if (Number.isFinite(tau)) { r.tauK = true; r.tau = Math.max(r.tau, Math.abs(tau)); }
    if (Number.isFinite(dq)) r.vel = Math.max(r.vel, Math.abs(dq));
    if (L.real && Number.isFinite(q)) { const m = Math.min(q - L.lower, L.upper - q) / (L.upper - L.lower); r.margin = r.margin === null ? m : Math.min(r.margin, m); }
  }
  r.tauFrac = r.tauK && L.torque ? r.tau / L.torque : null;
  r.peakFrac = r.tauK && L.effort ? r.tau / L.effort : null;
  r.velFrac = L.velocity ? r.vel / L.velocity : null;
  r.st = { tau: liveLv(r.tauFrac, th.tau / 100), vel: liveLv(r.velFrac, th.vel / 100),
    pos: r.margin === null ? "na" : r.margin <= 0 ? "bad" : r.margin * 100 <= th.pos ? "warn" : "ok" };
  r.worst = sfWorst(r.st.tau, r.st.vel, r.st.pos);
  return r;
}
