// The joint monitor: a floating panel, open from the top bar on any tab and beside any task (teleop, replay, a control law, your own program).
// The torque of every joint as a share of its rated (or peak) torque, over the last seconds, and a table of now / worst since Reset.
// It reads the data link's states (TP.states) and the limits of the Drives card, so it needs no task and no recording.
const JM = { open: localStorage.getItem("ws.jm.open") === "1", win: +(localStorage.getItem("ws.jm.win") || 20), unit: localStorage.getItem("ws.jm.unit") || "rated", max: [], robot: "", at: 0 };
const JM_INK = ["#2563eb", "#dc2626", "#16a34a", "#d97706", "#7c3aed", "#0891b2", "#be185d", "#4d7c0f"];

function jmBuild() {
  if ($("#jm-panel")) return;
  const seg = (key, items) => h("span", { class: "seg small", id: "jm-" + key }, ...items.map(([v, t, tip]) => h("button", { "data-v": v, title: tip || "",
    onclick: () => { JM[key] = key === "win" ? +v : v; localStorage.setItem("ws.jm." + key, v); jmDraw(true); } }, t)));
  document.body.appendChild(h("div", { id: "jm-panel", class: "dbg-panel jm-panel hidden" },
    h("div", { class: "dbg-bar" }, h("b", {}, "Joint monitor"), h("span", { class: "hint", id: "jm-robot" }),
      h("span", { style: "flex:1" }),
      seg("unit", [["rated", "% rated", "the torque as a share of the rated (continuous) torque"], ["peak", "% peak", "as a share of the peak torque"], ["nm", "N m", "the torque itself"]]),
      seg("win", [[10, "10 s"], [20, "20 s"], [60, "60 s"]]),
      h("button", { class: "btn small", title: "forget the worst torque seen", onclick: () => { JM.max = []; jmDraw(true); } }, "Reset"),
      h("button", { class: "btn small ghost", title: "close", onclick: () => jmToggle(false) }, "×")),
    h("div", { class: "jm-body" }, h("div", { id: "jm-plot" }), h("table", { class: "t compact", id: "jm-table" }))));
}

function jmToggle(on) {
  JM.open = on === undefined ? !JM.open : on;
  localStorage.setItem("ws.jm.open", JM.open ? "1" : "0");
  jmBuild();
  $("#jm-panel").classList.toggle("hidden", !JM.open);
  $("#btn-jm").classList.toggle("active", JM.open);
  if (JM.open) jmDraw(true);
}

function jmDraw(force) {
  if (!JM.open || typeof st !== "function" || !st()) return;
  const now = performance.now();
  if (!force && now - JM.at < 250) return;
  JM.at = now;
  const r = typeof plotRobot === "function" ? plotRobot() : null;
  if (!r) return;
  const n = r.joints.length, rows = TP.states, lim = typeof sfLimits === "function" ? sfLimits(r.name, n) : [];
  if (JM.robot !== r.name || JM.max.length !== n) { JM.robot = r.name; JM.max = Array(n).fill(0); }
  $("#jm-robot").textContent = r.name;
  for (const k of ["unit", "win"]) $("#jm-" + k).querySelectorAll("button").forEach((b) => b.classList.toggle("active", b.dataset.v === String(JM[k])));
  if (!rows.length) { $("#jm-plot").textContent = "waiting for the first state"; return; }
  const t1 = rows[rows.length - 1][0], t0 = t1 - JM.win, data = rows.filter((s) => s[0] >= t0);
  const lim1 = (j) => { const L = lim[j] || {}; return JM.unit === "rated" ? (L.rated || L.torque) : JM.unit === "peak" ? (L.effort || L.torque) : 1; };
  const val = (s, j) => { const d = lim1(j), v = s[1 + 2 * n + j]; return d && Number.isFinite(v) ? Math.abs(v) / d * (JM.unit === "nm" ? 1 : 100) : NaN; };
  let top = JM.unit === "nm" ? 0 : 100;
  data.forEach((s) => { for (let j = 0; j < n; j++) { const v = val(s, j); if (v > top) top = v; } });
  top = JM.unit === "nm" ? Math.max(top * 1.1, 1) : Math.max(110, Math.ceil(top / 20) * 20);
  const W = 440, H = 160, x0 = 34, x1 = W - 6, y0 = 8, y1 = H - 18, X = (t) => x0 + (t - t0) / JM.win * (x1 - x0), Y = (v) => y1 - Math.min(v, top) / top * (y1 - y0);
  const ns = "http://www.w3.org/2000/svg", mk = (tag, a, text) => { const e = document.createElementNS(ns, tag); for (const k in a) e.setAttribute(k, a[k]); if (text) e.textContent = text; return e; };
  const svg = mk("svg", { viewBox: `0 0 ${W} ${H}`, width: "100%", style: "display:block" });
  const unit = JM.unit === "nm" ? " N m" : " %";
  [0, 0.5, 1].forEach((f) => { const v = top * f; svg.append(mk("line", { x1: x0, x2: x1, y1: Y(v), y2: Y(v), stroke: "currentColor", opacity: ".15" }), mk("text", { x: x0 - 3, y: Y(v) + 3, "text-anchor": "end", "font-size": 9, fill: "currentColor" }, Math.round(v) + (f === 1 ? unit.trim() : "")));
  });
  if (JM.unit !== "nm") svg.append(mk("line", { x1: x0, x2: x1, y1: Y(100), y2: Y(100), stroke: "#dc2626", "stroke-dasharray": "4 3" }), mk("text", { x: x1, y: Y(100) - 2, "text-anchor": "end", "font-size": 9, fill: "#dc2626" }, "limit"));
  [0, 0.5, 1].forEach((f) => svg.append(mk("text", { x: x0 + f * (x1 - x0), y: H - 4, "text-anchor": f === 0 ? "start" : f === 1 ? "end" : "middle", "font-size": 9, fill: "currentColor" }, `${(-JM.win * (1 - f)).toFixed(0)} s`)));
  const step = Math.max(1, Math.floor(data.length / 220));
  for (let j = 0; j < n; j++) {
    const pts = [];
    for (let i = 0; i < data.length; i += step) { const v = val(data[i], j); if (Number.isFinite(v)) pts.push(`${X(data[i][0]).toFixed(1)},${Y(v).toFixed(1)}`); }
    if (pts.length > 1) svg.append(mk("polyline", { points: pts.join(" "), fill: "none", stroke: JM_INK[j % JM_INK.length], "stroke-width": 1.5 }));
  }
  $("#jm-plot").replaceChildren(svg);
  // the table: now and the worst since Reset, against the rated and the peak torque
  const last = rows[rows.length - 1], pct = (v, d) => (d && Number.isFinite(v) ? `${Math.round(Math.abs(v) / d * 100)} %` : "–");
  const cls = (v, d) => { const f = d && Number.isFinite(v) ? Math.abs(v) / d : null; return "mono" + (f === null ? "" : f > 1 ? " sf-bad" : f > 0.8 ? " sf-warn" : " sf-ok"); };
  data.forEach((s) => { for (let j = 0; j < n; j++) { const v = Math.abs(s[1 + 2 * n + j]); if (Number.isFinite(v) && v > JM.max[j]) JM.max[j] = v; } });
  $("#jm-table").replaceChildren(
    h("tr", {}, h("th", {}), h("th", {}, "joint"), h("th", {}, "now N m"), h("th", {}, "of rated"), h("th", {}, "of peak"), h("th", {}, "worst N m"), h("th", {}, "of rated"), h("th", {}, "of peak")),
    ...r.joints.map((jn, j) => { const L = lim[j] || {}, tau = last[1 + 2 * n + j], mx = JM.max[j];
      return h("tr", {}, h("td", {}, h("span", { style: `color:${JM_INK[j % JM_INK.length]}` }, "●")), h("td", { title: jn }, jn.replace(/_joint$/, "")),
        h("td", { class: "mono" }, Number.isFinite(tau) ? tau.toFixed(2) : "–"), h("td", { class: cls(tau, L.rated) }, pct(tau, L.rated)), h("td", { class: cls(tau, L.effort) }, pct(tau, L.effort)),
        h("td", { class: "mono" }, mx ? mx.toFixed(2) : "–"), h("td", { class: cls(mx, L.rated) }, pct(mx, L.rated)), h("td", { class: cls(mx, L.effort) }, pct(mx, L.effort))); }));
}

document.addEventListener("DOMContentLoaded", () => {
  $("#btn-jm").onclick = () => jmToggle();
  jmBuild();
  if (JM.open) jmToggle(true);
  setInterval(() => jmDraw(false), 250);
});
