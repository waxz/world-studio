// The charts: one dock that floats over the 3D view's lower edge, open from the top bar on any tab and beside any task (teleop, replay, a control law, your program).
//   Joints       every joint's torque as a share of its rated (or peak) torque, and a table of now / worst since Reset
//   Tool, Error, Difference   the tool against its target and planned path (cmplot.js draws them)
// With the mirror on, the mirrored robots too: the same joint in the same colour, dashed, and in the table a column each and the difference.
// It reads the data link's states (TP.states) and the limits of the Drives card, so it needs no task and no recording.
const JM = { open: localStorage.getItem("ws.jm.open") !== "0", win: +(localStorage.getItem("ws.jm.win") || 20), unit: localStorage.getItem("ws.jm.unit") || "rated",
  view: localStorage.getItem("ws.jm.view") || "joints", table: localStorage.getItem("ws.jm.table") !== "0", fold: localStorage.getItem("ws.jm.fold") === "1", max: {}, hide: new Set(), at: 0 };
const JM_DASH = ["", "5 3", "1.5 2.5", "8 3 1.5 3", "12 4", "3 6"];   // the robot shown, the mirrored ones
const JM_INK = ["#2563eb", "#dc2626", "#16a34a", "#d97706", "#7c3aed", "#0891b2", "#be185d", "#4d7c0f"];

function jmBuild() {
  const dock = $("#jm-panel");
  if (dock.dataset.built) return;
  dock.dataset.built = "1";
  const seg = (key, items) => h("span", { class: "seg small", id: "jm-" + key }, ...items.map(([v, t, tip]) => h("button", { "data-v": v, title: tip || "",
    onclick: () => { JM[key] = key === "win" ? +v : v; localStorage.setItem("ws.jm." + key, v); jmDraw(true); } }, t)));
  dock.append(
    h("div", { class: "dock-bar" }, h("b", {}, "Charts"),
      seg("view", [["joints", "Joints", "every joint's torque against its limits"], ["tool", "Tool", "the tool, its planned path and its target, per axis"],
        ["error", "Error", "how far the tool is from its target and from its planned path; in an impedance or force mode the force too"], ["gap", "Difference", "how far apart the mirrored robot's tool and this one's are"]]),
      seg("unit", [["rated", "% rated", "the torque as a share of the rated (continuous) torque"], ["peak", "% peak", "as a share of the peak torque"], ["nm", "N m", "the torque itself"]]),
      seg("win", [[10, "10 s"], [20, "20 s"], [60, "60 s"]]),
      h("span", { style: "flex:1" }),
      h("button", { class: "btn small ghost", id: "jm-tab", title: "show or hide the numbers beside the chart", onclick: () => { JM.table = !JM.table; localStorage.setItem("ws.jm.table", JM.table ? "1" : "0"); jmDraw(true); } }, "Table"),
      h("button", { class: "btn small ghost", title: "forget the worst torques seen and the tool's line, and start again", onclick: () => { JM.max = {}; CMP.rows = []; jmDraw(true); } }, "Reset"),
      h("button", { class: "btn small keep", id: "jm-fold", onclick: () => jmFold(!JM.fold) })),
    h("div", { class: "dock-body" }, h("div", { class: "dock-main" }, h("div", { class: "cmp-legend hidden", id: "jm-legend" }), h("div", { id: "jm-plot" }), h("div", { id: "cm-plot", class: "cm-plot" })),
      h("div", { class: "dock-side", id: "jm-side" }, h("table", { class: "t compact", id: "jm-table" }), h("div", { id: "cm-side" }))));
}

function jmFold(on) {   // only the bar stays, so the charts come back where they went
  JM.fold = on;
  localStorage.setItem("ws.jm.fold", on ? "1" : "0");
  $("#jm-panel").classList.toggle("folded", on);
  const b = $("#jm-fold");
  b.textContent = on ? "▴ Show" : "▾ Hide";
  b.title = on ? "show the charts" : "hide the charts: this bar stays (the chart button in the top bar takes the bar away too)";
  b.setAttribute("aria-expanded", on ? "false" : "true");
  if (!on) jmDraw(true);
}

function jmToggle(on) {
  JM.open = on === undefined ? !JM.open : on;
  localStorage.setItem("ws.jm.open", JM.open ? "1" : "0");
  jmBuild();
  $("#jm-panel").classList.toggle("hidden", !JM.open);
  $("#btn-jm").classList.toggle("active", JM.open);
  $("#btn-jm").setAttribute("aria-pressed", JM.open ? "true" : "false");
  if (JM.open) jmFold(false);
}
// the dock floats over the 3D view (whose size it never changes): what else sits at the view's lower edge moves up by its height
new ResizeObserver(() => { const d = $("#jm-panel"); document.documentElement.style.setProperty("--dock-h", d.offsetHeight && !d.classList.contains("folded") ? d.offsetHeight + 8 + "px" : "0px"); }).observe($("#jm-panel"));

// a table whose cells change in place (its buttons are not rebuilt under the pointer): rows of cells {t text, c class, tip, el: a node made once}
function jmFill(table, sig, head, rows) {
  if (table.dataset.sig !== sig) {
    table.dataset.sig = sig;
    table.replaceChildren(h("thead", {}, ...head()), h("tbody", {}, ...rows.map((r) => h("tr", {}, ...r.map((c) => h("td", {}, c.el ? c.el() : ""))))));
  }
  const tr = table.querySelectorAll("tbody tr");
  rows.forEach((r, i) => r.forEach((c, k) => { const td = tr[i].children[k];
    if (!c.el && td.textContent !== c.t) td.textContent = c.t;
    if (td.className !== (c.c || "")) td.className = c.c || "";
    if (td.title !== (c.tip || "")) td.title = c.tip || ""; }));
}

function jmDraw(force) {
  if (!JM.open || typeof st !== "function" || !st()) return;
  const now = performance.now();
  if (!force && now - JM.at < 250) return;
  JM.at = now;
  const r = typeof plotRobot === "function" ? plotRobot() : null;
  if (!r) return;
  const n = r.joints.length, others = Object.entries(TP.others || {});
  if (JM.view === "gap" && !others.length) JM.view = "joints";   // no mirrored robot: no difference (the choice is kept for the next time)
  const view = JM.view;
  for (const k of ["view", "unit", "win"]) $("#jm-" + k).querySelectorAll("button").forEach((b) => { const on = b.dataset.v === String(JM[k]); b.classList.toggle("active", on); b.setAttribute("aria-pressed", on ? "true" : "false"); });
  $("#jm-view [data-v=gap]").classList.toggle("hidden", !others.length);
  $("#jm-view [data-v=error]").textContent = { cartesian_impedance: "Error, force", force: "Force" }[CM.mode] || "Error";
  $("#jm-unit").classList.toggle("hidden", view !== "joints");
  $("#jm-tab").classList.toggle("active", JM.table);
  $("#jm-side").classList.toggle("hidden", !JM.table || ["tool", "gap"].includes(view));
  $("#jm-tab").classList.toggle("hidden", ["tool", "gap"].includes(view));
  $("#jm-plot").classList.toggle("hidden", view !== "joints"); $("#jm-table").classList.toggle("hidden", view !== "joints");
  $("#cm-plot").classList.toggle("hidden", view === "joints"); $("#cm-side").classList.toggle("hidden", view === "joints");
  // each robot on its own clock: 0 s is its newest state
  const bots = [[r.name, TP.states], ...others.map(([name, o]) => [name, o.rows])].map(([name, rows], k) => {
    const t1 = rows.length ? rows[rows.length - 1][0] : 0;
    return { name, rows, t1, data: rows.filter((s) => s[0] >= t1 - JM.win), dash: JM_DASH[k % JM_DASH.length], lim: typeof sfLimits === "function" ? sfLimits(name, n) : [] };
  });
  for (const b of bots) {   // the worst since Reset, whatever chart is shown
    if (!JM.max[b.name] || JM.max[b.name].length !== n) JM.max[b.name] = Array(n).fill(0);
    for (const s of b.data) for (let j = 0; j < n; j++) { const v = Math.abs(s[1 + 2 * n + j]); if (Number.isFinite(v) && v > JM.max[b.name][j]) JM.max[b.name][j] = v; }
  }
  if (JM.fold) { cmpSample(); return; }
  if (view !== "joints") { $("#jm-legend").classList.add("hidden"); cmpDraw(view); return; }
  if (!bots[0].rows.length) { $("#jm-plot").textContent = "waiting for the first state"; return; }
  const lim1 = (b, j) => { const L = b.lim[j] || {}; return JM.unit === "rated" ? (L.rated || L.torque) : JM.unit === "peak" ? (L.effort || L.torque) : 1; };
  const val = (b, s, j) => { const d = lim1(b, j), v = s[1 + 2 * n + j]; return d && Number.isFinite(v) ? Math.abs(v) / d * (JM.unit === "nm" ? 1 : 100) : NaN; };
  let top = JM.unit === "nm" ? 0 : 100;
  for (const b of bots) for (const s of b.data) for (let j = 0; j < n; j++) { const v = JM.hide.has(j) ? 0 : val(b, s, j); if (v > top) top = v; }
  top = JM.unit === "nm" ? Math.max(top * 1.1, 1) : Math.max(110, Math.ceil(top / 20) * 20);
  const W = Math.max(280, $("#jm-plot").clientWidth), H = 190, x0 = 38, x1 = W - 6, y0 = 8, y1 = H - 18, X = (ago) => x1 - ago / JM.win * (x1 - x0), Y = (v) => y1 - Math.min(v, top) / top * (y1 - y0);
  const mk = svgMk;
  const svg = mk("svg", { viewBox: `0 0 ${W} ${H}`, width: "100%", style: "display:block", role: "img", "aria-label": "every joint's torque over time" });
  const unit = JM.unit === "nm" ? " N m" : " %";
  [0, 0.5, 1].forEach((f) => { const v = top * f; svg.append(mk("line", { x1: x0, x2: x1, y1: Y(v), y2: Y(v), stroke: "currentColor", opacity: ".15" }), mk("text", { x: x0 - 3, y: Y(v) + 4, "text-anchor": "end", "font-size": 11, fill: "currentColor" }, Math.round(v) + (f === 1 ? unit.trim() : "")));
  });
  if (JM.unit !== "nm") svg.append(mk("line", { x1: x0, x2: x1, y1: Y(100), y2: Y(100), stroke: "currentColor", opacity: ".65" }), mk("text", { x: x1, y: Y(100) - 3, "text-anchor": "end", "font-size": 11, fill: "currentColor" }, "limit"));
  [0, 0.5, 1].forEach((f) => svg.append(mk("text", { x: x0 + f * (x1 - x0), y: H - 4, "text-anchor": f === 0 ? "start" : f === 1 ? "end" : "middle", "font-size": 11, fill: "currentColor" }, `${(-JM.win * (1 - f)).toFixed(0)} s`)));
  for (const b of [...bots].reverse()) {   // the robot shown on top
    const size = Math.max(1, Math.floor(b.data.length / 260));
    for (let j = 0; j < n; j++) {
      if (JM.hide.has(j)) continue;
      const pts = [];
      for (let i = 0; i < b.data.length; i += size) {   // of each few samples the largest: a short peak is not lost
        let at = b.data[i], v = NaN;
        for (let k = i; k < Math.min(i + size, b.data.length); k++) { const x = val(b, b.data[k], j); if (Number.isFinite(x) && !(v >= x)) { v = x; at = b.data[k]; } }
        if (Number.isFinite(v)) pts.push(`${X(b.t1 - at[0]).toFixed(1)},${Y(v).toFixed(1)}`);
      }
      if (pts.length > 1) svg.append(mk("polyline", { points: pts.join(" "), fill: "none", stroke: JM_INK[j % JM_INK.length], "stroke-width": 1.5, "stroke-dasharray": b.dash }));
    }
  }
  const many = bots.length > 1;
  $("#jm-legend").classList.toggle("hidden", !many);
  if (many) $("#jm-legend").replaceChildren(...bots.map((b) => h("span", {}, cmpKey(mk, "currentColor", b.dash), b.name)));
  $("#jm-plot").replaceChildren(svg);
  if (JM.table) jmTable(r, bots, n);
}

function jmTable(r, bots, n) {   // now and the worst since Reset: one robot against both limits; with mirrored ones a column each and the difference
  const many = bots.length > 1, rest = bots.slice(1);
  const share = (v, d) => (d && Number.isFinite(v) ? Math.abs(v) / d : null), pct = (f) => (f === null ? "–" : `${Math.round(f * 100)} %`);
  const cls = (f) => "mono" + (f === null ? "" : f > 1 ? " sf-bad" : f > 0.8 ? " sf-warn" : " sf-ok");
  const fix = (v, d = 2) => (v === null || v === undefined || !Number.isFinite(v) ? "–" : (Math.abs(v) < 0.5 * 10 ** -d ? 0 : v).toFixed(d));
  const gap = (a, b, d = 2) => (Number.isFinite(a) && Number.isFinite(b) ? `${b - a >= 0.5 * 10 ** -d ? "+" : ""}${fix(b - a, d)}` : "–");
  const dot = (jn, j) => () => h("button", { class: "jm-dot", style: `color:${JM_INK[j % JM_INK.length]}`, "aria-pressed": String(!JM.hide.has(j)), "aria-label": `${jn} in the chart`,
    title: JM.hide.has(j) ? `show ${jn} in the chart` : `hide ${jn} in the chart`, onclick: () => { JM.hide.has(j) ? JM.hide.delete(j) : JM.hide.add(j); jmDraw(true); } }, `${JM.hide.has(j) ? "○" : "●"} ${jn.replace(/_joint$/, "")}`);
  const L = (b, j) => b.lim[j] || {}, tau = (b, j) => { const s = b.rows[b.rows.length - 1]; return s ? s[1 + 2 * n + j] : NaN; }, mx = (b, j) => (b.rows.length ? JM.max[b.name][j] : NaN);
  const peak = JM.unit === "peak", lim = (b, j) => (peak ? L(b, j).effort : L(b, j).rated);
  const tip = (b, j, v) => `${fix(v)} N m: ${pct(share(v, L(b, j).rated))} of rated, ${pct(share(v, L(b, j).effort))} of peak`;
  const both = (b, j, v) => ({ t: `${fix(v)} · ${pct(share(v, lim(b, j)))}`, c: cls(share(v, lim(b, j))), tip: tip(b, j, v) });
  const rows = r.joints.map((jn, j) => [{ el: dot(jn, j) }, ...(many
    ? [...bots.map((b) => both(b, j, tau(b, j))), ...rest.map((b) => ({ t: gap(tau(bots[0], j), mrSign(bots[0].name, b.name, j) * tau(b, j)), c: "mono", tip: mrSign(bots[0].name, b.name, j) < 0 ? `${b.name}'s ${jn} turns the other way: its sign is turned for the difference` : "" })), ...bots.map((b) => both(b, j, mx(b, j)))]
    : [tau, mx].flatMap((f) => { const v = f(bots[0], j), a = share(v, L(bots[0], j).rated), p = share(v, L(bots[0], j).effort); return [{ t: fix(v), c: "mono" }, { t: pct(a), c: cls(a) }, { t: pct(p), c: cls(p) }]; }))]);
  const extra = many ? mirrorRows(bots.map((b) => b.name)) : [];
  for (const [label, v, d, u, why, more] of extra) rows.push([{ t: label, tip: why }, ...v.map((x, i) => ({ t: x === null || x === undefined ? "–" : `${fix(x, d)} ${u}${more ? more[i] : ""}`, c: "mono" })),
    ...v.slice(1).map((x) => ({ t: [v[0], x].some((y) => y === null || y === undefined) ? "–" : gap(v[0], x, d), c: "mono" })), ...bots.map(() => ({ t: "" }))]);
  const of = `N m · % of ${peak ? "peak" : "rated"}`, bot = (b) => h("th", { class: "bot", title: b.name }, b.name);
  const head = () => (many ? [h("tr", {}, h("th", {}), h("th", { class: "grp", colspan: bots.length }, `now: ${of}`), h("th", { class: "grp", colspan: rest.length, title: `each robot less ${bots[0].name}, N m` }, "difference"), h("th", { class: "grp", colspan: bots.length, title: "the largest since Reset" }, "worst")),
    h("tr", {}, h("th", {}, "joint"), ...bots.map(bot), ...rest.map((b) => h("th", { class: "bot", title: `${b.name} less ${bots[0].name}, N m` }, rest.length > 1 ? b.name : "N m")), ...bots.map(bot))]
    : [h("tr", {}, h("th", {}, "joint"), h("th", {}, "now N m"), h("th", {}, "of rated"), h("th", {}, "of peak"), h("th", { title: "the largest since Reset" }, "worst N m"), h("th", {}, "of rated"), h("th", {}, "of peak"))]);
  jmFill($("#jm-table"), JSON.stringify([bots.map((b) => b.name), r.joints, [...JM.hide], peak, extra.map((x) => x[0])]), head, rows);
}

document.addEventListener("DOMContentLoaded", () => {
  $("#btn-jm").onclick = () => jmToggle();
  jmBuild();
  jmFold(JM.fold);
  $("#jm-panel").classList.toggle("hidden", !JM.open);
  $("#btn-jm").classList.toggle("active", JM.open);
  setInterval(() => jmDraw(false), 250);
});
