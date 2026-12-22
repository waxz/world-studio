// The Control tab's Agreement card: every analysis that shares a number with another, side by side at the arm's pose now (the server's
// agreement action, worldstudio/agree.py). Equation against simulator (Load check, Disturb, Load test, Drive study against MuJoCo) and card
// against card (Load test scan against the Drive study, Tip feel against the Drive study), on the same inputs: the first rows say where the
// Drives card's what-ifs (the equations') differ from the actuator the simulator runs.
const AG = { res: null, busy: false, verify: localStorage.getItem("ws.ag.verify") !== "0", sig: "" };

function agBody(name) {
  const cfg = typeof hsConfig === "function" ? hsConfig(name) : null;
  if (!cfg) return null;
  const tf = typeof daBody === "function" && DA.last ? daBody(name) : {};
  const num = (x, d = 0) => (x === null || x === undefined || !Number.isFinite(+x) ? d : +x);
  return { rated: cfg.map((c) => c.rated ?? null), peak: cfg.map((c) => c.peak ?? null), jref: tf.jref || cfg.map((c) => num(c.armature)), stiffness: tf.stiffness || cfg.map((c) => num(c.kp)),
    friction: cfg.map((c) => num(c.friction)), ratio: cfg.map((c) => (c.ratio > 0 ? c.ratio : 1)),
    efficiency: cfg.map((c, i) => { const p = typeof driveParams === "function" ? driveParams(name, i) : {}; return p && p.efficiency > 0 ? p.efficiency : 1; }),
    drive_mass: cfg.map((c) => c.drive_mass), urdf_drive_mass: cfg.map((c) => c.urdf_drive_mass),
    accel: (typeof HS !== "undefined" && HS.des && HS.des.spec && HS.des.spec.dynamic && HS.des.spec.dynamic.accel) || 2, verify: AG.verify };
}

async function agRun() {
  const name = typeof mnRobotName === "function" ? mnRobotName() : null, body = name && agBody(name);
  if (!body) { toast("error", "no actuator for this robot: the checks need its drives"); return; }
  AG.busy = true; agDraw(true);
  try { const r = await act("agreement", body); if (r && r.rows) AG.res = r; }
  finally { AG.busy = false; agDraw(true); }
}

function agVal(v, unit) {
  if (v === null || v === undefined) return "–";
  const f = (x) => (x === null || x === undefined ? "–" : unit === "°" || unit === "N m" ? (+x).toFixed(3) : String(Number((+x).toPrecision(4))));
  return Array.isArray(v) ? `[${v.map(f).join(", ")}]` : f(v);
}

function agDraw(force) {
  const host = $("#ag-body");
  if (!host || S.tab !== "control") return;
  const sig = JSON.stringify([AG.busy, AG.verify, AG.res && AG.res.rows.length, AG.res && AG.res.agree]);
  if (!force && sig === AG.sig && host.firstChild) return;
  AG.sig = sig;
  const r = AG.res;
  const bar = h("div", { class: "row-actions" },
    h("button", { class: "btn small primary", disabled: AG.busy, onclick: agRun, title: "every pair at the arm's pose now, with the last push and the last path test" }, AG.busy ? "Checking…" : "Check agreement"),
    h("label", { class: "inline", title: "also build the robot in MuJoCo and check the Drive study's equations at this pose (a few seconds)" },
      h("input", { type: "checkbox", checked: AG.verify, onchange: (ev) => { AG.verify = ev.target.checked; localStorage.setItem("ws.ag.verify", AG.verify ? "1" : "0"); } }), " the Drive study against MuJoCo"),
    r ? h("span", { class: "pill " + (r.agree === r.checked ? "good" : "warn") }, `${r.agree} of ${r.checked} agree`) : null,
    r && r.skipped ? h("span", { class: "hint" }, `${r.skipped} not checked (see why)`) : null);
  const intro = h("div", { class: "hint" }, "Each analysis works one number out; where two cards work out the same one, or an equation has a simulator to measure it, they must agree. ",
    "The checks run at the arm's pose now, with the last push on the Disturb card and the last path on the Load test; run those first to include them.");
  if (!r) { host.replaceChildren(intro, bar); return; }
  let grp = null;
  const rows = [];
  for (const x of r.rows) {
    if (x.group !== grp) { grp = x.group; rows.push(h("tr", { class: "ag-grp" }, h("td", { colspan: "5" }, grp))); }
    const st = x.ok === null ? "skip" : x.ok ? "ok" : "bad";
    rows.push(h("tr", {},
      h("td", { class: "ag-st " + st, title: st === "skip" ? "not checked" : st === "ok" ? "agree" : "differ" }, st === "skip" ? "–" : st === "ok" ? "✓" : "✗"),
      h("td", {}, x.what, h("div", { class: "hint" }, `${x.a} ↔ ${x.b}`), x.note ? h("div", { class: "hint ag-note" }, x.note) : null),
      h("td", { class: "mono ag-d" }, x.diff === null || x.diff === undefined ? "–" : `${agVal(x.diff, x.unit)} ${x.unit}`),
      h("td", { class: "mono ag-v" }, agVal(x.a_val, x.unit)), h("td", { class: "mono ag-v" }, agVal(x.b_val, x.unit))));
  }
  host.replaceChildren(intro, bar,
    r.same_inputs ? null : h("div", { class: "hint warn" }, "The equations and the simulator are not given the same arm (see Inputs): their numbers cannot match until they are."),
    h("div", { class: "tscroll" }, h("table", { class: "t compact ag-tab" },
      h("tr", {}, ...[["", ""], ["what", "the number, the two cards (first ↔ second), and why it was not checked if so"], ["difference", "the largest difference between the two"], ["first", "the first card's value(s), per joint where there are several"], ["second", "the second card's"]].map(([t, tip]) => h("th", { title: tip }, t))), ...rows)),
    h("details", { class: "how" }, h("summary", {}, "What is checked against what"),
      h("p", {}, h("b", {}, "Equation against simulator. "), "The Load check's measured torque against gravity by the model (less a running push); the last Disturb push against the balance Tip feel solves (the drives' springs, gravity and the push); the Load test's path against the model torque (inverse dynamics with the rotors, damping, friction and the payload); the Drive study's numbers against the robot built in MuJoCo."),
      h("p", {}, h("b", {}, "Card against card. "), "The Load test scan's standing payload against the Drive study's at no acceleration, at the shared torque limit; Tip feel's tip mass and give against the Drive study's sweep at the same pose."),
      h("p", {}, h("b", {}, "Tolerances. "), "Torque: 0.05 N m or 3 % of the rated torque, plus the joint's dry friction where the arm stands still (friction can carry part of the load, so the drive's torque is anywhere in the model ± friction). A push: 0.1° or 3 %, plus friction / kp (friction stops a joint short). Payload: 0.01 kg. Card against card: the same number to rounding.")));
}
