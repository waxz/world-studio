// The Control tab's teleop panel: one place to start and stop teleop and to choose how the end-effector meets the world.
//   Position   the planner's motion with the config's gains (the default)
//   Joint MIT  your kp, kd and torque per joint: the drive's own command
//   Impedance  a spring and damper on the end-effector
//   Force      a wrench along chosen axes
// A mode starts a compliance task on the controller (robotnode/control/compliance.py); edits change the running one in place.
// Uses app.js's helpers and tasks.js's state.

const CM = {
  mode: "position", until: 0, timer: null, help: false,
  kp_scale: 1, kd_scale: 1, gravity: true, ramp: 0.5, max_force: 30, max_torque: 3, joint_damping: 1,
  stiffness: [300, 300, 300, 3, 3, 3], damping: [40, 40, 40, 0.3, 0.3, 0.3], wrench: [0, 0, 0, 0, 0, 0], axes: ["z"], frame: "base",
  jkp: {}, jkd: {}, jtau: {}, law: {}, tabsSig: "",
};
const CM_DEFAULT = JSON.stringify({ stiffness: CM.stiffness, damping: CM.damping, wrench: CM.wrench });
const CM_AX = ["x", "y", "z", "rx", "ry", "rz"];
const CM_MODES = {
  position: { label: "Position", tip: "the planner's motion with the config's gains",
    how: "The arm follows the target stiffly with the gains in the config. Use it for ordinary moves. Nothing here to set." },
  joint: { label: "Joint MIT", tip: "per joint: tau = kp (q* - q) + kd (dq* - dq) + tau_ff",
    how: "Every joint gets the drive's own command: torque = kp × (target − angle) + kd × (target speed − speed) + τff. kp × and kd × scale the config's gains: 0.5 is a softer arm, 2 a stiffer one. Gravity feed-forward stops the arm sagging when kp is low. Fill all the kp (or kd) boxes to replace the scale with your own numbers; τff adds a torque to the joint." },
  cartesian_impedance: { label: "Impedance", tip: "the tool a spring and damper to the target pose",
    how: "The tool behaves like a spring and damper pulled toward the target: push it and it gives way, let go and it returns. Stiffness is the pull per metre of error: 300 N/m is 3 N per centimetre. Damping is the resistance to speed: too low and it rings, too high (with the drive's delay) and it buzzes. Rotations are N·m per radian: keep them small on a light wrist." },
  force: { label: "Force", tip: "a wrench along chosen axes, the others held",
    how: "Tick the force axes (usually z), then enter the force there (N, or N·m for rotations; base or tool frame). On a force axis the spring is off: the tool moves at speed = force ÷ damping (4 N ÷ 40 N·s/m = 0.1 m/s) until it meets something, then presses with that force. The other axes stay held by the impedance above. Start with 2 to 5 N; Max force is a hard cap." },
};
const cmLaws = () => { const r = typeof tpRobot === "function" ? tpRobot() : null; return (r && r.laws) || []; };
const cmLaw = (k) => cmLaws().find((l) => l.name === k);
const cmInfo = (k) => CM_MODES[k] || (cmLaw(k) ? { label: cmLaw(k).label, tip: "your control law " + k, how: cmLaw(k).help || "your control law (controller.compliance)" } : CM_MODES.position);
const CM_UNITS = { stiffness: ["N/m", "N·m/rad"], damping: ["N·s/m", "N·m·s/rad"], wrench: ["N", "N·m"] };

const cmCtl = () => { const r = tkRobot(); return r && r.control && r.control.kind === "teleop" ? r.control : null; };
const cmTask = () => { const r = tkRobot(); return r ? r.tasks.find((x) => x.kind === "compliance" && ["pending", "running"].includes(x.state)) : null; };
const cmNow = () => Date.now();

function cmParams() {
  const ed = edState(), n = ed ? ed.joints.length : 0;
  const list = (m) => { const v = Array.from({ length: n }, (_, i) => m[i]); return v.every((x) => x !== undefined && x !== "" && Number.isFinite(+x)) ? v.map(Number) : null; };
  if (cmLaw(CM.mode)) {
    const lw = cmLaw(CM.mode), v = CM.law[CM.mode] || {};
    return { mode: CM.mode, ramp: CM.ramp, ...Object.fromEntries(Object.entries(lw.params).map(([k, d]) => [k, v[k] !== undefined ? +v[k] : +d.default])) };
  }
  const p = { mode: CM.mode, ramp: CM.ramp, gravity: CM.gravity, max_force: CM.max_force, max_torque: CM.max_torque, joint_damping: CM.joint_damping };
  if (CM.mode === "joint") {
    Object.assign(p, { kp_scale: CM.kp_scale, kd_scale: CM.kd_scale, kp: list(CM.jkp), kd: list(CM.jkd), tau_ff: Array.from({ length: n }, (_, i) => +CM.jtau[i] || 0) });
  } else if (CM.mode !== "position") {
    Object.assign(p, { stiffness: CM.stiffness, damping: CM.damping, wrench: CM.wrench, axes: CM.axes, frame: CM.frame });
  }
  return p;
}

async function cmSend() {
  const T = tkState(), run = cmTask();
  CM.until = cmNow() + 2500;
  if (CM.mode === "position") { if (run) await act("tasks_stop", { robot: T.selected, id: run.id }); return; }
  const res = await act("tasks_start", { robot: T.selected, kind: "compliance", params: { ...cmParams(), update: !!run } });
  if (res && !res.ok) { toast("error", `control mode: ${res.error || "refused"}`); CM.until = 0; }
}
const cmLater = () => { CM.until = cmNow() + 2500; clearTimeout(CM.timer); CM.timer = setTimeout(() => { CM.timer = null; if (CM.mode === "position" || cmTask()) cmSend(); }, 200); };

async function cmStop() {
  const T = tkState(), c = cmCtl(), run = cmTask();
  CM.mode = "position"; CM.until = cmNow() + 2500;
  if (run) await act("tasks_stop", { robot: T.selected, id: run.id });
  if (c) await act("tasks_stop", { robot: T.selected, id: c.id });
  renderCompliance();
}
async function cmStart() {
  const T = tkState();
  CM.until = cmNow() + 2500;
  const res = await act("tasks_start", { robot: T.selected, kind: "teleop", params: { frame: $("#tp-frame").value } });
  if (res && res.ok) toast("info", `teleop task ${res.id}`);
}

function cmCell(key, i, step) {
  return h("input", { class: "num", type: "number", step, value: CM[key][i], title: `${key} ${CM_AX[i]}`,
    onchange: (ev) => { CM[key][i] = +ev.target.value; cmLater(); } });
}
function cmRow(label, key, tip, step, dim) {
  return [h("span", { class: "cm-k", title: tip }, label), ...CM_AX.map((a, i) => h("span", { class: "cm-c" + (dim && dim(i) ? " off" : "") }, cmCell(key, i, step)))];
}
function cmNum(label, key, tip, step, unit) {
  return h("label", { class: "cm-n", title: tip }, h("span", {}, label), h("input", { class: "num", type: "number", step, value: CM[key],
    onchange: (ev) => { CM[key] = +ev.target.value; cmLater(); } }), unit ? h("em", {}, unit) : null);
}

function buildCompliance() {
  const ed = edState(), root = $("#cm-body");
  if (!root || !ed) return;
  const kids = [];
  const force = CM.mode === "force";
  const law = cmLaw(CM.mode);
  if (law) {
    if (law.error) kids.push(h("div", { class: "hint err" }, `not loaded: ${law.error}`));
    const v = CM.law[CM.mode] = CM.law[CM.mode] || {};
    kids.push(h("div", { class: "cm-law" }, ...Object.entries(law.params).map(([k, d]) => h("label", { class: "cm-n", title: d.help || k },
      h("span", {}, k.replace(/_/g, " ")), h("input", { class: "num", type: "number", step: "any", value: v[k] ?? d.default,
        onchange: (ev) => { v[k] = +ev.target.value; cmLater(); } }), d.unit ? h("em", {}, d.unit) : null))));
  } else if (CM.mode === "joint") {
    kids.push(h("div", { class: "cm-row" }, cmNum("kp ×", "kp_scale", "the config's kp times this: below 1 softer, above 1 stiffer", "0.05"),
      cmNum("kd ×", "kd_scale", "the config's kd times this", "0.05"),
      h("label", { class: "cm-chip" + (CM.gravity ? " on" : ""), title: "the model's gravity torque as feed-forward; off: only your torques" },
        h("input", { type: "checkbox", checked: CM.gravity, onchange: (ev) => { CM.gravity = ev.target.checked; cmLater(); buildCompliance(); } }), "gravity feed-forward")));
    kids.push(h("div", { class: "cm-tbl cm-joints", style: `grid-template-columns: 96px repeat(3, 1fr)` },
      h("span", {}), ...["kp", "kd", "τff N·m"].map((t) => h("span", { class: "cm-h", title: t === "kp" || t === "kd" ? "blank: the config's × scale (fill all joints to use them)" : "added to the joint's torque" }, t)),
      ...ed.joints.flatMap((j, i) => [h("span", { class: "cm-k", title: j }, j),
        ...[["jkp", "kp"], ["jkd", "kd"], ["jtau", "τff"]].map(([k]) => h("span", { class: "cm-c" }, h("input", { class: "num", type: "number", step: "any", value: CM[k][i] ?? "",
          onchange: (ev) => { if (ev.target.value === "") delete CM[k][i]; else CM[k][i] = +ev.target.value; cmLater(); } })))])));
  } else if (CM.mode !== "position") {
    const isF = (i) => force && CM.axes.includes(CM_AX[i]);
    const tbl = [h("span", {}), ...CM_AX.map((a, i) => h("span", { class: "cm-h" }, a, h("small", {}, i < 3 ? "m" : "rad")))];
    if (force) {
      tbl.push(h("span", { class: "cm-k cm-fax", id: "cm-force-axes", title: "tick the axes the force acts on: their stiffness is off, the wrench is the command" }, "force axis"),
        ...CM_AX.map((a) => h("span", { class: "cm-c cm-fax" }, h("button", { class: "cm-axis" + (CM.axes.includes(a) ? " on" : ""), title: `force control on ${a}`,
          onclick: () => { CM.axes = CM_AX.filter((x) => (x === a ? !CM.axes.includes(a) : CM.axes.includes(x))); cmLater(); buildCompliance(); } }, CM.axes.includes(a) ? "force" : "hold"))));
    }
    tbl.push(...cmRow(`stiffness`, "stiffness", "spring: pull per metre (N/m) or per radian (N·m/rad) of error; off on force axes", "10", isF));
    tbl.push(...cmRow("damping", "damping", "resistance to speed (N·s/m, N·m·s/rad): must be above 0", "1"));
    if (force) tbl.push(...cmRow("wrench", "wrench", "the command on the force axes: N for x y z, N·m for the rotations", "0.5", (i) => !isF(i)));
    if (force) kids.push(h("div", { class: "cm-row" }, h("button", { class: "btn small", onclick: cmBalance,
      title: "the simulated tool presses on nothing, so it keeps moving: a Disturb push opposite to the asked force gives it something to press on. The tool then stands and the force the mode commands is the push's, opposite (the Agreement card checks it)" }, "Balance with a push"),
      h("span", { class: "hint" }, "a Disturb push on the tool, opposite to the asked force, for 8 s")));
    kids.push(h("div", { class: "cm-tbl" }, ...tbl));
    kids.push(h("div", { class: "cm-units" }, `stiffness ${CM_UNITS.stiffness.join(" · ")}  |  damping ${CM_UNITS.damping.join(" · ")}` + (force ? `  |  wrench ${CM_UNITS.wrench.join(" · ")}` : "")));
    kids.push(h("div", { class: "cm-row" },
      force ? h("select", { class: "cm-sel", title: "the wrench's axes: the robot's base frame or the tool's", onchange: (ev) => { CM.frame = ev.target.value; cmLater(); } },
        ...["base", "tool"].map((f) => h("option", { value: f, selected: CM.frame === f }, `${f} frame`))) : null,
      cmNum("max force", "max_force", "the force vector's size is capped here", "1", "N"), cmNum("max torque", "max_torque", "the torque vector's size is capped here", "0.5", "N·m"),
      cmNum("joint damping", "joint_damping", "N·m·s/rad on every joint, for stability (the drive's kd)", "0.1"),
      h("label", { class: "cm-chip" + (CM.gravity ? " on" : ""), title: "the model's gravity torque as feed-forward" },
        h("input", { type: "checkbox", checked: CM.gravity, onchange: (ev) => { CM.gravity = ev.target.checked; cmLater(); buildCompliance(); } }), "gravity compensation"),
      h("button", { class: "btn small ghost", title: "stiffness, damping and wrench back to their defaults",
        onclick: () => { const d = JSON.parse(CM_DEFAULT); Object.assign(CM, d); cmLater(); buildCompliance(); } }, "Defaults")));
  }
  if (CM.mode !== "position") kids.push(h("div", { class: "cm-row" }, cmNum("ramp in", "ramp", "seconds over which the mode takes over from position control", "0.1", "s"),
    h("span", { class: "hint" }, "changes apply by themselves while the mode runs")));
  root.replaceChildren(...kids);
  root.dataset.sig = CM.mode + ed.joints.join() + CM.axes.join();
}

// tabs: the four built-in modes and the config's own control laws
const cmDrive = () => { const r = typeof tpRobot === "function" ? tpRobot() : null; return (r && r.drive) || { command: "mit", modes: {} }; };
const cmOk = (k) => { const m = cmDrive().modes[k]; return !m || m.ok; };
function cmTabs() {
  const modes = [...Object.keys(CM_MODES), ...cmLaws().map((l) => l.name)], D = cmDrive(), sig = modes.map((k) => k + (cmOk(k) ? "" : "!")).join();
  const host = $("#cm-mode");
  if (host.dataset.sig === sig) return;
  host.dataset.sig = sig;
  host.style.gridTemplateColumns = `repeat(${Math.min(modes.length, 4)}, 1fr)`;
  host.replaceChildren(...modes.map((k) => {
    const ok = cmOk(k);
    return h("button", { "data-m": k, class: ok ? "" : "off", disabled: !ok, title: ok ? cmInfo(k).tip : `not available on this actuator (${D.command.toUpperCase()} drive): ${D.modes[k].why}`,
      onclick: () => { if (!cmOk(k)) return; CM.mode = k; CM.until = cmNow() + 2500; buildCompliance(); renderCompliance(); cmSend(); } }, cmInfo(k).label);
  }));
  if (!cmOk(CM.mode)) { CM.mode = "position"; CM.until = 0; }
}

// the 3D view's overlays: the tool's path, force arrows, the shadow robot (the commanded pose)
function cmView() {
  const T = st().teleop, host = $("#cm-view");
  const chip = (id, label, on, tip, fn) => h("button", { id, class: "cm-chip" + (on ? " on" : ""), title: tip, "aria-pressed": on, onclick: fn }, (on ? "● " : "○ ") + label);
  const sig = [T.trail, T.arrows, T.shadow, T.arrow_scale].join();
  if (host.dataset.sig === sig) return;
  host.dataset.sig = sig;
  host.replaceChildren(h("span", { class: "cm-k" }, "3D view"),
    chip("cm-v-path", "path", T.trail, "the end-effector's path as it went (blue line)", () => act("teleop_trail", { on: !T.trail })),
    h("button", { class: "btn small ghost", title: "clear the path", onclick: () => act("teleop_clear") }, "clear"),
    chip("cm-v-arrow", "force arrows", T.arrows, "a disturbance (red) and the force a mode commands or estimates (orange)", () => act("teleop_overlay", { arrows: !T.arrows })),
    h("label", { class: "cm-n", title: "arrow length: centimetres a newton" }, h("input", { class: "num", type: "number", step: "0.5", min: "0.05", max: "10",
      value: +(T.arrow_scale * 100).toFixed(2), onchange: (ev) => act("teleop_overlay", { scale: +ev.target.value / 100 }) }), h("em", {}, "cm/N")),
    chip("cm-v-shadow", "shadow robot", T.shadow, "a see-through copy at the angles the controller commands: where the arm is meant to be, against where it is", () => act("teleop_overlay", { shadow: !T.shadow })));
}

function cmReadout() {
  const run = cmTask(), x = (run && run.result) || {}, f = x.force, e = x.error;
  const host = $("#cm-read");
  if (!host) return;
  const show = CM.mode !== "position" && f;
  host.classList.toggle("hidden", !show);
  if (!show) return;
  if (!host.dataset.built) {
    host.dataset.built = "1";
    host.replaceChildren(...["Fx", "Fy", "Fz", "Mx", "My", "Mz"].map((n, i) => h("div", { class: "cm-g", "data-i": i }, h("span", {}, n), h("b", {}, "0"), h("i", {}, h("u", {})))));
  }
  const cap = [CM.max_force, CM.max_force, CM.max_force, CM.max_torque, CM.max_torque, CM.max_torque];
  host.querySelectorAll(".cm-g").forEach((g, i) => {
    g.querySelector("b").textContent = f[i].toFixed(i < 3 ? 1 : 2);
    const u = g.querySelector("u"), r = Math.max(-1, Math.min(1, f[i] / (cap[i] || 1)));
    u.style.left = r < 0 ? `${50 + r * 50}%` : "50%"; u.style.width = `${Math.abs(r) * 50}%`;
    u.className = Math.abs(r) > 0.9 ? "hot" : "";
  });
  $("#cm-err").textContent = e ? `tool error ${e.slice(0, 3).map((v) => (v * 1000).toFixed(0)).join(" ")} mm` : "";
}

function renderCompliance() {
  const ed = edState(), host = $("#cm-panel");
  if (!host || !ed) return;
  const run = cmTask(), ctl = cmCtl();
  if (run && run.params && run.params.mode && cmNow() > CM.until && run.params.mode !== CM.mode) { CM.mode = run.params.mode; }
  if (!run && cmNow() > CM.until && CM.mode !== "position") CM.mode = "position";
  if (!host.dataset.built) {
    host.dataset.built = "1";
    host.replaceChildren(
      h("div", { class: "cm-head" }, h("span", { class: "cm-title" }, "Teleop control"), h("span", { id: "cm-pill", class: "pill neutral" }, ""),
        h("button", { class: "cm-q", title: "show or hide what the mode does", onclick: () => { CM.help = !CM.help; renderCompliance(); } }, "?"),
        h("button", { id: "cm-go", class: "btn small primary", style: "margin-left:auto" }, "")),
      h("div", { class: "cm-tabs", id: "cm-mode" }),
      h("div", { class: "cm-how" }, h("span", { id: "cm-how" }, "")),
      h("div", { id: "cm-body", class: "cm-body" }),
      h("div", { id: "cm-read", class: "cm-read hidden" }), h("div", { id: "cm-err", class: "hint" }));
    $("#cm-go").addEventListener("click", () => (cmCtl() || cmTask() ? cmStop() : cmStart()));
  }
  cmTabs();
  cmView();
  const busy = !!(ctl || run);
  const go = $("#cm-go");
  go.textContent = busy ? "■ Stop" : "▶ Start teleop";
  go.className = "btn small " + (busy ? "danger" : "primary");
  go.title = busy ? "stop the teleop task and any force or impedance mode: the arm is brought to rest and held" : "start a teleop task: the end-effector follows the targets below";
  const pill = $("#cm-pill");
  pill.textContent = (ctl ? "teleop" : "no teleop") + (run ? ` · ${cmInfo(run.params && run.params.mode || CM.mode).label}` : "");
  pill.className = "pill " + (run ? "good" : ctl ? "mid" : "neutral");
  for (const b of $("#cm-mode").querySelectorAll("button")) { const on = b.dataset.m === CM.mode; b.classList.toggle("active", on); b.setAttribute("aria-pressed", on); }
  const how = cmInfo(CM.mode).how, lead = "Tick the force axes";
  if ($("#cm-how").dataset.mode !== CM.mode) {   // (built when the mode changes, not every update: its links stay clickable)
  $("#cm-how").dataset.mode = CM.mode;
  if (CM.mode === "force" && how.startsWith(lead))   // the words lead to the axes' buttons
    $("#cm-how").replaceChildren(h("button", { class: "cm-jump", title: "go to the force-axis buttons", onclick: cmJumpAxes }, lead), how.slice(lead.length));
  else $("#cm-how").textContent = how;
  if (CM.mode !== "position" && CM.mode !== "joint")   // the way to try it: a push on the tool now, or the push test in the simulator
    $("#cm-how").append(h("span", { class: "cm-try" }, " Try it: ",
      h("button", { class: "cm-jump", title: "the Disturb card: set a push on the tool and start it", onclick: () => { if (typeof dsTool === "function") dsTool(); guideJump("#tk-side-start"); } }, "push the tool now"),
      " (Disturb) or ", h("button", { class: "cm-jump", title: "the Push test card: the same push in a fresh simulator, as a curve per mode", onclick: () => guideJump("#pt-run") }, "run the push test"), "."));
  }
  $("#cm-how").parentElement.classList.toggle("hidden", !CM.help);
  if ($("#cm-body").dataset.sig !== CM.mode + ed.joints.join() + CM.axes.join()) buildCompliance();
  cmReadout();
}

// the force mode balanced: a Disturb push at the tool, opposite to the asked wrench, so the tool has something to press on: it stands, and the
// mode's commanded force is the push's, opposite
function cmBalance() {
  const T = st().teleop, ed = edState();
  if (!T || !T.tool || !ed) { toast("error", "no tool pose yet: is the robot running?"); return; }
  const w = CM.wrench.map((v, i) => (CM.axes.includes(CM_AX[i]) ? +v || 0 : 0));
  if (w.every((v) => Math.abs(v) < 1e-9)) { toast("info", "the asked force is 0 on the force axes: nothing to balance"); return; }
  // a wrench in the tool frame: a push in the tool link's own frame (it turns with the tool, staying opposite); in the base frame: a world push
  const set = (id, v) => { const e = $(id); if (e) { e.value = String(+(+v).toFixed(3)); e.dispatchEvent(new Event("change")); } };
  const link = $("#ds-link"), fr = $("#ds-frame");
  if (link) { link.value = ed.tip; link.dispatchEvent(new Event("change")); }
  if (fr) { fr.value = CM.frame === "tool" ? "link" : "world"; fr.dispatchEvent(new Event("change")); }
  ["x", "y", "z"].forEach((a, i) => { set(`#ds-p${a}`, 0); set(`#ds-f${a}`, -w[i]); set(`#ds-t${a}`, -w[3 + i]); });
  set("#ds-dur", 8);
  startSide();
}

function cmJumpAxes() {   // the force help's "Tick the force axes": to the buttons, and make them blink
  const row = $("#cm-force-axes"); if (!row) return;
  row.scrollIntoView({ behavior: "smooth", block: "center" });
  document.querySelectorAll(".cm-fax").forEach((e) => { e.classList.remove("cm-flash"); void e.offsetWidth; e.classList.add("cm-flash"); });
  setTimeout(() => { const b = document.querySelector(".cm-fax .cm-axis"); if (b) b.focus({ preventScroll: true }); }, 400);
}
