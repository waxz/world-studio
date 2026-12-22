// The Control tab's Actuator library card: the motors the Drives card's preset bar offers (robotnode/actuator_library.yaml: datasheet numbers), and the
// user's own (the workspace's actuators/library.yaml): add one, copy a built-in one and change it, edit or delete yours, or keep a tuned joint as a preset.
const AL = { form: null, id: "", isNew: true, joint: "0", filter: "", open: false };

const AL_FIELDS = [   // [key, label, tip, unit]
  ["name", "name", "what the list shows", ""], ["kind", "kind", "qdd: an actuator with its reduction built in; stepper: a bare motor (the gearbox is chosen when loading)", ""],
  ["ratio", "ratio", "the reduction (a stepper: 1)", ""], ["peak_torque", "peak torque", "at the output, for a moment (qdd)", "N m"],
  ["rated_torque", "rated torque", "at the output, continuous (qdd)", "N m"], ["holding_torque", "holding torque", "at the motor, at the rated current (stepper)", "N m"],
  ["rotor_inertia", "rotor inertia", "at the motor: the joint sees it times ratio²", "kg m²"], ["armature", "armature", "instead of the rotor inertia: the inertia at the joint, kg m² (a kept joint)", "kg m²"],
  ["backdrive", "back-drive torque", "at the output: what turns it by hand (its friction)", "N m"], ["friction", "friction", "states the friction (overrides the rule)", "N m"],
  ["damping", "damping", "states the viscous damping (overrides the estimate)", "N m s/rad"], ["kp", "kp", "starting gain", "N m/rad"], ["kd", "kd", "starting damping gain", "N m s/rad"],
  ["mass", "mass", "the motor's", "kg"], ["rated_speed", "rated speed", "at the output", "rpm"], ["kt", "torque constant", "at the motor", "N m/A"],
  ["resistance", "phase resistance", "phase to phase", "Ω"], ["inductance", "phase inductance", "phase to phase", "H"], ["source", "source", "where the numbers come from (a link)", ""],
];

function alSelectedRobot() { return typeof mnRobotName === "function" ? mnRobotName() : null; }

async function alReload() {
  ACTLIB.lib = null;
  const r = await actLoadLib();
  if (typeof actRedraw === "function") actRedraw();
  alDraw();
  return r;
}

function alJointEntry(R, i) {   // a joint's values as the Drives card shows them now (changes included), as a library entry
  const A = R.actuator, j = A.joints[i], ad = (ACT.draft[R.name] || {}), p = typeof driveParams === "function" ? driveParams(R.name, i) : {};
  const v = (k) => (ad[k] && ad[k][i] !== undefined ? Number(ad[k][i]) : j[k]);
  return { name: `${R.name} ${j.name.replace(/_joint$/, "")} (kept)`, kind: "qdd", ratio: p.ratio || 1, peak_torque: p.peak || undefined, rated_torque: p.rated || undefined,
    armature: v("armature"), friction: v("friction"), damping: v("damping"), kp: v("kp"), kd: v("kd"), confidence: "user", note: "kept from the Drives card" };
}

async function alEdit(id, copy) {
  const r = await act("actuator_library_entry", { id });
  if (!r || r.ok === false) return;
  AL.form = { ...r.entry }; AL.id = copy ? `${id}_copy` : id; AL.isNew = !!copy;
  if (copy) AL.form.name = `${r.entry.name} (copy)`;
  alDraw();
}

function alForm() {
  const f = AL.form;
  if (!f) return null;
  const inp = (k, tip, unit) => k === "kind"
    ? h("select", { class: "text", title: tip, onchange: (ev) => { f.kind = ev.target.value; } }, ...["qdd", "stepper"].map((x) => h("option", { value: x, ...(f.kind === x ? { selected: "" } : {}) }, x)))
    : h("input", { class: k === "name" || k === "source" ? "text" : "num", style: k === "name" || k === "source" ? "width:100%" : "width:7em", type: k === "name" || k === "source" ? "text" : "number", step: "any", min: "0", title: tip,
      value: f[k] === undefined || f[k] === null ? "" : String(f[k]), onchange: (ev) => { const x = ev.target.value; f[k] = x === "" ? undefined : k === "name" || k === "source" ? x : Number(x); } });
  return h("div", { class: "al-form" },
    h("div", { class: "tt-title" }, AL.isNew ? "New motor" : `Edit ${AL.id}`),
    h("div", { class: "ik-grid" },
      h("span", { class: "k", title: "the id the library keeps it under (letters, digits, _)" }, "id"),
      h("input", { class: "text", type: "text", value: AL.id, disabled: !AL.isNew, style: "width:16em", onchange: (ev) => { AL.id = ev.target.value; } }),
      ...AL_FIELDS.flatMap(([k, label, tip, unit]) => [h("span", { class: "k", title: tip }, label), h("span", {}, inp(k, tip, unit), unit ? h("span", { class: "hint" }, ` ${unit}`) : null)])),
    h("div", { class: "row-actions" },
      h("button", { class: "btn small primary", onclick: async () => {
        const r = await act("actuator_library_save", { id: AL.id, entry: { ...AL.form, confidence: AL.form.confidence || "user" } });
        if (r && r.ok !== false) { toast("ok", `saved ${r.id} in ${r.file.split(/[\\/]/).slice(-2).join("/")}`); AL.form = null; await alReload(); }
      } }, "Save"),
      h("button", { class: "btn small ghost", onclick: () => { AL.form = null; alDraw(); } }, "Cancel"),
      h("span", { class: "hint" }, "A qdd needs a torque and a rotor inertia (or an armature); a stepper its holding torque. Friction, damping and gains left blank are estimated.")));
}

function alDraw() {
  const body = $("#al-body");
  if (!body) return;
  const L = ACTLIB.lib;
  if (!L) { body.replaceChildren(h("div", { class: "hint" }, "loading the library…")); return; }
  const R = alSelectedRobot() && robotCard(alSelectedRobot()), q = AL.filter.toLowerCase();
  const fmt = (x, d = 3) => (x === null || x === undefined ? "–" : String(Number(Number(x).toPrecision(d))));
  const rows = L.motors.filter((m) => !q || `${m.name} ${m.kind} ${m.confidence}`.toLowerCase().includes(q)).map((m) => {
    const link = (m.source.match(/https?:\/\/\S+/) || [""])[0];
    return h("tr", {}, h("td", { title: m.id + (m.note ? " · " + m.note : "") }, m.name), h("td", {}, m.kind), h("td", { class: "mono" }, fmt(m.ratio)), h("td", { class: "mono" + (m.peak_est ? " warn" : ""), title: m.peak_est ? "an estimate (no datasheet peak: 2.5 x rated, or a stepper's holding torque)" : "" }, (m.peak_est ? "~" : "") + fmt(m.peak_torque)), h("td", { class: "mono" }, fmt(m.rated_torque)),
      h("td", { class: "mono" + (m.inertia_est ? " warn" : ""), title: m.inertia_est ? "not in the datasheet: a stand-in or a typical value for the frame" : "rotor inertia at the motor, kg m²" }, (m.inertia_est ? "~" : "") + fmt(m.rotor_inertia, 3)), h("td", { class: "mono" }, fmt(m.mass)),
      h("td", { class: m.confidence === "datasheet" ? "" : "warn", title: "datasheet: the maker's page; listing: a reseller's; typical: a typical figure for the frame; user: yours" }, m.confidence),
      h("td", {}, link ? h("a", { href: link, target: "_blank", rel: "noopener" }, m.origin) : m.origin),
      h("td", {}, h("button", { class: "btn small", title: "choose it in the Drives card's preset bar", onclick: () => { ACTLIB.motor = m.id; ACTLIB.gearbox = ""; if (typeof actRedraw === "function") actRedraw(); toast("info", `${m.name} chosen in the Drives card's preset bar`); } }, "Use"),
        " ", h("button", { class: "btn small", title: "a copy of it under a new id, to change", onclick: () => alEdit(m.id, true) }, "Copy"),
        m.origin === "user" ? [" ", h("button", { class: "btn small", onclick: () => alEdit(m.id, false) }, "Edit"), " ",
          h("button", { class: "btn small danger", onclick: async () => { if (!confirm(`Delete ${m.name} from your library?`)) return; const r = await act("actuator_library_delete", { id: m.id }); if (r && r.ok !== false) { if (ACTLIB.motor === m.id) ACTLIB.motor = ""; await alReload(); } } }, "Delete")] : null));
  });
  const joints = R && R.actuator && R.actuator.joints ? R.actuator.joints : [];
  body.replaceChildren(
    h("div", { class: "row-actions" },
      h("input", { class: "text", type: "search", placeholder: "filter…", value: AL.filter, style: "width:11em", oninput: (ev) => { AL.filter = ev.target.value; AL.keep = ev.target.selectionStart; alDraw(); const e = $("#al-body input[type=search]"); if (e) { e.focus(); e.setSelectionRange(AL.keep, AL.keep); } } }),
      h("button", { class: "btn small primary", onclick: () => { AL.form = { kind: "qdd", ratio: 1, confidence: "user" }; AL.id = ""; AL.isNew = true; alDraw(); } }, "New motor"),
      joints.length ? [h("span", { class: "hint" }, "or keep a joint:"),
        h("select", { class: "text", onchange: (ev) => { AL.joint = ev.target.value; } }, ...joints.map((j, i) => h("option", { value: String(i), ...(AL.joint === String(i) ? { selected: "" } : {}) }, j.name.replace(/_joint$/, "")))),
        h("button", { class: "btn small", title: "this joint's armature, friction, damping, gains and torque limits as the Drives card shows them now (changes included), kept as a motor of yours", onclick: () => {
          AL.form = alJointEntry(R, Number(AL.joint)); AL.id = AL.form.name.toLowerCase().replace(/[^a-z0-9]+/g, "_").replace(/^_|_$/g, ""); AL.isNew = true; alDraw(); } }, "Keep as preset")] : null,
      h("span", { class: "hint" }, `yours: ${L.user_file.split(/[\\/]/).slice(-2).join("/")}`)),
    alForm(),
    h("table", { class: "t compact" },
      h("tr", {}, ...[["motor", ""], ["kind", ""], ["ratio", "the reduction"], ["peak", "N m at the output"], ["rated", "N m at the output (stepper: holding torque at the motor)"], ["J rotor", "kg m² at the motor"], ["mass kg", ""], ["figures", ""], ["from", "built in, or yours"], ["", ""]].map(([x, t]) => h("th", { title: t }, x))),
      ...rows));
}

document.addEventListener("DOMContentLoaded", () => {
  const go = async () => { if (S.tab === "control" && $("#al-card") && !AL.open) { AL.open = true; await actLoadLib(); alDraw(); } };
  setInterval(go, 1000);
});
