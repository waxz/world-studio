// The Design tab's model panel: a URDF's joints (the assembly's kinematics) as sliders. A pose moves the parts; the study is made at that pose.
const PZ = { path: "", model: null, busy: false, timer: null };

async function poseLoad() {   // the joints of the open model (a STEP or a folder of STL has none)
  PZ.model = null; PZ.path = PRT.path;
  if (!PRT.path || !PRT.parts.length) return;
  const r = await act("design_cad_model", { path: PRT.path });
  if (r.ok && r.kind === "urdf") PZ.model = r;
}


function poseRender() {
  const el = $("#ds-cad-model");
  if (!el) return;
  const m = PZ.model;
  if (!m) { el.replaceChildren(); return; }
  const rows = m.joints.map((j) => {
    const lo = j.lower != null ? deg(j.lower) : -180, hi = j.upper != null ? deg(j.upper) : 180, prism = j.type === "prismatic";
    const val = m.pose[j.name] || 0, conv = prism ? (x) => x * 1000 : deg, back = prism ? (x) => x / 1000 : rad;
    const num = h("input", { type: "number", step: "any", value: conv(val).toFixed(1), style: "width:5.5em" });
    const rng = h("input", { type: "range", min: prism ? (j.lower || 0) * 1000 : lo, max: prism ? (j.upper || 0) * 1000 : hi, step: "0.5", value: conv(val),
      oninput: () => { num.value = (+rng.value).toFixed(1); }, onchange: () => poseSet({ [j.name]: back(+rng.value) }) });
    num.onchange = () => { rng.value = num.value; poseSet({ [j.name]: back(+num.value) }); };
    return h("div", { class: "pose-row", title: `${j.type} joint, axis ${j.axis.join(" ")}${j.effort ? `, URDF effort ${j.effort}` : ""}` }, h("span", { class: "mono" }, j.name), rng, h("span", {}, num, prism ? " mm" : "°"));
  });
  el.replaceChildren(h("details", { class: "ds-assume", open: PZ.open !== false, ontoggle: (ev) => { PZ.open = ev.target.open; } },
    h("summary", {}, h("b", {}, `Joints of ${m.name}`), h("span", { class: "hint" }, "  the pose the parts are shown in and the study is made at")),
    h("div", { class: "hint" }, "Change a joint and the parts move with it. A study keeps the pose it was made at; pick its faces again after moving the arm."),
    ...rows,
    h("div", { class: "ds-row" }, h("button", { class: "btn small", onclick: () => poseSet(Object.fromEntries(m.joints.map((j) => [j.name, 0]))) }, "All joints to zero")),
    armPanel(m)));
}

async function poseSet(pose) {
  if (PZ.busy) return;
  PZ.busy = true;
  try {
    const r = await act("design_cad_pose", { path: PRT.path, pose });
    if (r.ok) {
      PZ.model = { ...PZ.model, ...r.model }; if (r.view) { PRT.shown = r.view.shown; PRT.selected = r.view.selected; PRT.picks = r.view.picks; PRT.info = r.view.pickinfo; }
      const rp = await act("design_cad_parts", { path: PRT.path }); if (rp.ok && rp.scanned) PRT.parts = rp.parts;
      PZ.arm.res = null; poseRender(); cadList(); if (typeof studyChanged === "function" && ST.part != null) studyChanged(); studyRender();
    }
  } finally { PZ.busy = false; }
}

// ---------- the arm's statics at this pose: what each joint holds against what its motor and gearing give; the payload the motors allow ----------
// NEMA17 holding torque N·cm x 0.85 (the firmware moves a motor at 85 % of its maximum current; torque follows current) and the ratio per joint (docs.source-robotics.com: drives-and-ratios, operating-temperatures)
const PAROL6_MOTORS = [[55.25, 6.4], [55.25, 20], [38.25, 18.095], [38.25, 4], [38.25, 4], [13.6, 10]];
PZ.arm = { payload_kg: 0.5, com_mm: [0, 0, 0], tip: "", eff: 0.8, act: {}, res: null };

const armSerial = () => ({ payload_kg: PZ.arm.payload_kg, com_mm: PZ.arm.com_mm, tip: PZ.arm.tip, eff: PZ.arm.eff, actuators: PZ.arm.act });
function armRestore(a) { PZ.arm = { ...PZ.arm, payload_kg: a.payload_kg ?? 0.5, com_mm: a.com_mm || [0, 0, 0], tip: a.tip || "", eff: a.eff ?? 0.8, act: a.actuators || {}, res: null }; poseRender(); }

async function armRun() {
  const A = PZ.arm, id = PRT.selected[0] ?? ST.part;
  if (id == null) return toast("error", "choose a part of the arm first (its link is where the loads are taken)");
  const act_ = Object.fromEntries(Object.entries(A.act).map(([k, v]) => [k, { motor_ncm: v.motor_ncm, ratio: v.ratio, eff: A.eff }]));
  const r = await act("design_cad_robot", { path: PRT.path, id, payload_kg: A.payload_kg, payload_com_mm: A.com_mm, payload_link: A.tip || undefined, actuators: act_ });
  if (r.ok) { A.res = r; poseRender(); }
}

function armPanel(m) {
  const A = PZ.arm, num = (v, on, w = "5em", st = "any") => h("input", { type: "number", step: st, value: v, style: `width:${w}`, onchange: (ev) => { on(parseFloat(ev.target.value) || 0); } });
  const joints = m.joints.filter((j) => j.type === "revolute" || j.type === "continuous");
  const rows = joints.map((j) => {
    const a = (A.act[j.name] = A.act[j.name] || { motor_ncm: 0, ratio: 1 });
    const t = A.res && A.res.torques.find((x) => x.joint === j.name);
    return h("tr", {}, h("td", { class: "mono" }, j.name), h("td", {}, num(a.motor_ncm, (x) => { a.motor_ncm = x; studyChanged(); }, "5em")), h("td", {}, num(a.ratio, (x) => { a.ratio = x; studyChanged(); }, "5em")),
      h("td", { class: "r" }, t ? t.arm_nm.toFixed(2) : ""), h("td", { class: "r" }, t ? t.per_kg_nm.toFixed(2) : ""), h("td", { class: "r" }, t && t.available_nm != null ? t.available_nm.toFixed(1) : ""),
      h("td", { class: "r" }, t && t.max_payload_kg != null ? (t.available_nm - t.arm_nm < 0 ? "over" : t.max_payload_kg.toFixed(2)) : ""));
  });
  const lim = A.res && A.res.motor_limit_kg;
  return h("div", { class: "ds-assume" },
    h("b", {}, "Payload at the tool"), h("span", { class: "hint" }, "  what the strength study's link loads carry besides the arm's own weight (the URDF masses). The torque each joint holds against its motor's limit is in the Control tab: Load check and Drives."),
    h("div", { class: "ds-row" },
      dsField("Payload kg", num(A.payload_kg, (x) => { A.payload_kg = x; studyChanged(); }, "5em", "0.1")),
      dsField("Carried at", dsSelect([{ value: "", label: "the tool link" }, ...Object.keys(m.links).map((n) => ({ value: n, label: n }))], A.tip, { onchange: (ev) => { A.tip = ev.target.value; } }))),
    A.res ? h("div", { class: "hint" }, `On ${A.res.part}'s link: the arm beyond it weighs ${A.res.outgoing.map((o) => o.arm_mass_kg.toFixed(2)).join(" and ")} kg; the payload adds ${A.res.outgoing.filter((o) => o.carries_payload).map((o) => Math.abs(o.payload_force_n_per_kg[2] * A.payload_kg).toFixed(1)).join(" and ") || "0"} N at the next joint.`) : null);
}
