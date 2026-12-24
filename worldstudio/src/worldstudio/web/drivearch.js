// The Control tab's Drive architecture card: how heavy a push at the tip feels and how far the tip gives, from the links' inertia plus each joint's
// reflected rotor inertia (J_ref = Jm N^2, the armature) and its stiffness, at the arm's pose now (the server's drive_arch, robotnode/drive_arch.py;
// docs/hybrid-drive-analysis.md). Static: no simulator needed. The inputs are what-ifs; they do not change the actuator file.
const DA = { draft: {}, follow: localStorage.getItem("ws.da.live") !== "0", busy: false, at: 0, last: null, robot: "", hist: [], win: +(localStorage.getItem("ws.da.win") || 30) };

// the push is the Disturb card's force (world frame): its direction and size; none set: 10 N down
function daPush() {
  const v = ["fx", "fy", "fz"].map((k) => Number(($("#ds-" + k) || {}).value) || 0), f = Math.hypot(...v);
  return f > 0 ? { u: v.map((x) => x / f), f, set: true } : { u: [0, 0, -1], f: 10, set: false };
}

// the push for the tip-mass direction (u) and for the Under-the-push tile: the Disturb card's own (its link, point, force and torque, as the
// runner applies them); with no force and no torque there, 10 N down at the tip
function daPushBody() {
  const P = daPush(), D = typeof dsParams === "function" ? dsParams() : null;
  if (D && (D.force.some((x) => x) || D.torque.some((x) => x))) return { u: P.u, force: D.force, torque: D.torque, link: D.link || null, point: D.point, frame: D.frame };
  return { u: P.u, force: P.u.map((x) => x * P.f) };
}

const daNum = (x, d = 3) => (x === null || x === undefined || !Number.isFinite(+x) ? "–" : String(Number(Number(x).toPrecision(d))));

// the value the Drives card shows now for joint i: its unsaved change (a typed value, a loaded preset) over the actuator file's
function daEff(R, i, key) {
  const ad = (typeof ACT !== "undefined" && ACT.draft[R]) || {}, def = DA.last && DA.last.defaults;
  return ad[key] && ad[key][i] !== undefined ? Number(ad[key][i]) : def ? def[key][i] : 0;
}

// the motor inertia and ratio a joint is taken to have when none is typed: the preset loaded into it, else the Drives card's ratio and its armature / N²
function daJmN(R, i) {
  const per = (typeof ACTLIB !== "undefined" && ACTLIB.per[R] && ACTLIB.per[R][i]) || null;
  if (per && per.rotor) return { jm: per.rotor, n: per.n };
  const p = typeof driveParams === "function" ? driveParams(R, i) : {}, n = p.ratio > 0 ? p.ratio : 1;
  return { jm: daEff(R, i, "armature") / (n * n), n };
}

// the drive masses the Drives card shows (its unsaved values over the file's): both lists, else none (no change of the model to weigh)
function daMasses(R) {
  const n = (DA.last && DA.last.joints.length) || 0, ad = (typeof ACT !== "undefined" && ACT.draft[R]) || {}, def = (DA.last && DA.last.defaults) || {};
  const g = (k) => Array.from({ length: n }, (_, i) => (ad[k] && ad[k][i] !== undefined ? ad[k][i] : def[k] ? def[k][i] : null));
  const a = g("drive_mass"), b = g("urdf_drive_mass"), ok = (x) => x.length && x.every((v) => v !== null && v !== "" && Number.isFinite(Number(v)));
  return ok(a) && ok(b) ? { drive_mass: a.map(Number), urdf_drive_mass: b.map(Number) } : {};
}

function daBody(R) {   // jref and stiffness per joint: Jm and N give Jm N^2, else the Drives card's armature; stiffness blank: the Drives card's kp
  const d = (DA.draft[R] = DA.draft[R] || {}), n = (DA.last && DA.last.joints.length) || 0, jref = [], stiff = [];
  for (let i = 0; i < n; i++) {
    const r = d[i] || {};
    jref.push(r.jm > 0 && r.n > 0 ? r.jm * r.n * r.n : daEff(R, i, "armature"));
    stiff.push(r.k !== undefined && r.k !== "" ? Number(r.k) : daEff(R, i, "kp"));
  }
  return { jref, stiffness: stiff, ...daPushBody(), ...daMasses(R) };
}

// a robot the per-joint studies do not hold for (coupled motors, joint springs; the server says why): their cards show the reason, nothing is asked
const noStudy = (name) => { const r = ((st() && st().robots) || []).find((x) => x.name === name); return (r && r.no_study) || null; };
function studyGate() {
  const why = noStudy(typeof mnRobotName === "function" ? mnRobotName() : null);
  for (const id of ["lt-card", "hs-card", "ag-card"]) {
    const card = $("#" + id), old = card && card.querySelector(":scope > .study-note");
    if (!card || (old ? old.textContent : null) === (why ? `Not for this robot: ${why}.` : null)) continue;
    if (old) old.remove();
    card.classList.toggle("study-off", !!why);
    if (why) card.append(h("div", { class: "hint study-note" }, `Not for this robot: ${why}.`));
  }
}

async function daRun(force) {
  const card = $("#da-card"), name = typeof mnRobotName === "function" ? mnRobotName() : null;
  if (!card || !name || S.tab !== "control" || DA.busy || noStudy(name)) return;
  if (!force && DA.failed && DA.failed.name === name && performance.now() - DA.failed.at < 10000) return;   // it failed: not twice a second again
  const first = !DA.last || DA.robot !== name;
  if (!force && !first && !DA.follow) return;
  if (!force && card.contains(document.activeElement) && document.activeElement.tagName === "INPUT") return;
  DA.busy = true;
  try {
    const body = first ? daPushBody() : daBody(name);
    const r = await act("drive_arch", body);
    DA.failed = r && r.ok === false ? { name, at: performance.now() } : null;
    if (r && r.ok !== false && r.joints) {
      if (first) { DA.last = r; DA.robot = name; }
      if (DA.robot !== name) DA.hist = [];
      DA.last = { ...r, defaults: r.defaults };
      DA.robot = name;
      DA.hist.push({ t: performance.now() / 1000, mass: r.mass.total, links: r.mass.links, give: r.compliance.give_mm_per_n, twist: r.compliance.about_u_deg_per_nm });
      if (DA.hist.length > 1200) DA.hist.splice(0, DA.hist.length - 1200);
      daDraw(name);
    } else if (r && r.ok === false) {
      $("#da-body").replaceChildren(h("div", { class: "hint" }, r.error || "no analysis"));
    }
  } finally { DA.busy = false; }
}

function daTile(t, v, what, how, read, cls = "") {   // a number with what it is, how it is found and how to read it (the last two on hover and in the details)
  return h("div", { class: "hs-kv-i " + cls, title: `${what}\nHow: ${how}\nReading it: ${read}` }, h("div", { class: "hint" }, t), h("div", { class: "hs-kv-v" }, v), h("div", { class: "hint" }, what));
}

function daDraw(name) {
  const r = DA.last, d = (DA.draft[name] = DA.draft[name] || {}), rerun = () => daRun(true);
  const m = r.mass, c = r.compliance, push = daPush(), F = Number(push.f.toPrecision(3));
  const kg = (x) => (x === null || x === undefined ? "–" : `${daNum(x, 3)} kg`);
  // an input: blank uses the value shown in grey (the actuator file's or a loaded preset's); `sc` scales what is shown (Jm in kg cm²: x 1e4)
  const inp = (i, k, ph, title, sc = 1) => h("input", { type: "number", step: "any", min: "0", class: "num tiny cell" + (d[i] && d[i][k] !== undefined && d[i][k] !== "" ? " changed" : ""), placeholder: ph, title,
    value: d[i] && d[i][k] !== undefined ? String(Number((d[i][k] * sc).toPrecision(4))) : "", style: "width:4.6em",
    onchange: (ev) => { (d[i] = d[i] || {})[k] = ev.target.value === "" ? undefined : Number(ev.target.value) / sc; rerun(); } });
  const jref = daBody(name).jref;
  const rows = r.joints.map((j, i) => {
    const sh = j.give_share, hot = sh !== null && sh > 0.5;
    return h("tr", {}, h("td", { title: j.name }, (j.name || "").replace(/_joint$/, "")),
      h("td", {}, inp(i, "jm", daNum(daJmN(name, i).jm * 1e4, 3), "the motor's rotor inertia, kg cm² (1 kg cm² = 1e-4 kg m²). Blank: the value in grey, the Drives card's armature / ratio² (or a loaded preset's)", 1e4)), h("td", {}, inp(i, "n", daNum(daJmN(name, i).n, 3), "the reduction from motor to joint (blank: the loaded preset's, or the Drives card's ratio)")),
      h("td", { class: "mono", title: "the reflected rotor inertia Jm N² (the armature); without Jm and N, the actuator file's armature" }, daNum(jref[i], 3)),
      h("td", { class: "mono", title: "the link's own inertia at the joint (M_ii at this pose)" }, daNum(j.j_link, 3)),
      h("td", { class: "mono", title: "rotor inertia as a share of the link's: above 1 the rotor, not the arm, sets how the joint answers" }, j.ratio === null ? "–" : daNum(j.ratio, 2)),
      h("td", {}, inp(i, "k", daNum(daEff(name, i, "kp"), 3), "the stiffness at the joint, N m/rad (blank: the Drives card's kp; 0: rigid, no give)")),
      h("td", { class: "mono", title: "joint torque for 1 N at the tip along the push" }, daNum(j.torque_per_n, 3)),
      h("td", { class: "mono" + (hot ? " sf-warn" : ""), title: "this joint's part of the tip's give, mm per N" }, `${daNum(j.give_mm_per_n, 3)}${sh === null ? "" : ` · ${Math.round(sh * 100)} %`}`));
  });
  const J = (sub, unit) => [h("i", {}, "J"), h("sub", {}, sub), unit ? h("span", { class: "hint" }, " " + unit) : null];
  const head = [["joint", ""], [J("m", "kg·cm²"), "the motor's rotor inertia (input; grey: the value in use)"], [[h("i", {}, "N")], "reduction (input)"], [J("ref", "kg·m²"), "reflected rotor inertia J_m N²"],
    [J("link", "kg·m²"), "the arm's own inertia about the joint"], [[...J("ref"), " / ", ...J("link")], "above 1: the rotor dominates the joint"], [[h("i", {}, "k"), h("span", { class: "hint" }, " N·m/rad")], "joint stiffness: blank is the actuator's kp, 0 is rigid"],
    [[h("i", {}, "τ"), " per N", h("span", { class: "hint" }, " N·m")], "N·m at the joint for 1 N at the tip"], [["give ", h("span", { class: "hint" }, "mm/N · share")], "how far the tip moves per newton, and the share each joint gives"]];
  $("#da-body").replaceChildren(
    h("div", { class: "row-actions da-bar" },
      h("span", { class: "seg small", title: "Live: recalculated twice a second, as the arm moves and the drives change. Paused: the numbers stay; a change in the table or the Disturb card still recalculates" },
        h("button", { class: DA.follow ? "active" : "", onclick: () => { DA.follow = true; localStorage.setItem("ws.da.live", "1"); rerun(); } }, h("span", { class: "da-dot" + (DA.follow ? " on" : "") }), " Live"),
        h("button", { class: DA.follow ? "" : "active", onclick: () => { DA.follow = false; localStorage.setItem("ws.da.live", "0"); daDraw(name); } }, "❚❚ Paused")),
      h("span", { class: "hint" }, "plots show the last"),
      h("span", { class: "seg small" }, ...[10, 30, 120].map((w) => h("button", { class: DA.win === w ? "active" : "", onclick: () => { DA.win = w; localStorage.setItem("ws.da.win", w); daDraw(name); } }, w + " s")))),
    h("div", { class: "hint" },
      push.set ? `The push: the Disturb card's force, ${F} N along [${push.u.map((v) => daNum(v, 2)).join(", ")}] (world frame), at the tool ${r.tip || ""}, now at [${r.pos.map((v) => daNum(v * 1000, 3)).join(", ")}] mm.`
        : `No force in the Disturb card: ${F} N straight down at the tool ${r.tip || ""}.`),
    daPlots(),
    h("div", { class: "hs-kv" },
      daTile("Tip mass", kg(m.total), "what a hand or a part hitting the tool along the push feels: the whole arm and its rotors, lumped at the tip", "1 / (uᵀ J M⁻¹ Jᵀ u): M the arm's mass matrix with each rotor's Jm N² on its joint, J the tip's Jacobian, u the push direction", "lower is safer in a collision; it changes with the pose and the direction"),
      daTile("Links alone", kg(m.links), "the same without the rotors: what the arm's own metal and plastic give", "the same formula with M from the URDF's links only", "the floor: no drive choice gets below it"),
      daTile("Rotors add", m.rotor_share === null ? "–" : `${Math.round(m.rotor_share * 100)} %`, "the part of the tip mass the spinning motors add, seen through their gearing (Jₘ N²)", "(tip mass − links alone) / tip mass", "high (over 50 %): the gearing, not the arm, sets how heavy the tip feels; a lower ratio or a lighter rotor brings it down", m.rotor_share > 0.5 ? "mid" : ""),
      daTile("Give", c.give_mm_per_n === 0 ? "none (rigid)" : `${daNum(c.give_mm_per_n, 3)} mm/N`, "how far the tip moves per newton of a light push: the slope at this pose", "uᵀ J K⁻¹ Jᵀ u: K the joints' stiffness (each drive's position gain kp, the k column)", "a soft tip is safer to touch but less precise under load; the share column shows which joint gives"),
      (() => { const D = r.deflection; if (!D || D.error || c.give_mm_per_n === 0) return null;
        const B = daPushBody(), where = B.link ? ` on ${B.link}${B.point && B.point.some((x) => x) ? ` at [${B.point.map((x) => daNum(x * 1000, 3)).join(", ")}] mm` : ""}` : "";
        const label = D.torque_nm > 0 || B.link ? "Under the Disturb push" : `Under ${daNum(D.force_n, 3)} N`, alongF = D.force_n > 0;
        const more = alongF && D.linear_along_mm > 1e-6 ? D.along_mm / D.linear_along_mm - 1 : 0;
        return daTile(label, D.converged ? `${daNum(alongF ? D.along_mm : D.moved_mm, 3)} mm` : "folds",
          D.converged ? `how far the point pushed${where} really moves${alongF ? " along the force" : ""} under the Disturb card's push${Math.abs(more) >= 0.02 ? `: ${more > 0 ? "+" : "−"}${Math.round(Math.abs(more) * 100)} % against the slope (${daNum(D.linear_along_mm, 3)} mm)` : ", as the slope says"}; ${daNum(D.moved_mm, 3)} mm in all` : "no balance: the drives cannot hold the arm against this push",
          "the balance K (x − q) + g(x) − g(q) = J(x)ᵀ F solved as it is (Newton), the arm bent: its lever grows and gravity pulls further as it bends. The same as the Disturb push in the simulator", "this, not the slope, is what a hard push does; for a light one they are within a few per cent (the slope counts the drives' springs alone, not gravity's pull)",
          D.converged && more > 0.2 ? "mid" : ""); })(),
      daTile("Twist", `${daNum(c.about_u_deg_per_nm, 3)} °/N·m`, "how far the tool turns per N·m twisting it about the push direction", "the rotation rows of J K⁻¹ Jᵀ, about u", "high: the wrist is soft to a twist")),
    r.singular ? h("div", { class: "hs-tags" }, h("span", { class: "hs-tag bad", title: "the arm cannot move the tip in every direction here" }, "near a singularity: the numbers along the lost direction are not meaningful")) : null,
    h("div", { class: "tscroll" }, h("table", { class: "t compact da-tab" }, h("tr", {}, ...head.map(([x, tip]) => h("th", { title: tip }, ...(Array.isArray(x) ? x : [x])))), ...rows)),
    h("div", { class: "hint" }, "J", h("sub", {}, "m"), ", N and k are what-ifs: a blank field uses the value in grey (the Drives card's); a change here does not touch the actuator file."),
    h("dl", { class: "da-gloss" },
      ...[[J("m"), "the motor's rotor inertia, on the motor side of the gearbox.", "From the datasheet (1 kg·cm² = 10⁻⁴ kg·m²)."],
        [[h("i", {}, "N")], "the reduction: the motor turns N times per joint turn.", "Higher N: more torque, but the rotor feels N² heavier."],
        [J("ref"), "the rotor’s inertia as the joint feels it: Jₘ × N².", "Compare it with the next column."],
        [J("link"), "the arm's own inertia about this joint, at this pose: the diagonal of the mass matrix M(q).", "It changes as the arm reaches out or folds."],
        [[...J("ref"), " / ", ...J("link")], "which one the joint has to move.", "Above 1: the motor's rotor, not the arm, sets how heavy the joint is. A wrist with 20 has a drive far heavier than its link."],
        [[h("i", {}, "k")], "how stiffly the drive holds its joint: the position gain kp, N·m per radian.", "Low k: soft and safe to touch, but sags under load."],
        [[h("i", {}, "τ"), " per N"], "the torque this joint feels for 1 N at the tool along the push: the push direction times the Jacobian column.", "Near 0: this joint does not take the push (it is on the push's line)."],
        [["give"], "how far the tool moves per newton because this joint gives (τ per N)² / k, and its share of the total.", "The joint with the largest share is the one to stiffen."]]
        .flatMap(([t, what, read]) => [h("dt", {}, ...t), h("dd", {}, what, " ", h("span", { class: "hint" }, read))])),
    h("details", { class: "how", ...(DA.how ? { open: "" } : {}), ontoggle: (ev) => { DA.how = ev.target.open; } }, h("summary", {}, "How these are found, and how to read them"),
      h("div", {}, h("p", {}, h("b", {}, "The push. "), "The Disturb card's force sets the direction u (no force set: straight down). Every number is for the pose the arm is in now, and changes as it moves (live: recalculated every half second)."),
        h("p", {}, h("b", {}, "Tip mass. "), "If something hits the tool along u, the arm resists as if a point mass m sat at the tip: m = 1 / (uᵀ J M⁻¹ Jᵀ u). M is the arm's mass matrix (Pinocchio, from the URDF) with each joint's reflected rotor inertia Jm N² added on its diagonal; J the tool's Jacobian. A collision's force grows with the square root of this mass, so it is the number for a safe stop."),
        h("p", {}, h("b", {}, "Links alone and rotors add. "), "The same without the rotors: the arm's own share. The difference is what the motors add through the gearing. A 9:1 drive multiplies its rotor's inertia by 81, a 40:1 by 1600."),
        h("p", {}, h("b", {}, "Give and twist. "), "Each drive holds its joint like a spring of stiffness k (its position gain kp). The tool then moves J K⁻¹ Jᵀ per unit force: the give along u in mm/N, the twist in °/N·m. The table's share column says which joint gives most."),
        h("p", {}, h("b", {}, "Under the push. "), "The give is a slope: the drives' springs alone, for a light push. The arm really settles where the springs, gravity and the push balance, K (x − q) + g(x) − g(q) = J(x)ᵀ F, solved as it is: gravity's pull changing as the joints turn adds a few per cent, and a hard push bends the arm enough that its lever grows, which adds more. On the reBot (arm out, pushed down) 5 N moves the tip 4.3 mm against the slope's 3.9; 50 N moves it 66 mm against 39. The simulated Disturb push lands within 0.03° of this balance on every joint.")))); 
}

document.addEventListener("DOMContentLoaded", () => {
  for (const k of ["fx", "fy", "fz"]) { const e = $("#ds-" + k); if (e) e.addEventListener("change", () => daRun(true)); }
  setInterval(() => { studyGate(); daRun(false); }, 500);
});

// the history of the tip's mass and give over the last seconds, like the joint monitor: the mass (total and the links alone) in one chart, the give in another
function daPlots() {
  const hist = DA.hist, W = 440, H = 96, x0 = 34, x1 = W - 6, y0 = 8, y1 = H - 16, ns = "http://www.w3.org/2000/svg";
  const mk = (tag, a, text) => { const e = document.createElementNS(ns, tag); for (const k in a) e.setAttribute(k, a[k]); if (text) e.textContent = text; return e; };
  const t1 = hist.length ? hist[hist.length - 1].t : 0, t0 = t1 - DA.win, data = hist.filter((s) => s.t >= t0);
  const chart = (title, unit, series) => {
    let top = 0; data.forEach((s) => series.forEach(([k]) => { if (Number.isFinite(s[k]) && s[k] > top) top = s[k]; }));
    top = top > 0 ? top * 1.15 : 1;
    const X = (t) => x0 + (t - t0) / DA.win * (x1 - x0), Y = (v) => y1 - Math.min(v, top) / top * (y1 - y0);
    const svg = mk("svg", { viewBox: `0 0 ${W} ${H}`, width: "100%", style: "display:block" });
    [0, 0.5, 1].forEach((f) => svg.append(mk("line", { x1: x0, x2: x1, y1: Y(top * f), y2: Y(top * f), stroke: "currentColor", opacity: ".15" }), mk("text", { x: x0 - 3, y: Y(top * f) + 3, "text-anchor": "end", "font-size": 9, fill: "currentColor" }, daNum(top * f, 2))));
    [0, 0.5, 1].forEach((f) => svg.append(mk("text", { x: x0 + f * (x1 - x0), y: H - 3, "text-anchor": f === 0 ? "start" : f === 1 ? "end" : "middle", "font-size": 9, fill: "currentColor" }, `${(-DA.win * (1 - f)).toFixed(0)} s`)));
    const step = Math.max(1, Math.floor(data.length / 220));
    series.forEach(([k, ink, name], si) => {
      const pts = []; for (let i = 0; i < data.length; i += step) if (Number.isFinite(data[i][k])) pts.push(`${X(data[i].t).toFixed(1)},${Y(data[i][k]).toFixed(1)}`);
      if (pts.length > 1) svg.append(mk("polyline", { points: pts.join(" "), fill: "none", stroke: ink, "stroke-width": 1.5, "stroke-dasharray": si ? "4 3" : "" }));
    });
    return h("div", { class: "da-plot" }, h("div", { class: "hint" }, title, " ", ...series.map(([, ink, name]) => h("span", { style: `color:${ink}` }, "● " + name + " "))), svg);
  };
  if (data.length < 2) return h("div", { class: "hint" }, "collecting history…");
  return h("div", { class: "da-plots" }, chart("tip mass, kg", "kg", [["mass", "#2563eb", "total"], ["links", "#6b7280", "links alone"]]), chart("give, mm per N", "mm/N", [["give", "#d97706", "give"]]));
}
