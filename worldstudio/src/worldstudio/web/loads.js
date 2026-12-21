// The Control tab's Bearing loads card: what each joint's bearings and housing carry (the overturning moment, the radial load of each bearing, the
// shear and the axial force), from the simulator's own 6-DOF joint reaction (robotnode/joint_loads.py). Off by default (runner.joint_loads in the
// robot's config: a sensor per joint costs simulator time); the largest values are kept since Reset (every frame the runner sends, not only the shown).
const JLC = { at: 0, sig: "" };

function jlLevel(f) { return f === null || f === undefined ? "" : f > 1 ? " sf-bad" : f > 0.8 ? " sf-warn" : " sf-ok"; }

function jlRender() {
  const card = $("#jl-card");
  if (!card || S.tab !== "control") return;
  const now = performance.now();
  if (now - JLC.at < 300) return;
  JLC.at = now;
  const name = typeof mnRobotName === "function" ? mnRobotName() : null, R = name && robotCard(name);
  if (!R) return;
  const lv = rLive(name), L = lv && lv.loads, on = !!R.joint_loads;
  const sig = name + "|" + on;
  if (JLC.sig !== sig) {
    JLC.sig = sig;
    $("#jl-off").classList.toggle("hidden", on);
    $("#jl-on").classList.toggle("hidden", !on);
    $("#jl-name").textContent = on ? "" : " (off)";
  }
  if (!on) return;
  const fmt = (v, d = 1) => (v === null || v === undefined ? "–" : (+v).toFixed(d));
  const pct = (f) => (f === null || f === undefined ? "–" : `${Math.round(f * 100)} %`);
  const cell = (text, f, tip) => h("td", { class: "mono" + jlLevel(f), title: tip || "" }, text);
  const rows = (L && L.joints) || [];
  const hasRating = rows.some((r) => r.rated.moment || r.rated.radial);
  $("#jl-table").replaceChildren(
    h("tr", {}, h("th", {}), h("th", { colspan: 3, class: "grp", title: "the torque that tips the joint off its axis: carried by the bearings and the housing" }, "overturning moment N m"),
      h("th", { colspan: 3, class: "grp", title: "the radial load of the more loaded of the two bearings (statics: shear and moment shared by the pair)" }, "bearing radial N"),
      h("th", { colspan: 2, class: "grp", title: "the largest since Reset" }, "peak")),
    h("tr", {}, h("th", {}, "joint"), h("th", {}, "now"), h("th", {}, "peak"), h("th", { title: "the peak against the rated moment" }, "of rated"),
      h("th", {}, "now"), h("th", {}, "peak"), h("th", { title: "the peak against the rated radial load of a bearing" }, "of rated"), h("th", { title: "the force across the axis" }, "shear N"), h("th", { title: "the force along the axis" }, "axial N")),
    ...rows.map((r) => {
      const n = r.now, p = r.peak, rr = r.rated;
      return h("tr", {}, h("td", { title: r.joint }, r.joint.replace(/_joint$/, "")),
        h("td", { class: "mono" }, n ? fmt(n.moment, 2) : "–"), h("td", { class: "mono" }, p ? fmt(p.moment, 2) : "–"),
        cell(p ? pct(p.share.moment) : "–", p && p.share.moment, rr.moment ? `rated moment ${+rr.moment.toFixed(2)} N m` : "no rated_moment (bearings: in the config)"),
        h("td", { class: "mono" }, n ? fmt(n.bearing) : "–"), h("td", { class: "mono" }, p ? fmt(p.bearing) : "–"),
        cell(p ? pct(p.share.bearing) : "–", p && p.share.bearing, rr.radial ? `rated radial load ${+rr.radial.toFixed(0)} N a bearing` : "no rated_radial (bearings: in the config)"),
        h("td", { class: "mono" }, p ? fmt(p.shear) : "–"), h("td", { class: "mono" }, p ? fmt(p.axial) : "–"));
    }));
  const worst = L && L.worst, w = worst && rows.find((r) => r.joint === worst);
  const wp = w && w.peak, lvl = wp && wp.share.moment;
  $("#jl-bn").replaceChildren(
    w ? h("span", { class: "pill " + (lvl > 1 ? "bad" : lvl > 0.8 ? "mid" : "good"), title: "the joint whose peak overturning moment is the largest share of its rating" },
      `tightest: ${worst.replace(/_joint$/, "")} ${pct(lvl)} of its rated moment`) : null,
    !hasRating && rows.length ? h("span", { class: "hint" }, "no ratings given: add bearings: (span, rated_radial, rated_axial, rated_moment) to the robot's config to see the shares") : null,
    !rows.some((r) => r.now) ? h("span", { class: "hint" }, "waiting for the runner's sensors") : null);
}

document.addEventListener("DOMContentLoaded", () => {
  $("#jl-reset").onclick = () => act("loads_reset");
  setInterval(jlRender, 300);
});
