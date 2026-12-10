// World Studio: the Line tab. robotnode line (the project's conveyors moving parcels, MuJoCo): its state as it
// comes (the units: motors, sources, chutes, sensors; the PLC programs and their logs), and commands (line_command:
// robotnode/flow/flow.py's Flow.command fields). Rows are made when the units change; their values updated in place.
"use strict";

const LN_CONV = ["belt", "roller", "curved_belt", "curved_roller", "diverter", "wheel_sorter", "elevator"];
const lnState = () => (S.live && S.live.line) || (st() && st().line);
const lnCmd = (params) => act("line_command", { params });
const num1 = (x, d = 2) => (x === null || x === undefined ? "–" : Number(x).toFixed(d));

function lnValue(u) {
  if (u.kind === "source") return `${u.on ? "on" : "off"} · ${u.spawned} out · ${u.active}/${u.pool} on the line`;
  if (u.kind === "chute") return `${u.count} in${u.mode === "keep" ? ` · ${u.inside}/${u.capacity}` : ""}${u.full ? " · FULL" : ""}`;
  if (u.kind === "ir_sensor" || u.kind === "laser_banner") return `${u.blocked ? "blocked" : "clear"} · ${u.edges} seen`;
  let v = u.speed !== undefined ? `${num1(u.speed)} m/s` : u.run !== undefined ? (u.run ? "running" : "stopped") : "";
  if (u.kind === "diverter") v += ` · stroke ${num1(u.stroke, 2)}`;
  if (u.kind === "wheel_sorter") v += ` · steer ${num1((u.steer || [0])[0], 0)}°`;
  if (u.kind === "elevator") v += ` · level ${num1(u.level, 2)}`;
  return v;
}

// the line's own card (the world card in Explore): status, the line-wide commands, the PLC programs.
// Each conveyor, source, chute and sensor is a device: its controls are its card in Explore.
function lineCard() {
  const L = lnState();
  if (!L) return null;
  return h("div", { class: "ln-card" },
    h("div", { class: "section-title" }, "line ", h("span", { class: "hint" }, `robotnode line ${L.name}`)),
    h("div", { id: "ln-status", class: "tp-run" }),
    h("div", { class: "sel-actions" },
      h("button", { class: "btn small", title: "every source puts parcels on", onclick: () => lnCmd({ sources: true }) }, "Sources on"),
      h("button", { class: "btn small", title: "no new parcels", onclick: () => lnCmd({ sources: false }) }, "Sources off"),
      h("button", { class: "btn small", title: "every parcel off the line", onclick: () => lnCmd({ clear: true }) }, "Clear parcels"),
      h("button", { class: "btn small danger", title: "the line back to its start (time 0, counts 0)", onclick: () => { if (confirm("Reset the line: time 0, every count 0, no parcels?")) act("line_reset"); } }, "Reset")),
    h("div", { id: "ln-warn" }),
    h("div", { class: "section-title" }, "PLC programs ", h("span", { class: "hint" }, "step(io) every scan")),
    h("div", { id: "ln-ctrl" }));
}

function renderLineLive() {
  const L = lnState(), tc = $("#tab-ln");
  if (tc) { tc.textContent = L && L.up ? "●" : ""; tc.className = "count" + (L && L.up ? " ok" : ""); }
  if (!L || !$("#ln-status") || S.tab !== "explore") return;   // the world card is drawn when Explore opens (renderDetails)
  $("#ln-status").replaceChildren(
    h("span", { class: "pill " + (L.up ? "good" : "neutral") }, L.up ? "running" : "not running: python -m robotnode line PROJECT"),
    L.time !== null && L.time !== undefined ? h("span", { class: "hint" }, `t ${num1(L.time, 1)} s · ${L.parcels} parcels on the line · ${L.commands} commands`) : null);
  $("#ln-warn").replaceChildren(...(L.warnings || []).map((w) => h("div", { class: "issue warning" }, h("b", {}, "line"), w)));
  const sig = (L.controllers || []).map((c) => c.file + c.running + c.error + (c.log || []).length + (c.log || []).slice(-1).map((x) => x.text).join("")).join();
  if ($("#ln-ctrl").dataset.sig !== sig) {
    $("#ln-ctrl").dataset.sig = sig;
    $("#ln-ctrl").replaceChildren(...((L.controllers || []).length ? L.controllers.map((c) => h("div", {},
      h("div", { class: "tp-run" }, h("b", {}, c.file.split("/").pop()), h("span", { class: "pill " + (c.error ? "bad" : c.running ? "good" : "neutral") }, c.error ? "error" : c.running ? "running" : "stopped")),
      c.error ? h("div", { class: "issue error" }, h("b", {}, "error"), c.error) : null,
      (c.log || []).length ? h("div", { class: "ln-log" }, ...c.log.map((x) => h("div", {}, `${num1(x.t, 2)} ${x.level}: ${x.text}`))) : null))
      : [h("div", { class: "empty" }, "No PLC program (line: controllers:).")]));
  }
}

function lineLive(L) {
  if (!st()) return;
  st().line = L;
  if (typeof updateDevices === "function") queueMicrotask(updateDevices);
  renderLineLive();
  if (typeof dmLive === "function") dmLive(L);
}
