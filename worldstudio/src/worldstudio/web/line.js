// World Studio: the Line tab. robotnode line (the project's conveyors moving parcels, MuJoCo): its state as it
// comes (the units: motors, sources, chutes, sensors; the PLC programs and their logs), and commands (line_command:
// robotnode/flow/flow.py's Flow.command fields). Rows are made when the units change; their values updated in place.
"use strict";

const LN_CONV = ["belt", "roller", "curved_belt", "curved_roller", "diverter", "wheel_sorter", "elevator"];
const lnState = () => (S.live && S.live.line) || (st() && st().line);
const lnCmd = (params) => act("line_command", { params });
const num1 = (x, d = 2) => (x === null || x === undefined ? "–" : Number(x).toFixed(d));

function lnRow(id, u, ctl, note) {
  return h("div", { class: "ln-row", "data-unit": id },
    h("span", { class: "nm", title: id }, id, h("small", {}, u.kind.replace("_", " "))),
    h("span", { class: "val", "data-val": id }, ""), h("span", { class: "ctl" }, ...ctl),
    h("span", { class: "note", "data-note": id }, ""));
}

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

function renderLine() {
  const L = lnState();
  $("#tab-line").classList.toggle("off", !L);
  if (!L) {
    $("#ln-who").textContent = "no line: add line: to the project (robotnode line)";
    for (const id of ["#ln-conv", "#ln-flow", "#ln-sens", "#ln-ctrl", "#ln-status"]) $(id).replaceChildren();
    return;
  }
  $("#ln-who").textContent = `robotnode line ${L.name}`;
  const units = L.units || {};
  const ids = Object.keys(units);
  const sig = ids.map((id) => id + units[id].kind).join();
  if ($("#ln-conv").dataset.sig !== sig) {
    $("#ln-conv").dataset.sig = sig;
    const conv = [], flow = [], sens = [];
    for (const id of ids) {
      const u = units[id];
      if (LN_CONV.includes(u.kind)) {
        const ctl = [
          h("input", { class: "num tiny", type: "number", step: "0.1", value: u.set ?? u.speed ?? 0.5, title: "set speed, m/s (negative: reverse)",
            onchange: (ev) => lnCmd({ element: id, speed: +ev.target.value }) }),
          h("label", { class: "switch mini" }, h("input", { type: "checkbox", checked: u.run !== false, "data-run": id,
            onchange: (ev) => lnCmd({ element: id, run: ev.target.checked }) }), h("span"), "run")];
        if (u.kind === "diverter") ctl.push(h("button", { class: "btn small", onclick: () => lnCmd({ element: id, push: true }) }, "Push"),
          h("button", { class: "btn small ghost", onclick: () => lnCmd({ element: id, push: false }) }, "Back"));
        if (u.kind === "wheel_sorter") ctl.push(h("input", { type: "range", min: -60, max: 60, step: 5, value: (u.steer_set || [0])[0], title: "steer, degrees (+: left)",
          onchange: (ev) => lnCmd({ element: id, steer: +ev.target.value }) }), h("button", { class: "btn small ghost", onclick: () => lnCmd({ element: id, steer: 0 }) }, "straight"));
        if (u.kind === "elevator") ctl.push(h("select", { onchange: (ev) => lnCmd({ element: id, level: +ev.target.value }) },
          ...Array.from({ length: u.levels || 2 }, (_, k) => h("option", { value: k, selected: Math.round(u.level_set || 0) === k ? true : null }, `level ${k}`))));
        conv.push(lnRow(id, u, ctl));
      } else if (u.kind === "source" || u.kind === "pallet") {
        flow.push(lnRow(id, u, [h("label", { class: "switch mini" }, h("input", { type: "checkbox", checked: !!u.on, "data-on": id,
          onchange: (ev) => lnCmd({ element: id, on: ev.target.checked }) }), h("span"), "on"),
          u.kind === "source" ? h("input", { class: "num tiny", type: "number", step: "0.5", min: "0.1", value: 2, title: "s between parcels",
            onchange: (ev) => lnCmd({ element: id, interval: +ev.target.value }) }) : null]));
      } else if (u.kind === "chute") {
        flow.push(lnRow(id, u, [h("button", { class: "btn small", onclick: () => lnCmd({ element: id, empty: true }) }, "Empty"),
          h("button", { class: "btn small ghost", onclick: () => lnCmd({ element: id, reset_count: true }) }, "0")]));
      } else if (u.kind === "ir_sensor" || u.kind === "laser_banner") {
        sens.push(lnRow(id, u, [h("span", { class: "pill", "data-blk": id }, ""),
          h("button", { class: "btn small ghost", onclick: () => lnCmd({ element: id, reset_count: true }) }, "0")]));
      }
    }
    $("#ln-conv").replaceChildren(...(conv.length ? conv : [h("div", { class: "empty" }, "No conveyors in the world (Design: Assets).")]));
    $("#ln-flow").replaceChildren(...(flow.length ? flow : [h("div", { class: "empty" }, "No sources or chutes.")]));
    $("#ln-sens").replaceChildren(...(sens.length ? sens : [h("div", { class: "empty" }, "No sensors.")]));
  }
  renderLineLive();
}

function renderLineLive() {
  const L = lnState();
  if (!L) return;
  $("#ln-status").replaceChildren(
    h("span", { class: "pill " + (L.up ? "good" : "neutral") }, L.up ? "running" : "not running: python -m robotnode line PROJECT"),
    L.time !== null && L.time !== undefined ? h("span", { class: "hint" }, `t ${num1(L.time, 1)} s · ${L.parcels} parcels on the line · ${L.commands} commands`) : null);
  $("#ln-warn").replaceChildren(...(L.warnings || []).map((w) => h("div", { class: "issue warning" }, h("b", {}, "line"), w)));
  for (const [id, u] of Object.entries(L.units || {})) {
    const v = document.querySelector(`[data-val="${CSS.escape(id)}"]`);
    if (v) v.textContent = lnValue(u);
    const n = document.querySelector(`[data-note="${CSS.escape(id)}"]`);
    if (n) n.textContent = u.notes ? Object.entries(u.notes).map(([k, x]) => `${k}: ${x}`).join(" · ") : "";
    const b = document.querySelector(`[data-blk="${CSS.escape(id)}"]`);
    if (b) { b.textContent = u.blocked ? "blocked" : "clear"; b.className = "pill " + (u.blocked ? "bad" : "good"); }
    const r = document.querySelector(`[data-run="${CSS.escape(id)}"]`);
    if (r && document.activeElement !== r && u.run !== undefined) r.checked = !!u.run;
    const o = document.querySelector(`[data-on="${CSS.escape(id)}"]`);
    if (o && document.activeElement !== o) o.checked = !!u.on;
  }
  const sig = (L.controllers || []).map((c) => c.file + c.running + c.error + (c.log || []).length + (c.log || []).slice(-1).map((x) => x.text).join("")).join();
  if ($("#ln-ctrl").dataset.sig !== sig) {
    $("#ln-ctrl").dataset.sig = sig;
    $("#ln-ctrl").replaceChildren(...((L.controllers || []).length ? L.controllers.map((c) => h("div", {},
      h("div", { class: "tp-run" }, h("b", {}, c.file.split("/").pop()), h("span", { class: "pill " + (c.error ? "bad" : c.running ? "good" : "neutral") }, c.error ? "error" : c.running ? `running · ${c.steps} scans` : "stopped")),
      c.error ? h("div", { class: "issue error" }, h("b", {}, "error"), c.error) : null,
      (c.log || []).length ? h("div", { class: "ln-log" }, ...c.log.map((x) => h("div", {}, `${num1(x.t, 2)} ${x.level}: ${x.text}`))) : null))
      : [h("div", { class: "empty" }, "No PLC program (line: controllers:).")]));
  }
  const tc = $("#tab-ln");
  tc.textContent = L.up ? "●" : ""; tc.className = "count" + (L.up ? " ok" : "");
}

function lineLive(L) {
  if (!st()) return;
  st().line = L;
  if (typeof updateDevices === "function") queueMicrotask(updateDevices);
  if (S.tab === "line") renderLine(); else if (L) { const tc = $("#tab-ln"); tc.textContent = L.up ? "●" : ""; tc.className = "count" + (L.up ? " ok" : ""); }
}

function wireLine() {
  $("#ln-src-on").addEventListener("click", () => lnCmd({ sources: true }));
  $("#ln-src-off").addEventListener("click", () => lnCmd({ sources: false }));
  $("#ln-clear").addEventListener("click", () => lnCmd({ clear: true }));
  $("#ln-reset").addEventListener("click", () => { if (confirm("Reset the line: time 0, every count 0, no parcels?")) act("line_reset"); });
}

wireLine();
if (st()) renderLine();
