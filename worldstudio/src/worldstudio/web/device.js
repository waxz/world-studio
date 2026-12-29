// World Studio: the live device card (Explore: an asset selected). The line's unit for the asset (robotnode/flow:
// Unit.state) shown as it comes, with the manual triggers of its kind (line_command): a control panel's buttons
// (press, or hold) and lamps; a conveyor's run and speed; a source, a pallet, a chute; a sensor's count.
"use strict";

const DV_COLORS = { green: "#22b35a", red: "#dc2626", yellow: "#f5c518", amber: "#f59e0b", blue: "#2563eb", white: "#e5e7eb", black: "#374151", gray: "#8b95a3" };
const dvItems = (text) => String(text || "").replace(/;/g, ",").split(",").map((x) => x.trim()).filter(Boolean)
  .map((x) => { const [n, c] = x.split(":").map((y) => y.trim()); return { name: n, color: (c || "green").toLowerCase() }; });
const dvUnit = (id) => ((S.live && S.live.line) || (st() && st().line) || {}).units?.[id];
const dvCmd = (params) => act("line_command", { params });

// The node that runs the line is the project's: "cell" (robots and line together) or "line" (a line alone), whatever the project calls it
function lineNodeName() {
  const nodes = (st() && st().studio && st().studio.nodes && st().studio.nodes.nodes) || [];
  const names = nodes.map((n) => n.name);
  return ["cell", "line"].find((n) => names.includes(n)) || (nodes.find((n) => /cell|line/i.test(n.name) && !n.task) || {}).name || null;
}
async function restartNode(msg) {   // the line's node stopped and started again (the project file already written)
  const node = lineNodeName();
  if (!node) return;
  await act("nodes_stop", { names: [node] });
  const r = await act("nodes_start", { names: [node] });
  if (r && r.ok !== false) toast("info", `${msg}: ${node} restarted`);
}
async function restartLine() {   // the project written, the line's node stopped and started again: it reads the project's assets afresh
  const node = lineNodeName();
  if (!node) { toast("error", "no node of this project runs the line (nodes: cell or line)"); return; }
  const saved = await act("save");
  if (saved && saved.ok === false) return;
  await act("nodes_stop", { names: [node] });
  const r = await act("nodes_start", { names: [node] });
  if (r && r.ok !== false) toast("info", `${node} restarted: the line has the new assets`);
}
// the world's assets a line has a unit for (conveyors, sources, chutes, sensors, panels) that the running line does not have yet
const LINE_KINDS = new Set(["belt", "roller", "curved_belt", "curved_roller", "diverter", "wheel_sorter", "elevator", "source", "chute",
  "ir_sensor", "laser_banner", "control_panel", "pusher", "stack_light"]);
function lineStale() {
  const L = (S.live && S.live.line) || (st() && st().line);
  if (!L || !L.up || !st() || !st().world) return [];
  // missing from the line, or there with another mounting (a banner turned from side to top is a different set of beams)
  return st().world.assets.filter((a) => {
    if (!(a.machine ?? LINE_KINDS.has(a.kind))) return false;   // (an asset from files: whether it moves or carries)
    const u = (L.units || {})[a.name];
    return !u || (a.kind === "laser_banner" && u.mount !== undefined && u.mount !== ((a.params || {}).mount || "side"));
  }).map((a) => a.name);
}

function buildDevice(a, params) {
  const id = a.name, u0 = dvUnit(id), L = (S.live && S.live.line) || (st() && st().line);
  const box = h("div", { class: "dev-card", "data-dev": id });
  if (!L || !L.up) return h("div", { class: "hint dev-off", "data-devoff": id }, "The line is not running: start the cell's nodes (Run) for live states and manual triggers.");
  const stale = !u0 && a.kind === "control_panel";  // a panel the line has not got yet: its buttons and lamps shown, off
  const u = u0 || (stale ? { kind: "control_panel", buttons: {}, leds: {}, presses: {} } : null);
  const apply = () => h("button", { class: "btn small primary", title: "write the project file, then restart the node that runs the line so it has this asset", onclick: restartLine }, "Save and restart the line");
  if (!u) return h("div", { class: "dev-off", "data-devoff": id }, h("div", { class: "hint" }, "The running line does not have this asset yet: save the project and restart the cell's nodes."), h("div", { class: "sel-actions" }, apply()));
  if (stale) box.append(h("div", { class: "dev-off", "data-devoff": id }, h("div", { class: "hint" }, "Added since the line started: its buttons work once the line has it."), h("div", { class: "sel-actions" }, apply())));
  const row = (label, ...c) => h("div", { class: "dev-row" }, h("span", { class: "k" }, label), h("span", { class: "dv-ctl" }, ...c));
  const kind = u.kind;
  const actuators = () => {   // a machine from files: each actuator's positions as buttons, or the value it goes to
    for (const [n, a] of Object.entries(u.actuators || {})) {
      const names = Object.keys(a.positions || {});
      box.append(row(n, ...names.map((p) => h("button", { class: "btn small", onclick: () => dvCmd({ element: id, [n]: p }) }, p)),
        ...(names.length ? [] : [h("input", { class: "num tiny", type: "number", step: a.unit === "m" ? "0.05" : "5", value: a.set[0], onchange: (ev) => dvCmd({ element: id, [n]: +ev.target.value }) }), h("small", {}, a.unit)])));
    }
  };
  if (kind === "control_panel") {
    const bts = dvItems(params.buttons), leds = dvItems(params.leds);
    if (bts.length) box.append(row("buttons", ...bts.map((b) => h("button", { class: "dv-btn", "data-btn": b.name, disabled: stale ? true : null, title: `press ${b.name} (click: a press of ${params.press_time ?? 0.5} s; Shift+click: hold until clicked again)`,
      onclick: (ev) => {
        const held = (dvUnit(id) || {}).buttons?.[b.name];
        if (ev.shiftKey || held) dvCmd(held ? { element: id, release: b.name } : { element: id, press: b.name, seconds: 0 });
        else dvCmd({ element: id, press: b.name });
      } }, h("i", { style: `background:${DV_COLORS[b.color] || DV_COLORS.gray}` }), b.name, h("small", { "data-presses": b.name }, "0")))));
    if (leds.length) box.append(row("lamps", ...leds.map((l) => h("button", { class: "dv-led", "data-led": l.name, disabled: stale ? true : null, title: `${l.name}: click to force it on or off (the PLC writes it again at its next scan)`,
      style: `--c:${DV_COLORS[l.color] || DV_COLORS.gray}`, onclick: () => dvCmd({ element: id, led: l.name, lit: !(dvUnit(id) || {}).leds?.[l.name] }) }, h("i"), l.name))));
    box.append(h("div", { class: "hint" }, "Buttons are the PLC's inputs, lamps its outputs. Shift+click holds a button down. In the 3D view, a click on a button of the chosen panel presses it."));
  } else if (["belt", "roller", "curved_belt", "curved_roller", "diverter", "wheel_sorter", "elevator"].includes(kind) || u.speed !== undefined) {
    box.append(row("state", h("span", { "data-v": "state" }, "")),
      row("run", h("label", { class: "switch mini" }, h("input", { type: "checkbox", "data-run": "1", checked: u.run !== false ? true : null, onchange: (ev) => dvCmd({ element: id, run: ev.target.checked }) }), h("span"))),
      row("set speed", h("input", { class: "num tiny", type: "number", step: "0.1", value: u.set ?? u.speed ?? 0.5, onchange: (ev) => dvCmd({ element: id, speed: +ev.target.value }) }), h("small", {}, "m/s")));
    if (kind === "diverter") box.append(row("paddle", h("button", { class: "btn small", onclick: () => dvCmd({ element: id, push: true }) }, "Push"), h("button", { class: "btn small ghost", onclick: () => dvCmd({ element: id, push: false }) }, "Back")));
    if (kind === "wheel_sorter") box.append(row("steer", h("input", { type: "range", min: -60, max: 60, step: 5, value: (u.steer_set || [0])[0], onchange: (ev) => dvCmd({ element: id, steer: +ev.target.value }) }), h("button", { class: "btn small ghost", onclick: () => dvCmd({ element: id, steer: 0 }) }, "straight")));
    if (kind === "elevator") box.append(row("level", h("select", { onchange: (ev) => dvCmd({ element: id, level: +ev.target.value }) }, ...Array.from({ length: u.levels || 2 }, (_, k) => h("option", { value: k, selected: Math.round(u.level_set || 0) === k ? true : null }, `level ${k}`)))));
    actuators();
  } else if (kind === "machine") {   // (nothing on it carries: only its actuators)
    box.append(row("state", h("span", { "data-v": "state" }, "")));
    actuators();
  } else if (kind === "source" || kind === "pallet") {
    box.append(row("state", h("span", { "data-v": "state" }, "")),
      row("on", h("label", { class: "switch mini" }, h("input", { type: "checkbox", "data-on": "1", checked: u.on ? true : null, onchange: (ev) => dvCmd({ element: id, on: ev.target.checked }) }), h("span"))));
    if (kind === "pallet") box.append(row("pallet", h("button", { class: "btn small", onclick: () => dvCmd({ element: id, refill: true }) }, "Refill")));
    if (kind === "source") box.append(row("release", h("input", { class: "num tiny", type: "number", step: "0.5", min: "0.1", value: 2, onchange: (ev) => dvCmd({ element: id, interval: +ev.target.value }) }), h("small", {}, "s apart")));
  } else if (kind === "chute") {
    box.append(row("state", h("span", { "data-v": "state" }, "")),
      row("actions", h("button", { class: "btn small", onclick: () => dvCmd({ element: id, empty: true }) }, "Empty"), h("button", { class: "btn small ghost", onclick: () => dvCmd({ element: id, reset_count: true }) }, "Reset count")));
  } else if (kind === "ir_sensor" || kind === "laser_banner") {
    box.append(row("state", h("span", { "data-v": "state" }, "")), row("count", h("button", { class: "btn small ghost", onclick: () => dvCmd({ element: id, reset_count: true }) }, "Reset count")));
  } else {
    box.append(row("state", h("span", { "data-v": "state" }, "")));
  }
  box.append(h("div", { class: "hint", "data-v": "notes" }, ""));
  return box;
}

function updateDevices() {
  const off = document.querySelector("[data-devoff]");
  if (off) { const l = (S.live && S.live.line) || (st() && st().line); if (l && l.up && dvUnit(off.dataset.devoff)) return renderDetails(); }
  for (const el of document.querySelectorAll("[data-dev]")) {
    const id = el.dataset.dev, u = dvUnit(id);
    if (!u) continue;
    if (u.kind === "control_panel") {
      for (const b of el.querySelectorAll("[data-btn]")) {
        const on = !!(u.buttons || {})[b.dataset.btn];
        b.classList.toggle("down", on);
        const p = b.querySelector("[data-presses]"); if (p) p.textContent = String((u.presses || {})[b.dataset.btn] || 0);
      }
      for (const l of el.querySelectorAll("[data-led]")) l.classList.toggle("lit", !!(u.leds || {})[l.dataset.led]);
    } else {
      const v = el.querySelector('[data-v="state"]');
      if (v) v.textContent = typeof lnValue === "function" ? lnValue(u) : "";
      const r = el.querySelector("[data-run]"); if (r && document.activeElement !== r && u.run !== undefined) r.checked = !!u.run;
      const o = el.querySelector("[data-on]"); if (o && document.activeElement !== o) o.checked = !!u.on;
    }
    const n = el.querySelector('[data-v="notes"]');
    if (n) n.textContent = u.notes ? Object.entries(u.notes).map(([k, x]) => `${k}: ${x}`).join(" · ") : "";
  }
}
