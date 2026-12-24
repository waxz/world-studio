// The mirror (mirror.py): the commands to one robot (teleop, control tasks, disturbances) go to others too; and how the robots differ.
"use strict";

const MR = { live: null };
const mrGroup = () => (st() && st().mirror ? st().mirror.group : []);

// the Control tab's robot card: a row per robot (choose it; mirror it; its task and its stop), the same rows and columns whatever runs
function renderMirror() {
  const host = $("#ctl-robots"), bar = $("#mr-bar"), s = st();
  if (!host || !s) return;
  if (noRobot()) { host.dataset.sig = ""; host.replaceChildren(h("span", { class: "hint" }, "no robots in this project" + (s.line ? ": parcels and belts (its line)" : ""))); bar.classList.add("hidden"); return; }
  const me = s.selected, why = (s.mirror && s.mirror.why_not[me]) || {}, group = mrGroup(), names = robotsAll().map((r) => r.name);
  const on = group.includes(me) ? group.filter((n) => n !== me) : [], can = Object.keys(why).filter((n) => !why[n]), several = names.length > 1;
  const sig = JSON.stringify([me, group, why, names.map((n) => { const c = ctlOf(n); return c ? [n, c.kind, c.id, c.state] : n; })]);
  if (host.dataset.sig !== sig) {
    host.dataset.sig = sig;
    const all = can.length > 0 && can.every((n) => on.includes(n));
    host.replaceChildren(
      h("div", { class: "rb-row rb-head" }, h("span", {}, "robot"),
        h("span", { title: "what you send to the robot chosen goes to the ticked ones too: teleop targets, hold, home, teleop and replay tasks, control modes, disturbances, stop. Recordings, load tests and benchmarks stay on their own robot." },
          several ? "mirror" : "", can.length > 1 ? h("button", { class: "btn small ghost", id: "mr-all", title: all ? "no mirror" : `${me}'s commands to every robot that can follow`, onclick: () => act("mirror", { robot: me, to: all ? [] : can }) }, all ? "none" : "all") : null),
        h("span", {}, "task"), h("span")),
      ...robotsAll().map((r) => {
        const n = r.name, c = ctlOf(n), sel = n === me;
        return h("div", { class: "rb-row" + (sel ? " active" : "") },
          h("button", { class: "rb-name", "aria-pressed": String(sel), title: `${n}: ${r.config.path}`, onclick: () => selectRobot(n) },
            h("span", { class: "dot-lg off", "data-rdot": n }), h("span", { class: "rb-label" }, n),
            h("span", { class: "sing-tag hidden", "data-sing": n, title: "this robot's arm is at, or near, a singular pose: some joints' motions cancel at the tool" })),
          sel ? h("span", { class: "hint", title: "the robot you command" }, several ? "commanded" : "")
            : h("label", { class: "switch mini", title: why[n] || `${n} gets ${me}'s commands too. Switching it on moves nothing by itself.` },
              h("input", { type: "checkbox", checked: on.includes(n), disabled: !!why[n], "data-mirror": n, "aria-label": `mirror to ${n}`,
                onchange: (ev) => act("mirror", { robot: me, to: ev.target.checked ? [...on, n] : on.filter((x) => x !== n) }) }), h("span")),
          c ? h("span", { class: "pill " + (c.state === "running" ? "mid" : "neutral"), title: `${c.kind} task ${c.id}: ${c.state}` }, c.kind) : h("span", { class: "hint", title: "no control task: the controller holds the arm" }, "–"),
          h("button", { class: "stop", disabled: !c, "aria-label": `stop ${n}'s task`, title: c ? `stop ${n}'s ${c.kind} task (the arm brought to rest and held)` : "no task to stop",
            onclick: () => { const x = ctlOf(n); if (x) act("tasks_stop", { robot: n, id: x.id }); } }, "■"));
      }));
    bar.classList.toggle("hidden", !several);
    const m = $("#mr-match");
    m.disabled = !on.length;
    m.title = on.length ? `${on.join(", ")} to ${me}'s joint angles (a home task), so that the comparison starts from the same pose` : "switch the mirror on for a robot first";
    m.onclick = () => act("mirror_match", { robot: me });
  }
  if (!on.length) { MR.live = null; mrNote("", group.length ? `${group.join(", ")} mirror each other; ${me} is alone` : "mirror off: each robot takes its own commands"); }
}

function mrNote(cls, text) {   // one line, always there, so that the card keeps its shape; the whole text in its tooltip
  const el = $("#mr-notes");
  if (el.textContent === text) return;
  el.textContent = text; el.title = text; el.className = "hint " + cls;
}

// b's joint k turns as a's (1) or the other way (-1): the server reads it from the two models
const mrSign = (a, b, k) => { const R = MR.live && MR.live.robots; return R && R[a] && R[b] ? R[a].signs[k] * R[b].signs[k] : 1; };

// what differs besides the joints' torques: rows [label, value per robot, decimals, unit, what it is, a note per robot] for the charts' table
function mirrorRows(names) {
  const ev = MR.live;
  if (!ev || !names.every((n) => ev.robots[n])) return [];
  const R = names.map((n) => ev.robots[n]), rows = [];
  if (R.some((r) => r.error && r.error.pos_mm !== undefined)) rows.push(["tool to target", R.map((r) => (r.error ? r.error.pos_mm : null)), 2, "mm", "how far each tool is from the shared target"]);
  if (R.some((r) => r.push_mm !== null)) rows.push(["last push", R.map((r) => r.push_mm), 2, "mm", "the tool's shift from before the last push to where it held the arm", R.map((r) => (r.push_settled === false ? " (moving)" : ""))]);
  const s = R.find((r) => r.springs.length);
  if (s) {
    rows.push(["spring pull", R.map((r) => (r.springs[0] ? r.springs[0].pull : 0)), 0, "N", "the balancer spring's force now"]);
    rows.push([`spring on J${s.springs[0].joint + 1}`, R.map((r) => (r.springs[0] ? r.springs[0].tau : 0)), 2, "N m", "the torque the spring gives this joint, so the motor need not"]);
  }
  return rows;
}

function mirrorLive(ev) {   // the warnings under the mirror's switches: the comparison itself is in the charts
  MR.live = ev;
  if (S.tab !== "control" || !ev || !st() || !ev.robots[st().selected]) return;
  const names = [st().selected, ...ev.group.filter((n) => n !== st().selected)], R = names.map((n) => ev.robots[n]), a = R[0];
  const bad = [], far = [];
  if (a.stuck) bad.push(`${names[0]}: ${a.stuck}`);
  names.slice(1).forEach((n, i) => {
    const r = R[i + 1], gap = r.q && a.q ? Math.max(...r.q.map((v, k) => Math.abs(mrSign(names[0], n, k) * v - a.q[k]))) * DEG : 0;
    if (r.refused) bad.push(`${n} did not follow: ${r.refused}`);
    else if (r.stuck) bad.push(`${n}: ${r.stuck}`);
    else if (isUnreachable(r.message)) bad.push(`${n} cannot reach the target`);
    else if (gap > 0.5) far.push(`${n} by ${gap.toFixed(1)}°`);
  });
  if (bad.length) mrNote("mr-bad", bad.join("; "));
  else if (far.length) mrNote("warn-text", `other joint angles than ${names[0]}: ${far.join(", ")}`);
  else mrNote("", names.length > 2 ? "all in the same pose" : "both in the same pose");
}
