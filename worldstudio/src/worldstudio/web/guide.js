// Finding one's way in a tab with many cards:
//   the jump bar   at the top of every tab with five cards or more, one chip per card (made from the cards' own titles, so a new card
//                  is in it without a list to keep); the chip of the card in view is lit; a folded card opens on the jump
//   the card's ?   a short how-to under the title: what the card answers, then the steps; [[words|#selector]] in a step jump to that
//                  control (the card unfolds, the page scrolls, the control blinks)
//   the pages      the Control tab's cards in four: Operate, Loads, Tests, Setup (data-page); a jump opens the right one
//   Start here     the Control tab's order of work, in jumps
// Uses app.js's helpers ($, $$, h, toast).

const GUIDE = {
  "nav-control": { nav: "Control", what: "What drives the arm: one control task at a time (hold, home, teleop, replay).",
    steps: ["Choose the task: [[Hold, Home, Teleop or Replay|#tk-kind]], then [[Start|#tk-start]].",
      "Teleop: type a [[target|#tp-x]] and [[Send|#tp-send]], or step the tool with the [[jog buttons|#tp-jog]]; [[From the tool|#tp-from]] puts the target where the tool is.",
      "The [[control mode|#cm-panel]] (position, impedance, force…) changes how the arm answers a push; the [[charts|#jm-panel]] over the 3D view show the target, the planned path and the tool.",
      "[[■ Task|#tk-q-stop]] stops the task; the arm is held where it is."] },
  "nav-alongside": { nav: "Disturb", what: "A push on the arm beside the control task: a force (and torque) on a link, for a while.",
    steps: ["Choose the [[link|#ds-link]] and the [[point|#ds-px]] on it (from the link's origin).",
      "Choose the [[direction frame|#ds-frame]]: the world's (fixed, like a weight) or the link's (it turns with the link).",
      "Set the force with the [[quick buttons|#ds-quick]], the [[drag pad|#ds-pad]] or the [[x y z fields|#ds-fx]]; then the [[duration|#ds-dur]].",
      "[[Start disturb|#tk-side-start]]. The [[effect|#ds-effect]] shows how far each joint gave against the prediction; the [[Agreement|#ag-card]] card checks it."] },
  "cr-live-card": { nav: "Load check", what: "What each joint carries now, against its limits, and the joint nearest its limit.",
    steps: ["Run a task (Control card) or a push (Disturb): the table follows live.",
      "The [[bottleneck|#cr-bn]] line names the joint that runs out first and by how much.",
      "[[Reset peaks|#cr-reset]] forgets the largest torques seen; [[Live plots|#cr-plots]] opens every joint's command and feedback over time.",
      "Each joint's torque against its limits, now and at its worst, is in the [[charts|#jm-panel]] over the 3D view.",
      "[[Reset joints|#cr-resetj]], in the bar at the top, puts a simulated arm back at its initial pose and clears a hold."] },
  "jl-card": { nav: "Bearings", what: "What the bearings and the housing carry: the overturning moment and the radial and axial loads, per joint.",
    steps: ["Move the arm or push it: the [[table|#jl-table]] follows.", "[[Reset peaks|#jl-reset]] starts the peaks again."] },
  "lt-card": { nav: "Load test", what: "The torque along a path or over the whole workspace, with a payload: where the arm runs out.",
    steps: ["Set the payload and the path (or a workspace scan) in the [[test|#lt-body]], then run it.",
      "[[Tip feel|#da-card]] below says how heavy and how soft the tool is to a push at the pose now."] },
  "hs-card": { nav: "Study", what: "This robot's drives by the equations: payload over the reach, back-drivability, a safe stop; runs kept to compare.",
    steps: ["Run the study in the [[card|#hs-body]]; it samples poses over the reach.",
      "To see the same in motion, use the [[Push test|#pt-card]]: the simulator, not the equations."] },
  "pt-card": { nav: "Push test", what: "Back-drivability in the simulator: the tool pushed and let go in each control mode, as a curve.",
    steps: ["Set the [[force|#pt-force]] and its [[direction|#pt-dir]], how long to push and to watch after.",
      "Tick the modes: position (the joints held), impedance (the tool's spring K), free (hand guiding).",
      "[[Run in the simulator|#pt-run]] (about 7 s a mode; the live arm is not touched).",
      "Read the [[plot|#pt-plot]] (dashed: the predicted give) and the [[table|#pt-table]]: give, stiffness, overshoot, settling, what is left after letting go."] },
  "bm-card": { nav: "Benchmark", what: "Every control test on any design (a robot config of the workspace) in one click; each design's runs kept in its report, the reports side by side, the best design named. Below them the co-design metrics (load, stop, highest speed, touch, price), a module each: worked out with equations, and simulated to check them (the arm plays in the 3D view). Their charts are those of the talk: maps of load, stop and highest speed, stop distance over speed, the smallest push that moves the arm, a push from zero. Below the maps of load and push, buttons send the simulated robot to a pose and push or load it until it gives way.",
    steps: ["Pick a [[design|#bm-design]] and press [[Run all|#bm-all]] (about 75 s): its report gets the five tests.",
      "Do the same for each design you weigh: another drive, other gains (save a copy of the config under a new name first: a design is a config file).",
      "[[Load the reports|#bm-add]] of the designs into the table: bold is the best of each row, and the line above it names the best design over all.",
      "Open \"What differs between them\" to see the settings behind a difference; take the best design's drives into the robot."] },
  "ag-card": { nav: "Agreement", what: "Every analysis against the simulator, and the cards against each other: a row per check, OK or how far apart.",
    steps: ["Run the cards you want checked first (Load check, a Disturb push, Load test, Drive study).",
      "Run the [[Agreement|#ag-body]]; a row that is off says which card and why."] },
  "cr-spring-card": { nav: "Springs", what: "The springs in the robot's URDF: a balancer between two links, or a coil at a joint. The motor holds what they do not.",
    steps: ["Change the stiffness, the free length or the two mount points in the [[table|#cr-springs]]: the pull, what the motor must hold and the coil in the 3D view follow at once.",
      "Save and restart writes the URDF and restarts the runner and the controller, so that the simulation has it."] },
  "cr-drive": { nav: "Drives", what: "The motor and gearing behind each joint's limits, and the gains that drive it.",
    steps: ["Pick a motor from the preset bar, or edit a joint's numbers in the [[table|#cr-drive-body]].",
      "The Load check and the Load test move against the new limits at once; the simulator takes them when the runner restarts."] },
  "al-card": { nav: "Library", what: "The motors the Drives card offers: datasheet numbers, and your own.",
    steps: ["Add a motor, or keep a tuned joint as a preset, in the [[library|#al-body]]."] },
  "cr-card": { nav: "Record", what: "Record every control step, then slice it and export it.",
    steps: ["Choose the [[channels|#cr-channels]] and the [[duration|#cr-dur]], then [[● Record|#cr-rec]].",
      "Pick the [[recording|#cr-sel]], slice it with [[from|#cr-t0]] and [[to|#cr-t1]], export as [[CSV|#cr-csv]], JSON or NPZ."] },
  "sensor-card": { nav: "Sensors" }, "link-card": { nav: "Data link" }, "kin-tip": { nav: "Tool frame" }, "kin-points": { nav: "Points" },
  "nav-model": { nav: "Model", what: "The robot's URDF, its drive model and the control modes it takes." },
};

// the Control tab's order of work, a to-do list: [what to do, the card, its selector, done (the studio can tell; null: tick it yourself)]
const GUIDE_TODO = [
  ["Pick the robot", "Robot", "#ctl-robots", () => typeof mnRobotName === "function" && !!mnRobotName()],
  ["Start a control task (hold, teleop…)", "Control", "#nav-control", () => { const r = typeof tkRobot === "function" && tkRobot(); return !!(r && r.control && ["pending", "running"].includes(r.control.state)); }],
  ["Choose a control mode for the tool (position, impedance, force)", "Control", "#cm-panel", null],
  ["Push the arm", "Disturb", "#nav-alongside", () => { const r = typeof tkRobot === "function" && tkRobot(); return !!(r && r.last_push); }],
  ["Read the joints' loads against their limits", "Load check", "#cr-live-card", null],
  ["Run the push test in each mode", "Push test", "#pt-card", () => typeof PT !== "undefined" && !!PT.last],
  ["Check that every analysis agrees", "Agreement", "#ag-card", () => typeof AG !== "undefined" && !!AG.res],
  ["Run the benchmark and save a baseline", "Benchmark", "#bm-card", () => typeof BM !== "undefined" && BM.designs.some((d) => d.runs > 0)],
];
const todoKey = () => "ws.todo." + ((typeof mnRobotName === "function" && mnRobotName()) || "-");
const todoTicks = () => { try { return JSON.parse(localStorage.getItem(todoKey()) || "{}"); } catch (e) { return {}; } };

function ctlPage(name) {
  const pane = $("#tab-control"), was = pane.dataset.page;
  pane.dataset.page = name;
  localStorage.setItem("ws.ctl.page", name);
  for (const b of $$("#ctl-nav [data-ctl]")) { const on = b.dataset.ctl === name; b.classList.toggle("active", on); b.setAttribute("aria-selected", on ? "true" : "false"); }
  if (was && was !== name) pane.scrollTop = 0;
}

function tpMove(what) {   // the teleop card moves the tool or the joints: one set of buttons at a time
  localStorage.setItem("ws.tp.move", what);
  for (const b of $$("#tp-move button")) b.classList.toggle("active", b.dataset.mv === what);
  for (const k of ["tool", "joints"]) $("#tp-mv-" + k).classList.toggle("hidden", k !== what);
}

function guideFlash(el) {
  el.classList.remove("cm-flash"); void el.offsetWidth; el.classList.add("cm-flash");
  setTimeout(() => el.classList.remove("cm-flash"), 2000);
}

function guideJump(sel) {   // to a card or a control: unfold what holds it, scroll, blink, focus
  const el = document.querySelector(sel);
  if (el && el.id === "jm-panel" && (!JM.open || JM.fold)) jmToggle(true);
  const paged = el && el.closest("#tab-control > [data-page]"); if (paged) ctlPage(paged.dataset.page);
  const mv = el && el.closest("#tp-mv-tool, #tp-mv-joints"); if (mv) tpMove(mv.id.slice(6));
  if (!el) { toast("info", "that is not on the page now (another task or mode shows it)"); return; }
  for (let c = el.closest(".card.collapsed"); c; c = c.parentElement && c.parentElement.closest(".card.collapsed")) {
    const t = c.querySelector(":scope > .card-title"); if (t) t.click(); else c.classList.remove("collapsed");
  }
  const details = el.closest("details"); if (details) details.open = true;
  const block = el.matches(".card") ? "start" : "center";
  el.scrollIntoView({ behavior: "smooth", block });
  setTimeout(() => { const r = el.getBoundingClientRect(); if (r.top < 0 || r.top > window.innerHeight - 20) el.scrollIntoView({ block }); }, 800);   // (the smooth scroll did not run: go there at once)
  guideFlash(el);
  if (el.matches("button, input, select, textarea")) setTimeout(() => el.focus({ preventScroll: true }), 400);
}

function guideText(s) {   // "[[words|#sel]]" → a jump
  const out = [];
  let i = 0;
  for (const m of s.matchAll(/\[\[([^|\]]+)\|([^\]]+)\]\]/g)) {
    if (m.index > i) out.push(s.slice(i, m.index));
    const sel = m[2];
    out.push(h("button", { class: "cm-jump", title: "go there", onclick: (ev) => { ev.stopPropagation(); guideJump(sel); } }, m[1]));
    i = m.index + m[0].length;
  }
  if (i < s.length) out.push(s.slice(i));
  return out;
}

function cardName(card) {   // a card's title without its hint
  const t = card.querySelector(":scope > .card-title, :scope > summary.card-title");
  if (!t) return "";
  const c = t.cloneNode(true);
  c.querySelectorAll(".hint, button, .pill, .running-ind, input, select").forEach((e) => e.remove());
  return c.textContent.replace(/\s+/g, " ").trim().replace(/^[\w.-]+: /, "");   // (a card titled "robot: what": what)
}

function guideHelp() {   // a ? on each card that has a guide
  for (const [id, g] of Object.entries(GUIDE)) {
    const card = document.getElementById(id), t = card && card.querySelector(":scope > .card-title");
    if (!t || t.querySelector(".guide-q")) continue;
    const key = "ws.guide." + id;
    const box = h("div", { class: "card-guide" + (localStorage.getItem(key) === "1" ? "" : " hidden") },
      h("div", { class: "card-guide-what" }, g.what),
      g.steps ? h("ul", { class: "todo" }, ...g.steps.map((s, i) => {
        const k = `${key}.${i}`, li = h("li", { class: localStorage.getItem(k) === "1" ? "done" : "" },
          h("input", { type: "checkbox", checked: localStorage.getItem(k) === "1", title: "tick it when it is done",
            onchange: (ev) => { localStorage.setItem(k, ev.target.checked ? "1" : "0"); li.classList.toggle("done", ev.target.checked); } }),
          h("span", { class: "todo-what" }, `${i + 1}. `, ...guideText(s)));
        return li;
      })) : null,
      g.steps ? h("button", { class: "btn small ghost", title: "untick this card's steps",
        onclick: () => { g.steps.forEach((_, i) => localStorage.removeItem(`${key}.${i}`)); box.querySelectorAll("li").forEach((li) => { li.classList.remove("done"); li.querySelector("input").checked = false; }); } }, "untick all") : null);
    const q = h("button", { class: "cm-q guide-q", title: "how to use this card", "aria-expanded": localStorage.getItem(key) === "1" ? "true" : "false",
      onclick: (ev) => {
        ev.stopPropagation();
        const open = box.classList.toggle("hidden") === false;
        q.setAttribute("aria-expanded", open ? "true" : "false");
        localStorage.setItem(key, open ? "1" : "0");
        if (open && card.classList.contains("collapsed")) t.click();
      } }, "?");
    t.append(q);
    t.after(box);
  }
}

function guideStart() {   // the Control tab's to-do list (Start here)
  const nav = document.getElementById("ctl-nav");
  if (!nav) return;
  let box = document.getElementById("guide-start");
  if (!box) {
    box = h("details", { id: "guide-start", class: "guide-todo", open: localStorage.getItem("ws.todo.shown") === "1" ? "" : null,
      ontoggle: () => localStorage.setItem("ws.todo.shown", box.open ? "1" : "0") });
    box.dataset.page = "operate"; nav.after(box);
  }
  const ticks = todoTicks();
  const rows = GUIDE_TODO.map(([what, card, sel, auto], i) => {
    const seen = auto ? auto() : false, done = seen || !!ticks[i];
    return { what, card, sel, seen, done, i };
  });
  const sig = rows.map((x) => `${x.done ? 1 : 0}${x.seen ? 1 : 0}`).join("") + todoKey();
  if (box.dataset.sig === sig) return;
  box.dataset.sig = sig;
  const n = rows.filter((x) => x.done).length, next = rows.find((x) => !x.done);
  box.replaceChildren(
    h("summary", {}, h("b", {}, "To do "), h("span", { class: "todo-count" + (n === rows.length ? " all" : "") }, `${n} / ${rows.length}`),
      next ? h("span", { class: "hint" }, " · next: ", h("button", { class: "cm-jump", onclick: (ev) => { ev.preventDefault(); guideJump(next.sel); } }, next.what)) : h("span", { class: "hint" }, " · all done"),
      h("button", { class: "btn small ghost todo-reset", title: "untick what you ticked (what the studio sees stays ticked)",
        onclick: (ev) => { ev.preventDefault(); localStorage.removeItem(todoKey()); box.dataset.sig = ""; guideStart(); } }, "reset")),
    h("ul", { class: "todo" }, ...rows.map((x) => h("li", { class: x.done ? "done" : "" },
      h("input", { type: "checkbox", checked: x.done, disabled: x.seen, title: x.seen ? "done: the studio sees it" : "tick it when it is done",
        onchange: (ev) => { const t = todoTicks(); if (ev.target.checked) t[x.i] = 1; else delete t[x.i]; localStorage.setItem(todoKey(), JSON.stringify(t)); box.dataset.sig = ""; guideStart(); } }),
      h("span", { class: "todo-what" }, x.what),
      h("button", { class: "todo-card", title: `go to the ${x.card} card`, onclick: () => guideJump(x.sel) }, x.card + " →"),
      x.seen ? h("span", { class: "hint todo-auto" }, "seen") : null))),
    h("div", { class: "hint" }, "Ticks itself where the studio can tell; tick the rest yourself. Each card's ? has that card's own steps."));
}

function guideNavs() {   // the jump bar of each tab with five cards or more, from the cards themselves
  for (const pane of $$(".tabpane")) {
    if (pane.id === "tab-control") continue;   // (it has pages: ctlPage)
    const cards = [...pane.querySelectorAll(".card")].filter((c) => !c.hidden && c.style.display !== "none" && !c.parentElement.closest(".card") && cardName(c));
    let nav = pane.querySelector(":scope > nav.auto-nav");
    if (cards.length < 5) { if (nav && nav.classList.contains("auto-nav")) nav.remove(); continue; }
    if (!nav) { nav = h("nav", { class: "ctl-nav auto-nav", "aria-label": "jump to a card" }); pane.prepend(nav); }
    nav.classList.add("auto-nav");
    cards.forEach((c, i) => { if (!c.id) c.id = `${pane.id}-card-${i}`; });
    const sig = cards.map((c) => c.id + cardName(c)).join("|");
    if (nav.dataset.sig === sig) continue;
    nav.dataset.sig = sig;
    nav.replaceChildren(...cards.map((c) => {
      const g = GUIDE[c.id] || {}, hint = c.querySelector(":scope > .card-title .hint");
      return h("button", { "data-go": c.id, title: g.what || (hint ? hint.textContent.trim() : cardName(c)) }, g.nav || cardName(c).replace(/^\d+ · /, ""));
    }));
  }
}

document.addEventListener("click", (ev) => {   // a chip: to its card, unfolded
  const b = ev.target.closest && ev.target.closest("nav.auto-nav button[data-go]");
  if (!b) return;
  ev.stopImmediatePropagation();
  guideJump("#" + CSS.escape(b.dataset.go));
  b.parentElement.querySelectorAll("button").forEach((x) => x.classList.toggle("on", x === b));
}, true);

let guideSpyAt = 0;
document.addEventListener("scroll", () => {   // the chip of the card at the top of the view is lit
  const now = performance.now(); if (now - guideSpyAt < 120) return; guideSpyAt = now;
  const pane = document.querySelector(".tabpane.active"), nav = pane && pane.querySelector("nav.auto-nav");
  if (!nav) return;
  const top = nav.getBoundingClientRect().bottom + 8;
  let cur = null;
  for (const b of nav.querySelectorAll("button[data-go]")) { const c = document.getElementById(b.dataset.go); if (c && c.getBoundingClientRect().top <= top + 40) cur = b; }
  nav.querySelectorAll("button").forEach((x) => x.classList.toggle("on", x === cur));
}, true);

document.addEventListener("DOMContentLoaded", () => {
  for (const b of $$("#ctl-nav [data-ctl]")) b.addEventListener("click", () => ctlPage(b.dataset.ctl));
  for (const b of $$("#tp-move button")) b.addEventListener("click", () => tpMove(b.dataset.mv));
  const page = localStorage.getItem("ws.ctl.page"), mv = localStorage.getItem("ws.tp.move");
  ctlPage(["operate", "loads", "tests", "setup"].includes(page) ? page : "operate"); tpMove(mv === "joints" ? mv : "tool");
  guideHelp(); guideStart(); guideNavs();
  setInterval(() => { guideNavs(); guideHelp(); guideStart(); }, 1000);   // cards that fill in later (their titles), cards that come and go
});
