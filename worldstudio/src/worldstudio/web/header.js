// World Studio: the header's layout. The top of the panel keeps what is needed all the time (project, robots, quick
// Hold/Home/Stop, run state, Run/Stop, the 3D view's controls in one row); the simulation's pace (speed, steps, budget)
// lives in the Dashboard. The elements keep their ids, so the code that drives them is unchanged: they are only moved.
"use strict";

document.addEventListener("DOMContentLoaded", () => {
  const $1 = (q) => document.querySelector(q);
  // the simulation's pace and speed: into the Dashboard's Simulation card
  const sim = $1("#sim-stats"), card = $1("#db-sim");
  if (sim && card) card.appendChild(sim);
  // the quick control (Hold, Home, Stop) from the Tasks tab: beside the robot chips
  const quick = $1("#tab-tasks .quick"), row = $1("#robotrow");
  if (quick && row) row.appendChild(quick);
  // the 3D view's tools (path, Rec, Plots) join the view buttons in one row
  const bar = $1(".viewbar"), tools = $1(".toolbar"), pills = $1("#clear-pills");
  if (bar && tools) {
    const kids = [...tools.children].filter((e) => !e.classList.contains("sep"));
    for (const k of kids) bar.insertBefore(k, pills);
    tools.remove();
  }
});

document.addEventListener("DOMContentLoaded", () => {
  const b = document.getElementById("btn-theme");
  if (b) b.addEventListener("click", () => {
    const t = document.documentElement.dataset.theme === "light" ? "dark" : "light";
    document.documentElement.dataset.theme = t;
    localStorage.setItem("ws-theme", t);
    if (typeof planDraw === "function") planDraw();
  });
});
