// World Studio: the header's layout. The top of the panel keeps what is needed all the time (project, robots, quick
// Hold/Home/Stop, run state, Run/Stop, the 3D view's controls in one row); the simulation's pace (speed, steps, budget)
// lives in the Dashboard. The elements keep their ids, so the code that drives them is unchanged: they are only moved.
"use strict";

document.addEventListener("DOMContentLoaded", () => {
  const $1 = (q) => document.querySelector(q);
  // the simulation's pace and speed: into the Dashboard's Simulation card
  const sim = $1("#sim-stats"), card = $1("#db-sim");
  if (sim && card) card.appendChild(sim);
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
