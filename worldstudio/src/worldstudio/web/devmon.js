// World Studio: Monitor's Devices card. Every unit of the line (a sensor, a conveyor, a chute, a source, a panel) shows
// its live value as Explore's device cards do; a plot (the last minutes of its main number) is drawn only when its
// switch is on, so a quiet sensor costs nothing and a watched one has a history.
"use strict";

const DM = { on: new Set(), hist: {}, sig: "" };
const DM_SPAN = 180;   // seconds of history a plot keeps

// the one number a device is watched by: [label, value] or null (nothing to plot)
function dmMain(u) {
  switch (u.kind) {
    case "ir_sensor": case "laser_banner": return ["blocked", u.blocked ? 1 : 0];
    case "chute": return ["count", u.count];
    case "source": return ["on the line", u.active];
    case "wheel_sorter": return ["steer °", (u.steer || [0])[0]];
    case "elevator": return ["level", u.level];
    case "diverter": return ["stroke", u.stroke];
    case "control_panel": return ["lit leds", Object.values(u.leds || {}).filter(Boolean).length];
    default: return u.speed !== undefined ? ["speed m/s", u.speed] : null;
  }
}

function dmLive(L) {
  L = L || (S.live && S.live.line) || (st() && st().line);
  if (!L || !L.units) return;
  const t = L.time;
  if (t !== null && t !== undefined) {
    for (const id of DM.on) {
      const u = L.units[id], m = u && dmMain(u);
      if (!m) continue;
      const h_ = DM.hist[id] || (DM.hist[id] = []);
      if (!h_.length || t > h_[h_.length - 1][0]) h_.push([t, m[1]]);
      while (h_.length && t - h_[0][0] > DM_SPAN) h_.shift();
      if (h_.length > 4000) h_.splice(0, h_.length - 4000);
    }
  }
  if (S.tab === "monitor") dmRender();
}

function dmRender() {
  const box = $("#dm-list"), L = (S.live && S.live.line) || (st() && st().line);
  if (!box) return;
  if (!L || !L.units) { box.replaceChildren(h("div", { class: "empty" }, "No line running: its devices show here.")); DM.sig = ""; return; }
  const ids = Object.keys(L.units).filter((id) => L.units[id].kind !== "clock");
  const sig = ids.map((id) => id + L.units[id].kind).join();
  if (DM.sig !== sig) {
    DM.sig = sig;
    box.replaceChildren(...ids.map((id) => {
      const u = L.units[id], m = dmMain(u);
      return h("div", { class: "dm-row", "data-dm": id },
        h("span", { class: "nm", title: id }, id, h("small", {}, u.kind.replace(/_/g, " "))),
        h("span", { class: "val mono", "data-dmval": id }, ""),
        m ? h("label", { class: "switch mini", title: `plot ${m[0]}` }, h("input", { type: "checkbox", checked: DM.on.has(id) ? true : null,
          onchange: (ev) => { if (ev.target.checked) DM.on.add(id); else DM.on.delete(id); dmRender(); } }), h("span"), "plot") : h("span", { class: "hint" }, "live only"),
        h("canvas", { class: "dm-plot hidden", "data-dmplot": id, width: 460, height: 70 }));
    }));
  }
  for (const id of ids) {
    const u = L.units[id], row = box.querySelector(`[data-dm="${CSS.escape(id)}"]`);
    if (!row) continue;
    const val = row.querySelector("[data-dmval]");
    val.textContent = typeof lnValue === "function" ? lnValue(u) : "";
    const cv = row.querySelector("canvas"), on = DM.on.has(id);
    cv.classList.toggle("hidden", !on);
    if (on) dmDraw(cv, DM.hist[id] || [], (dmMain(u) || ["", 0])[0]);
  }
}

function dmDraw(cv, pts, label) {
  const g = cv.getContext("2d"), W = cv.width, H = cv.height, css = getComputedStyle(document.documentElement);
  g.clearRect(0, 0, W, H);
  g.fillStyle = css.getPropertyValue("--panel").trim() || "#222"; g.fillRect(0, 0, W, H);
  if (pts.length < 2) { g.fillStyle = css.getPropertyValue("--muted").trim() || "#888"; g.font = "11px sans-serif"; g.fillText("collecting…", 8, 16); return; }
  const t1 = pts[pts.length - 1][0], t0 = Math.max(pts[0][0], t1 - DM_SPAN);
  let lo = Math.min(...pts.map((p) => p[1])), hi = Math.max(...pts.map((p) => p[1]));
  if (hi - lo < 1e-9) { lo -= 0.5; hi += 0.5; }
  const pad = 6, X = (t) => pad + (t - t0) / (t1 - t0 || 1) * (W - 2 * pad), Y = (v) => H - pad - (v - lo) / (hi - lo) * (H - 2 * pad);
  g.strokeStyle = css.getPropertyValue("--brand").trim() || "#3fa0f0"; g.lineWidth = 1.5; g.beginPath();
  pts.forEach((p, i) => { const x = X(p[0]), y = Y(p[1]); if (i) { g.lineTo(x, Y(pts[i - 1][1])); g.lineTo(x, y); } else g.moveTo(x, y); });
  g.stroke();
  g.fillStyle = css.getPropertyValue("--muted").trim() || "#888"; g.font = "11px sans-serif";
  g.fillText(`${label}: ${pts[pts.length - 1][1].toFixed(2)}   (${lo.toFixed(2)} … ${hi.toFixed(2)}, last ${Math.round(t1 - t0)} s)`, 8, 13);
}
