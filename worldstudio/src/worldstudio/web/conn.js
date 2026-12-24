// World Studio: the connection statistic. What this page sees of its link to the studio, measured here: how often the
// studio's live events arrive and the longest silence between them, the round trip of a small request, and how
// smoothly this page itself draws (frames longer than 100 ms). A stall that shows in the events and the round trip
// is the network between the browser and the studio; one that shows only in the frames is this browser.
const CONN = { seen: [], rtt: [], frames: [], last: 0, lastFrame: 0, open: false, level: "wait", info: null };
const CONN_WINDOW = 10000;   // ms of history the numbers cover

function connSeen(ev) {   // app.js: each event from /api/events
  const now = performance.now();
  CONN.seen.push(now);
  CONN.last = now;
}
(function frames() {   // frames this page draws: a long gap is the page (or its browser) too busy to draw
  const tick = (t) => {
    if (CONN.lastFrame && t > 8000) CONN.frames.push([t, t - CONN.lastFrame]);   // (not the page's own start: it loads the 3D view then)
    CONN.lastFrame = t;
    requestAnimationFrame(tick);
  };
  requestAnimationFrame(tick);
  document.addEventListener("visibilitychange", () => { CONN.lastFrame = 0; });   // a hidden tab draws nothing: not a stall
})();
function connFresh() { CONN.seen = []; CONN.rtt = []; CONN.frames = []; CONN.last = 0; }   // back from a pause of our own: no stall
async function connPing() {   // a small request: the round trip to the studio
  if (typeof LIVE !== "undefined" && LIVE.paused) return;
  const t = performance.now();
  try {
    await fetch("/api/config", { cache: "no-store" });
    CONN.rtt.push([performance.now(), performance.now() - t]);
  } catch (e) { CONN.rtt.push([performance.now(), Infinity]); }
}
const connQ = (a, q) => { if (!a.length) return null; const s = [...a].sort((x, y) => x - y); return s[Math.min(s.length - 1, Math.floor(s.length * q))]; };
function connCompute() {
  const now = performance.now(), from = now - CONN_WINDOW;
  CONN.seen = CONN.seen.filter((t) => t >= from - 1000);
  CONN.rtt = CONN.rtt.filter((x) => x[0] >= from);
  CONN.frames = CONN.frames.filter((x) => x[0] >= from);
  const ev = CONN.seen.filter((t) => t >= from);
  const gaps = ev.slice(1).map((t, i) => t - ev[i]);
  const quiet = CONN.last ? now - CONN.last : Infinity;           // the silence so far counts as a gap
  const maxGap = Math.max(quiet, ...gaps, 0);
  const rtts = CONN.rtt.map((x) => x[1]), lost = rtts.filter((x) => !isFinite(x)).length, ok = rtts.filter(isFinite);
  const fr = CONN.frames.map((x) => x[1]), longFrames = fr.filter((x) => x > 100).length;
  const hidden = document.hidden;
  const info = { perSec: ev.length / (CONN_WINDOW / 1000), maxGap, p50: connQ(ok, 0.5), p95: connQ(ok, 0.95), lost,
    fps: fr.length / (CONN_WINDOW / 1000), longFrames, worstFrame: Math.max(0, ...fr), hidden };
  let level = "good", why = "the link is steady";
  if (hidden) { level = "wait"; why = "this tab is in the background (after 20 s it lets the live data and the 3D view go, until it is seen again)"; }
  else if (!CONN.last) { level = "wait"; why = "waiting for the first event"; }
  else if (quiet > 3000 || lost > 1) { level = "bad"; why = quiet > 3000 ? `no event for ${(quiet / 1000).toFixed(1)} s: the studio or the network is not answering` : `${lost} requests got no answer`; }
  else if (maxGap > 1500) { level = "bad"; why = `the events stopped for ${(maxGap / 1000).toFixed(1)} s`; }
  else if (maxGap > 600 || (info.p95 !== null && info.p95 > 150)) { level = "warn"; why = maxGap > 600 ? `a ${Math.round(maxGap)} ms silence between events` : `slow answers (p95 ${Math.round(info.p95)} ms)`; }
  else if (longFrames > 2) { level = "warn"; why = `this page drew ${longFrames} frames over 100 ms (worst ${Math.round(info.worstFrame)} ms)`; }
  info.level = level; info.why = why;
  info.where = level === "good" || level === "wait" ? "" :
    (maxGap > 600 || lost) && (info.p95 === null || info.p95 > 150 || lost) ? "the network between this browser and the studio (events and requests both stall)"
    : maxGap > 600 ? "the studio's own event stream (requests are fast)"
    : longFrames > 2 ? "this browser (the link is fine, the page is slow to draw)" : "";
  CONN.info = info;
  return info;
}
function connRender() {
  const pill = $("#conn-pill");
  if (!pill) return;
  const i = connCompute();
  pill.className = `btn small ghost tcp-pill ${i.level}`;
  pill.textContent = i.level === "wait" ? "link …" : `link ${i.p50 === null ? "–" : Math.round(i.p50) + " ms"}${i.maxGap > 600 ? ` · gap ${(i.maxGap / 1000).toFixed(1)} s` : ""}`;
  pill.title = i.why + (i.where ? `\nlikely: ${i.where}` : "") + "\nclick: the numbers";
  if (CONN.open) connDetails(i);
}
function connDetails(i) {
  const box = $("#conn-panel");
  const f = (x, d = 0) => (x === null || x === undefined || !isFinite(x) ? "–" : Number(x).toFixed(d));
  const rows = [
    ["status", i.why], i.where ? ["likely", i.where] : null,
    ["events", `${f(i.perSec, 1)} a second (the studio sends about 5)`],
    ["longest silence", `${f(i.maxGap)} ms (last ${CONN_WINDOW / 1000} s)`],
    ["round trip", `p50 ${f(i.p50)} · p95 ${f(i.p95)} ms${i.lost ? ` · ${i.lost} lost` : ""}`],
    ["this page draws", `${f(i.fps)} frames a second · ${i.longFrames} over 100 ms · worst ${f(i.worstFrame)} ms`],
    ["address", location.host],
  ].filter(Boolean);
  box.replaceChildren(h("div", { class: "switcher-head" }, h("b", {}, "Connection"), h("span", { style: "flex:1" }),
    h("button", { class: "btn small ghost", onclick: () => { CONN.open = false; box.classList.add("hidden"); } }, "✕")),
    ...rows.map(([k, v]) => h("div", { class: "conn-row" }, h("span", { class: "hint" }, k), h("span", { class: "mono" }, v))));
}
function connWire() {
  const pill = $("#conn-pill");
  pill.addEventListener("click", () => { CONN.open = !CONN.open; $("#conn-panel").classList.toggle("hidden", !CONN.open); if (CONN.open) connDetails(connCompute()); });
  setInterval(connPing, 2000);
  setInterval(connRender, 1000);
  connPing(); connRender();
}
connWire();
