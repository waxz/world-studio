"use strict";
// The Model tab: SolidCraft's web build (hosted by the studio at /solidcraft/, solidcraft.py) in a frame over the page,
// and the project's designs. The editor is driven by window.solidcraft of the frame (same origin): document.export /
// document.import / document.saved keep a design as a file of the project's models/ folder; the editor keeps nothing itself.

const MD = { frame: null, ready: null, name: "", listSig: "", info: null, revision: null };

const mdApp = () => { try { return MD.frame && MD.frame.contentWindow && MD.frame.contentWindow.solidcraft; } catch (e) { return null; } };
const mdSay = (txt, kind) => { for (const id of ["#md-say", "#md-say2"]) { const el = $(id); if (el) { el.textContent = txt; el.className = "hint " + (kind || ""); } } };

async function mdRefresh() {
  const r = await act("model_list");
  if (!r.ok) return;
  MD.info = r;
  const sig = JSON.stringify([r.available, r.designs, MD.name]);
  if (sig === MD.listSig) return;
  MD.listSig = sig;
  $("#md-status").replaceChildren(r.available
    ? h("span", {}, `SolidCraft ${r.version}, hosted by the studio (MIT or Apache-2.0). The editor opens over the page; its designs are kept in `, h("span", { class: "mono" }, r.dir))
    : h("span", { class: "warn-text" }, "The editor is not installed here (276 MB, not in the repository): run ", h("span", { class: "mono" }, "python tools/get_solidcraft.py"), " from the repository, then reload."));
  for (const id of ["#md-open", "#md-new"]) $(id).disabled = !r.available;
  $("#md-list").replaceChildren(...(r.designs.length ? r.designs.map((x) => h("div", { class: "rp-rec" + (x.name === MD.name ? " selected" : ""), onclick: () => mdOpenDesign(x.name) },
    h("span", { class: "name" }, x.name), h("span", { class: "hint" }, new Date(x.mtime * 1000).toLocaleString()),
    h("span", { class: "meta" }, `${(x.size / 1024).toFixed(1)} kB`),
    h("button", { class: "btn small danger", title: "delete the design's file", onclick: async (ev) => {
      ev.stopPropagation();
      if (!confirm(`Delete the design "${x.name}" from the project's models folder?`)) return;
      await act("model_delete", { name: x.name }); MD.listSig = ""; mdRefresh();
    } }, "Delete"))) : [h("div", { class: "empty" }, "No designs yet: open the editor, model something, Save.")]));
}

function mdShow(on) {
  $("#md-editor").classList.toggle("hidden", !on);
  document.body.classList.toggle("md-open", on);
}

function mdWait() {  // the editor's wasm (110 MB, the first time) starts: window.solidcraft appears
  if (MD.ready) return MD.ready;
  mdSay("loading the editor (the first time it downloads about 110 MB) …");
  MD.ready = new Promise((resolve, reject) => {
    const t0 = Date.now(), tick = () => {
      if (mdApp()) { mdSay(""); return resolve(mdApp()); }
      if (Date.now() - t0 > 120000) { MD.ready = null; mdSay("the editor did not start in 2 minutes: close and open again", "warn-text"); return reject(new Error("timeout")); }
      setTimeout(tick, 400);
    };
    tick();
  });
  return MD.ready;
}

async function mdOpenEditor() {
  if (!MD.info || !MD.info.available) return;
  if (!MD.frame) {
    MD.frame = $("#md-frame");
    MD.frame.src = "/solidcraft/index.html";  // the full app, not ?embed=editor: only it has the File menu that exports a robot
  }
  mdShow(true);
  try { await mdWait(); } catch (e) { /* said */ }
  $("#md-name").value = MD.name || "";
}

async function mdNew() {
  await mdOpenEditor();
  const app = mdApp();
  if (!app) return;
  if (!confirm("Start a new empty design? What is in the editor now and not saved is lost.")) return;
  MD.name = "";
  $("#md-name").value = "";
  try { await app.execute("file.new", { name: "Untitled" }); } catch (e) { mdSay("new design: " + e.message, "warn-text"); }
  MD.listSig = ""; mdRefresh();
}

async function mdOpenDesign(name) {
  await mdOpenEditor();
  const app = mdApp();
  if (!app) return;
  const r = await act("model_load", { name });
  if (!r.ok) return toast("error", r.error || "the design could not be read");
  try {
    await app.request("document.import", { text: r.text, name: r.name });
    MD.name = r.name;
    $("#md-name").value = r.name;
    mdSay(`opened ${r.name}`);
  } catch (e) { toast("error", "the editor refused the design: " + e.message); }
  MD.listSig = ""; mdRefresh();
}

async function mdSave() {
  const app = mdApp();
  if (!app) return;
  const name = $("#md-name").value.trim();
  if (!name) { $("#md-name").focus(); return mdSay("name the design to save it", "warn-text"); }
  try {
    const kept = await app.request("document.export");
    const r = await act("model_save", { name, text: kept.text });
    if (!r.ok) return toast("error", r.error || "the design was not saved");
    await app.request("document.saved", { revision: kept.revision });
    MD.name = r.name;
    $("#md-name").value = r.name;
    mdSay(`saved ${r.name} (${(r.size / 1024).toFixed(1)} kB) in the project's models folder`);
    toast("info", `design ${r.name} saved`);
  } catch (e) { toast("error", "save: " + e.message); }
  MD.listSig = ""; mdRefresh();
}

// ---- a robot designed in the editor -> the studio: the editor's own File, Export, Simulation & Robotics, URDF, its downloads caught
const mdSleep = (ms) => new Promise((r) => setTimeout(r, ms));

async function mdMenu(app, names) {  // click through the editor's menus by the names its ui.handles gives
  const handles = async () => { const h = await app.request("ui.handles", {}); return Array.isArray(h) ? h : h.handles || []; };
  for (let k = 0; k < names.length; k++) {
    let hit = null;
    for (let i = 0; i < 30 && !hit; i++) {
      const all = await handles();
      if (k + 1 < names.length && all.some((x) => x.name === names[k + 1])) { hit = "open"; break; }  // already open: a click would close it
      hit = all.find((x) => x.name === names[k]);
      if (!hit) await mdSleep(150);
    }
    if (!hit) throw new Error(`the editor has no menu entry ${names[k]}`);
    if (hit === "open") continue;
    await app.request("ui.click", { x: hit.x, y: hit.y });
    await mdSleep(450);
  }
}

async function mdCatch(run) {  // what the editor downloads while run() works: [{name, blob}], no download reaches the browser
  const win = MD.frame.contentWindow, got = [], urls = new Map();
  const oc = win.URL.createObjectURL, ac = win.HTMLAnchorElement.prototype.click;
  win.URL.createObjectURL = function (b) { const u = oc.call(this, b); urls.set(u, b); return u; };
  win.HTMLAnchorElement.prototype.click = function () {
    const b = urls.get(this.href);
    if (b && this.download) { got.push({ name: this.download, blob: b }); return; }
    return ac.call(this);
  };
  try {
    await run();
    for (let n = -1, quiet = 0; quiet < 6 && got.length < 400;) {  // settled: nothing new for 1.8 s
      await mdSleep(300);
      quiet = got.length === n && got.length > 0 ? quiet + 1 : 0;
      n = got.length;
    }
  } finally {
    win.URL.createObjectURL = oc;
    win.HTMLAnchorElement.prototype.click = ac;
  }
  return got;
}

const mdB64 = (blob) => new Promise((res, rej) => { const r = new FileReader(); r.onload = () => res(String(r.result).split(",")[1] || ""); r.onerror = () => rej(r.error); r.readAsDataURL(blob); });

async function mdExportRobot() {
  const app = mdApp();
  if (!app) return;
  const name = $("#md-name").value.trim() || prompt("A name for the robot (its project and config take it):", MD.name || "");
  if (!name) return;
  $("#md-name").value = name;
  const btn = $("#md-robot");
  btn.disabled = true;
  try {
    mdSay("exporting the robot (URDF and a mesh a link) …");
    for (let i = 0; i < 2; i++) { try { await app.request("ui.key", { key: "Escape" }); } catch (e) { /* no menu open */ } await mdSleep(250); }
    await app.request("ui.home", { open: false });  // the design view: on the start page the File menu's Export is greyed out
    await mdSleep(400);
    const files = await mdCatch(async () => {
      await mdMenu(app, ["appbar:file", "menu:file.menu.export", "menu:file.menu.simulation", "menu:file.export_urdf"]);
    });
    try { await app.request("ui.key", { key: "Escape" }); } catch (e) { /* the menu is closed already */ }
    if (!files.some((f) => f.name.endsWith(".urdf"))) throw new Error("the editor exported no URDF: does the design have components and joints (joint.create)?");
    const total = files.reduce((n, f) => n + f.blob.size, 0);
    if (total > 28e6) throw new Error(`the robot's files are ${(total / 1e6).toFixed(0)} MB: over the 28 MB one upload takes (a coarser mesh: file.export_urdf quality or chord)`);
    const payload = [];
    for (const f of files) payload.push({ name: f.name, data: await mdB64(f.blob) });
    await mdSave();  // the design itself, so the robot can be changed and exported again
    const r = await act("model_robot_import", { name, files: payload });
    if (!r.ok) throw new Error(r.error || "the studio refused the robot");
    mdSay(`robot ${r.robot}: ${r.joints.length} joints (${r.joints.join(", ")}), ${r.links} links, ${r.mass} kg, tool ${r.tip}`);
    for (const w of r.warnings || []) toast("info", w);
    if (confirm(`The robot "${r.robot}" is in the workspace (robots/${r.robot}.yaml) with a project of its own.\n\nOpen that project now? It replaces the open project; unsaved changes there are lost.`)) {
      mdShow(false);
      const o = await act("workspace_open", { path: r.project });
      if (!o.ok) toast("error", o.error || "the project did not open");
    }
  } catch (e) {
    mdSay("robot export: " + e.message, "warn-text");
    toast("error", "robot export: " + e.message);
  } finally { btn.disabled = false; }
}

function renderModelTab() { mdRefresh(); }  // called when the tab opens

function wireModelTab() {
  $("#md-open").addEventListener("click", mdOpenEditor);
  $("#md-new").addEventListener("click", mdNew);
  $("#md-save").addEventListener("click", mdSave);
  $("#md-robot").addEventListener("click", mdExportRobot);
  $("#md-close").addEventListener("click", () => mdShow(false));  // hidden, not closed: the design in it stays
  window.addEventListener("keydown", (ev) => {
    if ((ev.ctrlKey || ev.metaKey) && ev.key === "s" && !$("#md-editor").classList.contains("hidden")) { ev.preventDefault(); mdSave(); }
  });
}

wireModelTab();
