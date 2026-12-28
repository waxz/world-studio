// The Design tab's BOM check (bom_web.py): an assembly STEP against its bill of materials, run in a process of its own; the exploded
// assembly (bom_report.html) shown in the card, each part coloured by its BOM result and clicked for its row.
const BOMC = { steps: [], rules: [], runs: [], step: "", bom: "", rule: "", boms: [], stepRules: [], partsDir: "", job: null, poll: null, open: null };

async function bomRefresh() {
  const [r, f] = await Promise.all([act("bom_list"), act("bom_folders")]);
  if (f.ok) { BOMC.folders = f.folders; BOMC.envFolders = f.env; }
  if (!r.ok) return;
  BOMC.steps = r.steps; BOMC.rules = r.rules; BOMC.runs = r.runs; BOMC.job = r.job; BOMC.dir = r.dir;
  if (document.getElementById("cad-head-folders") && typeof PRT !== "undefined" && PRT.path) BOMC.step = PRT.path;   // the card's CAD file
  if (!BOMC.step && BOMC.runs.length && BOMC.steps.some((s) => s.path === BOMC.runs[0].step)) BOMC.step = BOMC.runs[0].step;
  if (!BOMC.step && BOMC.steps.length) BOMC.step = BOMC.steps[0].path;
  if (BOMC.step && /\.(step|stp)$/i.test(BOMC.step)) await bomCandidates();
  bomDraw();
  bomPoll(BOMC.job && ["running", "cancelling"].includes(BOMC.job.state));
}

async function bomCandidates() {
  const r = await act("bom_candidates", { step: BOMC.step });
  if (!r.ok) { BOMC.boms = []; BOMC.stepRules = []; return; }
  BOMC.boms = r.boms; BOMC.stepRules = r.rules; BOMC.partsDir = r.parts_dir;
  const prev = r.previous || {};
  BOMC.bom = prev.bom && BOMC.boms.includes(prev.bom) ? prev.bom : BOMC.boms[0] || "";
  BOMC.rule = prev.rules && BOMC.stepRules.includes(prev.rules) ? prev.rules : (BOMC.stepRules.find((x) => sameFolder(x, BOMC.step)) || "");
}

const sameFolder = (a, b) => a.split("/").slice(0, -1).join("/").startsWith(b.split("/").slice(0, -2).join("/"));
const shortPath = (p, keep = 3) => { const s = String(p || "").split("/"); return (s.length > keep ? "…/" : "") + s.slice(-keep).join("/"); };

function bomPoll(on) {
  if (on && !BOMC.poll) BOMC.poll = setInterval(async () => {
    const r = await api("/api/bom_status", {});
    if (!r.ok) return;
    const was = BOMC.job && BOMC.job.state; BOMC.job = r.job;
    if (!["running", "cancelling"].includes(r.job.state)) {
      bomPoll(false);
      await bomRefresh();
      if (r.job.state === "done" && was !== "done") { toast("ok", `BOM check of ${r.job.run} done`); }
      else if (r.job.state === "failed") toast("error", `the BOM check failed: ${(r.job.log || []).slice(-1)[0] || "see its log"}`);
      return;
    }
    bomJobDraw();
  }, 1200);
  if (!on && BOMC.poll) { clearInterval(BOMC.poll); BOMC.poll = null; }
}

function bomSelect(id, options, value, onchange, none = null) {
  const sel = h("select", { id, onchange: (ev) => onchange(ev.target.value) },
    ...(none !== null ? [h("option", { value: "" }, none)] : []),
    ...options.map((o) => h("option", { value: o.value, title: o.value }, o.label)));
  sel.value = value || "";
  return sel;
}

function bomJobDraw() {
  const j = BOMC.job || { state: "idle" }, box = $("#bomc-job");
  if (!box) return;
  const running = ["running", "cancelling"].includes(j.state);
  $("#bomc-run").disabled = running || !BOMC.step || !BOMC.bom;
  $("#bomc-cancel").classList.toggle("hidden", !running);
  if (j.state === "idle") { box.replaceChildren(); return; }
  const say = { running: "running", cancelling: "cancelling", done: "done", failed: "failed", cancelled: "cancelled" }[j.state] || j.state;
  box.replaceChildren(h("div", { class: "hint" }, `${j.run}: ${say} · ${Math.round(j.elapsed)} s`
    + (running ? " (reading a large STEP takes about a minute the first time; it is kept for the next run)" : "")),
    j.log && j.log.length && (running || j.state === "failed") ? h("pre", { class: "mono ds-log" }, j.log.slice(-6).join("\n")) : null);
}

function bomDraw() {
  const box = $("#bomc-body");
  if (!box) return;
  const stepOpts = BOMC.steps.map((s) => ({ value: s.path, label: `${s.label} (${s.mb} MB)` }));
  const combined = !!document.getElementById("cad-head-folders");   // in the CAD model card: its header has the folders and the file
  if (combined) { const hf = document.getElementById("cad-head-folders"); hf.replaceChildren(bomFolders()); }
  const out = combined ? [] : [bomFolders()];
  if (combined && !/\.(step|stp)$/i.test(BOMC.step || "")) {
    out.push(h("div", { class: "hint" }, "The BOM check takes a STEP assembly: choose one as the CAD file above."));
    box.replaceChildren(...out); return;
  }
  if (!BOMC.steps.length && !combined) {
    out.push(h("div", { class: "hint" }, "No STEP file in the CAD folders yet: add the folder that holds the assembly (CAD folders, above), or put it in the workspace's cad/ folder."));
    box.replaceChildren(...out); return;
  }
  out.push(h("div", { class: "bomc-form" },
    combined ? null : h("label", {}, h("span", { class: "k" }, "Assembly"), bomSelect("bomc-step", stepOpts, BOMC.step, async (v) => { BOMC.step = v; await bomCandidates(); bomDraw(); })),
    h("label", {}, h("span", { class: "k" }, "BOM"), BOMC.boms.length
      ? bomSelect("bomc-bom", BOMC.boms.map((p) => ({ value: p, label: shortPath(p) })), BOMC.bom, (v) => { BOMC.bom = v; bomJobDraw(); })
      : h("span", { class: "hint" }, "no Markdown or CSV file with a quantity column near this STEP (its folder, two above, one below)")),
    h("label", {}, h("span", { class: "k" }, "Rules"), bomSelect("bomc-rules", BOMC.stepRules.map((p) => ({ value: p, label: shortPath(p) })), BOMC.rule, (v) => { BOMC.rule = v; }, "none (a first look)")),
    h("div", { class: "row-actions" },
      h("button", { id: "bomc-run", class: "btn small primary", title: "the check in a process of its own: the report and the exploded page into " + (BOMC.dir || "design/bom/"),
        onclick: async () => { const r = await act("bom_run", { step: BOMC.step, bom: BOMC.bom, rules: BOMC.rule || null, parts_dir: BOMC.partsDir }); if (r.ok) { BOMC.job = r.job; bomJobDraw(); bomPoll(true); } } }, "Run the check"),
      h("button", { id: "bomc-cancel", class: "btn small danger hidden", onclick: async () => { const r = await act("bom_cancel"); if (r.ok) { BOMC.job = r.job; bomJobDraw(); } } }, "Cancel"),
      h("span", { class: "hint" }, "rules: the decisions the check cannot make (docs/bom-check-workflow.md)"))));
  out.push(h("div", { id: "bomc-job" }));
  const runs = combined ? BOMC.runs.filter((r) => r.step === BOMC.step) : BOMC.runs;
  if (runs.length) {
    out.push(h("div", { class: "bomc-runs" }, ...runs.map((r) => {
      const s = r.summary || {};
      const counts = r.summary ? `${s.agree} rows agree · ${s.differ} differ · ${s.unaccounted_kinds} kinds not in the BOM` : "no report";
      const when = new Date(r.mtime * 1000).toLocaleString();
      return h("div", { class: "bomc-run" },
        h("b", {}, r.run), h("span", { class: "hint", title: `${r.step}\n${r.bom}${r.rules ? "\n" + r.rules : ""}` }, `${counts} · ${when}`),
        h("span", { class: "quick" },
          r.summary ? h("button", { class: "btn small primary", title: "the parts of the rows that differ and the parts the BOM does not list, chosen and isolated in the 3D view", onclick: () => bomShow3d(r) }, "Show in 3D") : null,
          h("a", { class: "btn small", href: `/bom/${encodeURIComponent(r.run)}/report.md`, target: "_blank", rel: "noopener", title: "the report (Markdown)" }, "Report"),
          h("button", { class: "btn small danger", title: "delete this run's report and page", onclick: async () => { if (!confirm(`Delete the BOM check of ${r.run}?`)) return; const x = await act("bom_delete", { run: r.run }); if (x.ok) { BOMC.runs = x.runs; bomDraw(); } } }, "✕")));
    })));
  }
  box.replaceChildren(...out);
  bomJobDraw();
}

// the parts a BOM check found doubtful, in the studio's one 3D view: chosen and isolated (by their names in the CAD file's part list)
async function bomShow3d(run) {
  if (typeof PRT === "undefined" || PRT.path !== run.step) { toast("error", "choose that assembly as the CAD file first"); return; }
  if (!PRT.parts.length) { toast("error", "load its parts first (1 · Parts)"); return; }
  const rep = await (await fetch(`/bom/${encodeURIComponent(run.run)}/report.json`, { cache: "no-store" })).json();
  const names = new Set([...rep.lines.filter((l) => l.status !== "ok").flatMap((l) => l.parts || []), ...(rep.unaccounted || []).map((u) => u.name)]);
  const ids = PRT.parts.filter((p) => names.has(p.name) && PRT.meshed.includes(p.id)).map((p) => p.id);
  if (!ids.length) { toast("ok", "every part agrees with the BOM"); return; }
  PRT.selected = ids;
  await cadShow(ids, true);
  toast("ok", `${ids.length} parts of ${names.size} kinds that differ or are not in the BOM: chosen in the 3D view (1 · Parts: Show all brings the rest back)`);
}

// the exploded page over the whole studio window (the side panel is too narrow for it): Esc or ✕ closes it
function bomOverlay(run, hash = "") {
  bomOverlayClose();
  const url = `/bom/${encodeURIComponent(run.run)}/explode.html?t=${Math.round(run.mtime)}${hash ? "#" + hash : ""}`;
  const s = run.summary || {};
  const box = h("div", { id: "bomc-overlay", role: "dialog", "aria-label": `exploded assembly: ${run.run}` },
    h("div", { class: "bomc-ohead" }, h("b", {}, `BOM check · ${run.run}`),
      h("span", { class: "hint" }, run.summary ? `${s.agree} rows agree · ${s.differ} differ · ${s.unaccounted_kinds} kinds not in the BOM` : ""),
      h("a", { class: "btn small", href: url, target: "_blank", rel: "noopener", title: "in a tab of its own" }, "↗ New tab"),
      h("button", { class: "btn small", title: "close (Esc)", onclick: bomOverlayClose }, "✕")),
    h("iframe", { src: url, title: `exploded assembly: ${run.run}` }));
  document.body.append(box);
  document.addEventListener("keydown", bomOverlayKey, true);
}
function bomOverlayKey(ev) { if (ev.key === "Escape") { ev.stopPropagation(); bomOverlayClose(); } }
function bomOverlayClose() {
  const o = document.getElementById("bomc-overlay");
  if (o) o.remove();
  document.removeEventListener("keydown", bomOverlayKey, true);
}

// the CAD folders: where the STEP files (and their BOMs) are looked for, besides the workspace and the examples; kept in the workspace's
// design/cad_folders.json (bom_web.py). The studio's machine's paths: typed, with its sub-folders suggested
function bomFolders() {
  const list = BOMC.folders || [], env = BOMC.envFolders || [];
  const say = h("span", { class: "hint", id: "bomc-fsay" });
  const dl = h("datalist", { id: "bomc-dirs" });
  const inp = h("input", { type: "text", id: "bomc-folder", list: "bomc-dirs", placeholder: "/home/…/cad  (a folder on the studio's machine)", spellcheck: "false",
    oninput: () => { clearTimeout(BOMC.ftimer); BOMC.ftimer = setTimeout(async () => {
      const r = await act("bom_dirs", { path: inp.value });
      if (!r.ok) return;
      dl.replaceChildren(...r.dirs.map((d) => h("option", { value: d + "/" })));
      say.textContent = r.is_dir ? (r.steps_here ? `${r.steps_here >= 500 ? "500+" : r.steps_here} STEP files in it` : "no STEP file in it (two levels down)") : "";
    }, 250); },
    onkeydown: (ev) => { if (ev.key === "Enter") add(); } });
  const add = async () => {
    const r = await act("bom_folder_add", { path: inp.value.replace(/\/+$/, "") || "/" });
    if (r.ok) { BOMC.folders = r.folders; BOMC.step = ""; await bomRefresh(); if (typeof cadRefresh === "function") cadRefresh(); toast("ok", "CAD folder added"); }
  };
  const box = h("details", { class: "bomc-folders", open: BOMC.foldersOpen ?? (typeof PRT !== "undefined" ? !PRT.files.length : !BOMC.steps.length), /* folded, unless nothing is found */ ontoggle: (ev) => { BOMC.foldersOpen = ev.target.open; } },
    h("summary", { class: "hint" }, `CAD folders (${list.length + env.length})`, h("span", { class: "hint" }, " where the STEP files and their BOMs are looked for")),
    ...list.map((f) => h("div", { class: "bomc-folder" }, h("span", { class: "mono" + (f.exists ? "" : " bad"), title: f.exists ? "" : "not there now" }, f.path),
      h("button", { class: "btn small danger", title: "take it off the list (its files stay)", onclick: async () => { const r = await act("bom_folder_remove", { path: f.path }); if (r.ok) { BOMC.folders = r.folders; BOMC.step = ""; await bomRefresh(); if (typeof cadRefresh === "function") cadRefresh(); } } }, "✕"))),
    ...env.map((f) => h("div", { class: "bomc-folder" }, h("span", { class: "mono" }, f), h("span", { class: "hint" }, "WORLDSTUDIO_CAD"))),
    h("div", { class: "bomc-folder" }, inp, dl,
      h("button", { class: "btn small", title: "look through the studio's machine's folders", onclick: () => bomBrowse(inp.value || BOMC.browsePath || "") }, "Browse…"),
      h("button", { class: "btn small primary", onclick: add }, "Add a CAD folder")), say,
    h("div", { id: "bomc-browser" }));
  if (BOMC.browsing) setTimeout(() => bomBrowse(BOMC.browsePath), 0);   // (open again after a redraw)
  return box;
}

// a folder browser of the studio's machine (the files are there, not on this computer: the browser's own file picker cannot reach
// them): the path as buttons, the sub-folders, the STEP files in it; Use this folder adds it
async function bomBrowse(path) {
  const r = await act("bom_dirs", { path: path && !path.endsWith("/") ? path + "/" : path });
  const box = document.getElementById("bomc-browser");
  if (!r.ok || !box) return;
  BOMC.browsing = true; BOMC.browsePath = r.path;
  const parts = r.path.split("/").filter(Boolean);
  const crumbs = [h("button", { class: "btn small ghost", onclick: () => bomBrowse("/") }, "/"),
    ...parts.map((x, i) => h("button", { class: "btn small ghost", onclick: () => bomBrowse("/" + parts.slice(0, i + 1).join("/")) }, x + "/"))];
  const close = () => { BOMC.browsing = false; box.replaceChildren(); };
  box.replaceChildren(h("div", { class: "bomc-browse" },
    h("div", { class: "bomc-crumbs" }, ...crumbs),
    h("div", { class: "bomc-browse-bar" },
      h("button", { class: "btn small", disabled: !r.parent, onclick: () => bomBrowse(r.parent) }, "↑ Up"),
      h("button", { class: "btn small", onclick: () => bomBrowse(r.home) }, "⌂ Home"),
      h("span", { class: "hint" }, r.system ? "a system folder: not for CAD" : r.steps_here ? `${r.steps_here >= 500 ? "500+" : r.steps_here} STEP files here` : "no STEP file here (two levels down)"),
      h("button", { class: "btn small primary", disabled: r.system || r.path === "/", title: r.path,
        onclick: async () => { const x = await act("bom_folder_add", { path: r.path }); if (x.ok) { close(); BOMC.folders = x.folders; BOMC.step = ""; await bomRefresh(); if (typeof cadRefresh === "function") cadRefresh(); toast("ok", "CAD folder added"); } } }, "Use this folder"),
      h("button", { class: "btn small ghost", title: "close", onclick: close }, "✕")),
    h("div", { class: "bomc-dirlist" },
      ...(r.dirs.length ? r.dirs.map((d) => h("div", { class: "bomc-dir", title: d, onclick: () => bomBrowse(d) }, "📁 " + d.split("/").pop()))
        : [h("div", { class: "hint" }, "no sub-folders")])),
    r.step_names.length ? h("div", { class: "hint mono bomc-steps" }, ...r.step_names.map((n) => h("div", {}, "▸ " + n)), r.steps_here > r.step_names.length ? h("div", {}, "…") : null) : null));
}
