# A project: what runs, what each file configures, and the edit-run cycle

This page explains how a World Studio project is put together: why a simulator node (`cell` or `line`) has to run,
what every process and every config file is for, and what you have to restart after you change something. It is
the map; the details are in [worldstudio/README.md](../worldstudio/README.md) (the studio),
[robotnode/README.md](../robotnode/README.md) (the nodes) and [fieldbus.md](fieldbus.md) (the TCP protocol and the PLC code).

## 1. Why the `cell` node has to run

Everything else in a project is a **client** of one process that owns the physics. That process is the simulator
node: `cell` (the robots and the line in one MuJoCo, so a robot can touch a conveyor and a parcel) or, when the
project has no `cell:` block or `cell.line: false`, a node called `line` (the conveyors and parcels alone). Without
it nothing moves, and nothing else can work:

| process | what it needs from the simulator |
|---|---|
| the **studio** (the page, the 3D view) | the parcels' and moving parts' poses, the sensors and the unit states (topics `line_bodies`, `line_sensors`, `line_state`). The studio draws the static world from `project.yaml` itself, but it does not simulate; with no simulator the belts and parcels stand still and the *Line* tab says the line is not running |
| the **gateway** | the line's layout (`L`) and input image (`I`) every scan, from the line's inner controller (topics `..._fieldbus_inputs`/`_outputs`). Without them it has no layout to offer: the TCP pill reads *TCP no sim*, and a PLC's `LAYOUT_CHECK` is answered 2 (no simulation) |
| your **PLC** (PLCSIM, plc_mock, a real controller) | the gateway, hence the simulator: its inputs are the line's feedback, its outputs are applied to the line as commands at the next scan |
| a robot's **controller** | the robot's `state` and `command` topics, which the simulator serves (the cell serves each robot's topics as its own runner would) |

The simulator is also the clock: `sim_t` and the real-time scale come from it, and the gateway's watchdog counts
simulation time as well as wall time (a paused simulation never trips it).

**What you can leave out.** The simulator is the one node a project cannot do without. The others are optional:

| case | what runs |
|---|---|
| a PLC outside (PLCSIM, hardware) controls the line, no robot motion | the simulator and the gateway. No `plc <channel>` stand-in (leave `fieldbus.plc` out), no Python `controller <robot>` (`nodes: {controller ur5e: {enabled: false}}`), no `line.controllers:` program |
| the same, and no robots at all | `cell: {robots: [], line: true}` runs only the line in the `cell` node; or leave the `cell:` block out and the `line` node runs it. `robots: []` in the project file |
| robots driven by Python controllers, no PLC | the simulator and a `controller <robot>` each, no `fieldbus:` block, no gateway |
| a robot on real motors or in Isaac | it stays out of the cell (`cell.standalone`, or `runner.kind: hardware`) and runs in its own `runner` node |

The Python files a project can name (`line.controllers`, `fieldbus.plc`) are **only for running without an outside
PLC**: a program for the simulator's own scan, or for robotnode's PLC stand-in. In the PLCSIM case they are not used.
If a named PLC program is missing, no stand-in is planned and the log says so; an entry in `nodes:` for a node the
project does not plan now is kept in the file but ignored.

## 2. The processes and how they are connected

```
                    ┌────────────── project.yaml, cell_fieldbus.yaml, robots/*.yaml ──────────────┐
                    │  (each process reads the files it needs once, when it starts)               │
                    ▼                                                                             ▼
 browser ──HTTP/SSE/ws──▶  studio (worldstudio)  ◀── fastmq topics ──▶  cell  (MuJoCo: robots + line, 500 steps/s)
   3D view = viser            starts and stops the nodes                  │  line_bodies / sensors / state / request
   (through the studio)       draws the world, drives the Line tab        │  <robot>_state / command ...
                                                                          │  <ns>_fieldbus_inputs / outputs
                                                                          ▼
                                                          gateway  ◀── fastmq ──  (the inner controller, inside the cell)
                                                             │ one TCP port per channel (5101 plc, 5102 demo)
                                                             ▼
                                                  PLC: PLCSIM / plc_mock / hardware      controller <robot> (Python)
```

- **fastmq** (shared memory, one machine) carries the topics between the simulator, the gateway, the controllers and
  the studio. All of these therefore run on the same machine; in this setup, in WSL.
- **TCP** (one port per channel) is the only network leg of the control loop: the gateway to the PLC.
- **HTTP** is the page's own leg: the browser to the studio, with the 3D view's websocket proxied through the studio.
  This and the PLC's TCP are the two legs that cross the Windows/WSL boundary (see section 5).

## 3. The configuration: which file says what, and who reads it when

| file | what it configures | read by | when |
|---|---|---|---|
| `project.yaml` `robots:`, `world:` | the robots in the project, where they stand, the objects and the **assets** (conveyors, sensors, sources, chutes, panels) | the studio, the simulator, the runners, the gateway (for the layout) | at each start of the process. The studio's *Save* writes it |
| `project.yaml` `line:` | the line's timestep, scan, traction, speed; `controllers:` (programs for the simulator's scan, optional); `fieldbus: {config, plc}` | the simulator, the gateway, the studio's node planner | at start |
| `project.yaml` `cell:` | which robots share the simulator with the line (`robots`, `line`, `standalone`, `timestep`, `speed`) | the node planner (`cell.plan`), the cell | at start. It decides *which nodes exist*: `cell` or `runner ...` plus `line` |
| `project.yaml` `nodes:` | per node: `autostart`, `delay`, `args`, `python`, `enabled`; your own tasks (`run:`) | the studio (`nodes.py`) | when the project is opened or the nodes are started. The *auto* boxes write it |
| `cell_fieldbus.yaml` | the gateway's **channels**: port, node id, endian, watchdog, and the *inputs* (what the PLC reads) and *outputs* (what it writes) as devices and typed fields | the gateway, the generated PLC code (`st_export`), the PLC stand-in. The Fieldbus tab writes it | at start of the gateway |
| `robots/*.yaml` | a robot: URDF, link topics, runner, controller | the runner or cell, the controller, the studio | at start |
| generated PLC code (`plc.st` in the AX project) | `Serialize`/`Deserialize` and the `FieldbusContract` with the layout **fingerprints** of the two images | the PLC | at the PLC's build |

Two rules follow from "read at start":

1. **A running process never sees an edit.** The studio notes this: when a file a running node read has changed, the
   status bar shows an amber *↻ restart needed: cell_fieldbus.yaml* and a toast names the files. *↻ Restart all*
   stops every running node and starts them again with their delays (the gateway before its PLC); a node's own ▶ ■
   and *↻ Restart line* (which saves first) are the narrower tools. The check compares file times, so any save of
   `project.yaml` counts, including a changed *auto* box.
2. **The PLC and the gateway must agree on the layout.** The PLC sends the two fingerprints in its `LAYOUT_CHECK`;
   the gateway answers 1 if both match its channel, 0 if not, 2 if it has no simulation. A gateway that started
   before the Fieldbus tab saved a new layout still serves the old one, so a PLC built from the new layout gets
   verdict 0 (*LayoutMismatch*) and the loop never starts. The cure is to restart the gateway (or *Restart all*), not
   to rebuild the PLC.

## 4. The edit–run cycle

The same cycle for a change to the plant (assets, sensors, panels) and to the fieldbus (what the PLC sees):

1. **Edit in the studio.** *Layout* or *Explore* places assets; the *Fieldbus* tab ticks which devices and fields
   go into a channel. The page writes `project.yaml` (*Save*) and `cell_fieldbus.yaml`.
2. **Restart what read the old files.** The studio flags this (*restart needed*); *↻ Restart all* is the safe default.
   A device the running line does not have yet shows *"the running line does not have this asset yet"* until the
   cell restarts.
3. **Regenerate the PLC code** if the fieldbus layout changed: `python -m robotnode.fieldbus.st_export
   cell_fieldbus.yaml --channel plc --namespace Fieldbus.plc -o plc.st` (run in `robotnode/`, with its `src` on the
   path; the Fieldbus tab shows the same code). The fingerprints change with the layout, so the PLC must be rebuilt.
4. **Test the program in the AX tooling** (language server `st_lsp.py check`, AxUnit tests via `st_sim_tests.py`).
   These run in Python and need no licence or PLC.
5. **Build and load** (`apax build`, then download to PLCSIM or the PLC; this is done by hand, not by the agent).
6. **Run.** The PLC connects to the gateway's port, checks the layout, sends HOLD, then the cyclic exchange starts.
   Watch it in the studio: the TCP pill (clients, images a second, round trip), the *Fieldbus* tab's gateway card, the
   *Line* tab, and the PLC's own monitor. A panel button pressed in the studio is held for `press_time`, appears in
   the input image as `control_panel_1.start`, and the PLC's lamp outputs come back as LED commands.
7. **Loop** back to step 1 with what you saw.

In the studio the project is a list of **nodes**, so most steps are buttons: *▶ Run* (the ones that autostart),
*■ Stop all*, *↻ Restart all*, each node's own ▶ ■ and log. The nodes' *auto* boxes decide what *Run* starts. A
PLCSIM project normally autostarts only `cell` and `gateway`.

## 5. Running across Windows and WSL

The simulation nodes need Linux (fastmq shared memory, MuJoCo, a C kernel built on first use), so they run in WSL. The
PLC (PLCSIM) and the browser are on Windows. Two legs cross the boundary:

- **The page.** `http://localhost:8092/` from Windows goes through WSL's `wslrelay`, which is fast but wedges on a port
  that had many browser connections. The alternative is a loopback forward to the WSL address:
  `tools/wsl_forward.ps1` (administrator PowerShell) makes `http://127.0.0.1:18092/`; the studio must then listen on
  all addresses (`HOST=0.0.0.0`), and the forward is set again after a reboot (WSL's address changes).
- **The PLC.** `netsh interface portproxy` from the PLCSIM network address to the gateway's port (5101).
- **The graphics card.** WSL uses Windows' NVIDIA driver, which Windows puts in `/usr/lib/wsl/lib`. Update that driver in
  Windows; do not install a Linux NVIDIA driver inside WSL. If one is there (a `libcuda.so` in `/lib/x86_64-linux-gnu`), it
  sees no card, and Warp opens it first: Steel and MuJoCo's GPU mode then say *no CUDA-capable device*, while torch and
  `nvidia-smi` still work. `worldstudio/run.sh` puts Windows' driver first for all it starts (the studio, its nodes, Isaac,
  the tests), and so do Steel's own commands (`robotnode runner`, `selftest`, `line`; `robotnode/gpu.py`). For a Python of
  your own:

  ```bash
  export LD_LIBRARY_PATH=/usr/lib/wsl/lib
  ~/.venv/bin/python -c "import warp as wp; wp.init()"    # lists "cuda:0" when the card is found
  ```

  CUDA itself comes with the Python packages (torch's and Warp's own), so no CUDA Toolkit is needed.

On this machine the virtual switch for WSL had Npcap and the Siemens PROFINET drivers bound to it, which held packets
for 1 to 2 s about every 4 s (pings from Windows to WSL showed it): the 3D view froze at that rhythm. Unbinding those
four drivers from the WSL adapter (`tools/ubind_wsl.ps1`) cleared it. If a link feels uneven, the **link** pill in the
status bar measures it from the page: events a second and the longest silence, the round trip of a small request,
and the frames the page draws; its tooltip says whether a stall looks like the network, the studio or the browser.

## 6. When something does not work

| what you see | likely cause | what to do |
|---|---|---|
| nothing moves in the 3D view, *TCP no sim* | the simulator node is not running or has no line | start `cell` (or `line`) from the nodes' list; check its log |
| PLC monitor: *LayoutMismatch*, verdict 0 | the gateway serves another layout than the PLC was built from (an older gateway, or the PLC code is older than the Fieldbus tab's last save) | *↻ Restart all*; if it stays, regenerate the PLC code from the current `cell_fieldbus.yaml` and rebuild |
| *LayoutMismatch*, verdict 2 | the gateway has no simulation | the simulator is down or still starting |
| the studio's *Explore* says the line does not have the asset | the cell started before the asset was added | *↻ Restart line* or *Restart all* |
| a button or lamp is missing from the Fieldbus tab's list | the device is not in the running line, or not ticked into the channel | restart, then tick it in the channel |
| the page opens from WSL but not from Windows, or hangs | the Windows port forwarder (section 5) | use the loopback forward on another port; see the *link* pill |
| Steel or Warp: *no CUDA-capable device*, but `nvidia-smi` shows the card | in WSL, a Linux NVIDIA driver hides Windows' own (section 5) | start through `run.sh`, or set `LD_LIBRARY_PATH=/usr/lib/wsl/lib` |
| *nodes.X: not a node of this project* | a typo in the `nodes:` block (a planned name that is not planned now is ignored) | fix the name, or give the task a `run:` |
