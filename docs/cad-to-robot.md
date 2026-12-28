# From a CAD model to a moving robot

A robot that exists only as a STEP (or STL) assembly, made into the project's robot and moved in MuJoCo, Steel or Isaac Sim, all
in the studio's Design tab (the **CAD model** card) and its one 3D view. A project loads URDF robots, always; a project made from a
CAD model has a placeholder URDF until the one made from the CAD is saved over it.

```
Use as the project's CAD model  →  placeholder robot (no simulator)  →  1 Parts (tree) · 2 Explode · 3 Robot: links, joints, masses
   →  Create and validate  →  Save to the project (over the placeholder)  →  bind MuJoCo | Steel | Isaac  →  it moves
```

## 1. The project's CAD model

The example: [examples/rebot_dm_cad](../examples/rebot_dm_cad/project.yaml), the reBot B601-DM made this way (its STEP not in the
repository: Seeed's reBot-DevArm, in `robot_world/data/cad/`; no simulator bound).


In the card's header, with a STEP or STL as the CAD file: **Use as the project's CAD model**. The project file gets:

```yaml
cad:                           # its CAD model (written by worldstudio)
  file: ../cad/reBot_B601_DM_v1.1_20260625.step   # the STEP or STL (relative to this file, or absolute)
  robot: robot/rebot_dm.yaml   # the robot it becomes
  spec: cad_robot.json         # optional: its links and joints (the Robot tab's; default cad_robot.json here)
robots:
  - robot/rebot_dm.yaml
```

and `robot/rebot_dm.urdf` is a **placeholder**: a 5 cm base and one locked joint called `placeholder` (a robot config needs a
joint). Its config's `runner.kind: none`: no simulator is bound, so no runner or controller starts. The card then opens on that file
by itself (its parts read and meshed the first time: a minute for a 35 MB STEP, cached after). **Export STL** (the whole assembly,
or the chosen parts, in mm) and **STL a part (.zip)** are in the header too.

## 2. Parts: the assembly tree

![1 · Parts: the tree, a selection and its properties](images/cad-robot/0-parts-tree.png)

The STEP's assemblies, sub-assemblies and parts as a tree, as a CAD program's assembly tree has them (same-named parts in one
assembly are instances: `<1>`, `<2>`). The tree and the 3D view select the same parts:

- **select**: a click (Ctrl adds or takes out, Shift a range); an assembly's row selects all its parts; a click in the 3D view
  opens the tree down to that part. **Double click**: zoom to it.
- **visibility**: the eye on each row hides or shows the part or the whole assembly (◐: some of it shown).
- **the view bar** (above the card's tabs, the one place for what the 3D view shows, in every tab): the selection (× clears it),
  **Isolate**, **Hide**, **Show all**, **Zoom to**, **see-through** (the parts not selected faint), colours **by kind** or **by link**,
  the joints' arrows (none, the open joint, all), **hide the scene** (robots, floor), **CAD parts** or the **simulator**'s view.
- **keys** (the Design tab, not while typing): H hide, Shift + H show all, I isolate, F zoom, Esc select nothing (or end a joint's
  picking), Ctrl + A in the tree selects all listed.
- **right click**: isolate, hide, show, zoom, select only these, their axes, **add to a robot link** (→ base, → link1…) or take out of one.
- **Axes** (the switch above the tree): the assembly's bores and shafts, found on the meshes (a few seconds the first time, kept
  with them). Cylinder faces on one line (within 2° and 1 mm) are one axis, whatever part they are on: a joint's axis shows as
  one line through the motor, its bearing and the next link's bore. Filters: the smallest diameter, screws, only the axes through
  the selected parts. A click shows the axis in the 3D view (red, with its parts selected); Ctrl + click a second to **measure**
  the angle and distance between them; the eye keeps a line shown; right click → **use for a robot joint**. The joints on an axis are
  tagged on its row.
- **search** (names and assemblies) and the chips (structural, motors, screws and nuts) narrow the tree; Show all shows what is
  listed. A part already in a robot link has the link's name on its row, in the link's colour.
- under the tree, the selection's **properties**: one part's assembly, type, volume (and its mass in aluminium), size, box and
  mesh; several parts' count, volume, types and sub-assemblies.

![1 · Parts → Axes: the assembly's bores and shafts, two of them measured](images/cad-robot/6-axes.png)

How it compares with SolidWorks, feature by feature: [cad-viewer-vs-solidworks.md](cad-viewer-vs-solidworks.md).

The strength study (FEA) of a part, or of a few parts bonded together, is a card of its own under the CAD model card
(**Strength (FEA)**): it follows the tree's selection.

## 3. Explode

![2 · Explode](images/cad-robot/1-explode.png)

At two levels, as the BOM check's exploded page had them:

- **groups apart**: the sub-assemblies out from the assembly's middle, or (once the Robot tab has links) the **robot links along
  their joints**: each link out from its parent along its joint's axis (out of its bearing), chained down the arm;
- **parts apart**: each part out from its group's middle.

**A part's own direction**: choose parts in the 3D view (a click, Shift + drag), a direction (±x, ±y, ±z or typed) and a distance
(mm at amount 1): those parts move along it instead. Kept with the file's parts (`explode.json` in its cache).

**Animated GIF**: as built to the explosion and back, from the 3D view's camera as it is, rendered by the browser that shows it
(frames and size set in the panel). It is written to the design folder's `export/` and shown under the button.

![the GIF's first and middle frames](images/cad-robot/2-explode-gif-frames.png)

## 4. Robot: links, joints, masses, the URDF, the simulator

![a link's parts and its joint's axis](images/cad-robot/5-link-parts-axis.png)

1. **Links**: the base, then one a joint. *Links from the sub-assemblies* makes one a sub-assembly, each on the one before (check the
   parents). Each link has its **parts list** (by sub-assembly): **+ Add selected** (the tree's or the 3D view's selection; a part is
   in one link, so adding it takes it out of another), **− Remove selected**, × on a row or a sub-assembly, **Select**, **Isolate**,
   **+ a sub-assembly**, **Empty**. *Colour the parts by link* colours each link's parts in the 3D view (the selection stays orange).
2. **Joints**: each link's parent, the type, the **axis**: a **detected** axis (★: through this link's or its parent's parts), **pick
   faces** (picking starts at once: click a bore, shaft or flange in the 3D view, the axis and its point are fitted to the faces;
   Done or Esc ends it), a principal direction (±x, ±y, ±z of the CAD), or typed; **⇄ Flip** turns it round. Its
   **point**: the picked faces' centre line, typed, or the *middle of the selection* (a motor, a bearing). The open joint's axis is
   the orange arrow in the 3D view (the view bar's *all joints*: all of them, the others blue). Then the limits, the effort (the simulator
   caps the drive there) and the speed.
3. **Mass and inertia**: a material a link (volume × density) or a typed mass; *Calculate* gives each link's mass, centre of mass
   and inertia from the meshes.
4. **Create and validate**: the URDF and its meshes are built into `robot/.staging/<name>/` and checked: moving joints, the mesh
   files, link masses above 0, physical inertias (positive, triangle inequality), limits in order, it loads as a robot (Pinocchio),
   MuJoCo compiles it (its compiled mass, against the URDF's moving links: MuJoCo leaves out the base fixed to the world), and it
   holds its pose under gravity for 1 s with its drives at their effort limits.
5. **Save to the project**: the URDF and meshes over the robot's (the placeholder), its config's joints, tip and drives (implicit,
   the full effort at about 6° or 2 mm off, kd = 0.06 kp) rewritten, its simulator kept; the project opens again with the robot.
6. **Simulator**: none | MuJoCo | Steel | Isaac Sim writes the config's `runner.kind`; the project opens again and its runner and
   controller start (Tasks shows them, and switches the simulator too). Move it with Explore's sliders and **Go**, or Control.

![create and validate](images/cad-robot/3-validate.png)

## Checked (2026-12-26, w1, in a test studio)

The reBot B601-DM's STEP (326 parts) set as a project's CAD model from the page; its six links and five joints (the axes found in the
earlier simulator check) created and validated in 80 s: every check passed, 7.44 kg from the parts with every link in aluminium
(Seeed gives 4.93 kg: set the links' masses or materials), 5.275 kg compiled for the moving links. Saved over the placeholder,
bound in turn, moved through the studio to j1 0.6, j3 0.2 rad:

| Simulator | Reached (live, 250 Hz) |
|---|---|
| MuJoCo | 0.600, 0.200 |
| Steel | 0.600, 0.200 |
| Isaac Sim | 0.600, 0.200 |

The explosion at both levels, a part's own direction (the base plate down 120 mm) and a GIF (7 frames) worked in the page.
The tree (later the same day, on `examples/rebot_dm_cad`, 326 parts): selecting an assembly and Ctrl-clicking a part, the right click
menu, Isolate (4 shown) and Show all (326), search, adding Link2's parts to link2 from the menu, a link's × and its axis buttons
(+y, Flip, typed) and both 3D options (196 parts coloured, 5 joints' arrows drawn, removed when leaving the Robot tab) worked through
the page; the test browser had no 3D view (software GL), so what the 3D view drew was read from the server, not looked at.
The axis viewer on the same file: 3168 cylinder faces → 164 axes at Ø ≥ 4 mm (2 s, then kept); the arm's joint lines among the
first six (the base +z through the origin, j2 +y through (−20, 0, 143.5) mm, j3, j4 +y, j5 +z, the wrist +x); j2 to j3 measured
parallel, 264.00 mm apart; "use for j2" set the joint; pick faces started picking (the server's mode jax2) and Esc ended it; H,
Shift + H, Esc worked. A face click itself was tried on the server (a ray at the J4310's bore: a cylinder, Ø 56.8 mm, along y),
not with a mouse in a 3D view. The
studio must use fastmq with broadcast mode (`worldstudio/run.sh` sets it up). Not checked: face picking with a mouse (the builder's,
unchanged), the GIF in a GPU browser (only in a software-rendered one: about 25 s a frame there), a robot other than the reBot.
