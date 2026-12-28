# The studio's CAD assembly viewer against SolidWorks

What the Design tab's **CAD model** card (1 · Parts, 2 · Explode, 3 · Robot) and the **Strength (FEA)** card do, against the
assembly tools a SolidWorks user expects. The SolidWorks column is SolidWorks' assembly features as documented (FeatureManager
design tree, graphics area, Assembly Visualization, exploded views and others). It is written from what SolidWorks documents, not
checked side by side against a SolidWorks installation.

✓ done · ◐ partly · ✗ not there · — on purpose not there.

## The tree and the selection

| SolidWorks | The studio | |
|---|---|---|
| FeatureManager design tree: assembly → sub-assemblies → parts | the STEP's assembly paths as a tree (1 · Parts) | ✓ |
| Instances `<1>`, `<2>` | same-named parts in one assembly numbered in the file's order | ✓ |
| Expand and collapse; the tree opens to a part picked in the graphics area | ▸/▾ on each row, ▾ all / ▸ all; a click in the 3D view opens the tree down to the part and scrolls to it | ✓ |
| Filter the tree (search box) | search by part or assembly name, plus chips by kind (structural, motors, screws and nuts) | ✓ |
| One selection for the tree and the graphics area | the same: the tree, the 3D view and the Robot tab's parts lists | ✓ |
| Ctrl and Shift multiple select | Ctrl adds or takes out, Shift a range (tree); Ctrl + click (3D view) | ✓ |
| Box select in the graphics area | Shift + drag (Ctrl + Shift adds) | ✓ (the keys differ) |
| Select by a whole sub-assembly | its row in the tree | ✓ |
| Selection filters (faces, edges, vertices) | faces only, and only while picking a joint's axis or an FEA support or load | ◐ |
| Right click context menu | isolate, hide, show, zoom, select only these, add to a robot link, take out of a link | ◐ (a smaller menu) |
| Rename, reorder, drag parts between sub-assemblies | the tree is read from the STEP and is not edited | — |

## Display

| SolidWorks | The studio | |
|---|---|---|
| Heads-up View toolbar: one place for the display | the view bar above the card's tabs: the selection, Isolate, Hide, Show all, Zoom to, see-through, colours, joint arrows, the scene, CAD parts or simulator; the same in every tab | ✓ |
| Hide / Show components (eye, Tab / Shift + Tab) | the eye on each row (◐: partly shown); H hides the selection, Shift + H shows all | ✓ (other keys: a browser's Tab moves the focus) |
| Isolate (and Exit Isolate) | Isolate; Show all to come back | ✓ |
| Change Transparency of a component | *see-through*: every part not selected faint | ◐ (not per part) |
| Zoom to Selection, Zoom to Fit (F) | Zoom to, F, a double click on a row | ✓ |
| Isolate from the keyboard, Esc clears the selection | I isolates, Esc selects nothing (or ends the picking of a joint's faces), Ctrl + A in the tree selects all listed | ✓ |
| Temporary Axes (every cylindrical face's axis shown) | the axis viewer (1 · Parts → Axes): every bore and shaft found on the meshes, coaxial faces of several parts as one line, filtered by diameter, screws, or the selected parts; each shown as a line, its parts selected by a click | ✓ (found on the meshes, not on the exact surfaces: about 0.1 mm) |
| Appearances and colours per component | colours by kind (part, motor, screw), *colour the parts by link* in the Robot tab, the selection orange | ◐ |
| Display States, Configurations | — | ✗ |
| Suppress, Lightweight, Large Assembly Mode | parts can be left unmeshed; nothing else | ✗ |
| Section View | only on FEA results (a cut through the stress) | ✗ for the assembly |
| Measure | between two axes (angle, distance between the lines) | ◐ (no point, edge or face measures) |

## Properties and data

| SolidWorks | The studio | |
|---|---|---|
| Component Properties (name, path, file) | the selection's properties under the tree: assembly path, type, volume, size, box, mesh, its robot link | ✓ |
| Mass Properties (mass, centre of mass, inertia) | a part's volume and its mass in aluminium; each link's mass, centre of mass and inertia (Robot tab, Calculate) | ◐ (per link, not per part) |
| Assembly Visualization (sort and colour the parts by a property) | — (the tree sorts by the file's order) | ✗ |
| Bill of Materials table | 4 · BOM check: the assembly checked against its BOM file | ◐ (a check, not a table to edit) |
| Interference Detection | the BOM check's simulation reports links touching while they move; nothing in the viewer | ◐ |

## Explode, motion and analysis

| SolidWorks | The studio | |
|---|---|---|
| Exploded View: steps, each component's direction and distance | 2 · Explode: sub-assemblies (or robot links along their joints) apart, then parts apart; a part's own direction and distance | ◐ (one explosion, not saved steps) |
| Animate the explosion, save the video | an animated GIF, rendered by the browser | ✓ |
| Mates | — (the robot's joints in 3 · Robot are what moves; no geometric mates) | — |
| A concentric mate's reference: a cylindrical face, a temporary axis, Reverse direction | a joint's axis from a detected axis, faces picked in the 3D view, ±x/±y/±z or typed; ⇄ Flip | ✓ |
| Motion Study | 3 · Robot: links, joints, masses → a URDF, validated, moved in MuJoCo, Steel or Isaac Sim | ✓ (another way) |
| SolidWorks Simulation (static FEA, frequency) | the Strength (FEA) card: one part or a few bonded, supports, loads, mesh, stress, displacement, safety factor, modes | ✓ (its own card) |

## Left for later, the most useful first

1. Transparency per part, not only for "everything not selected".
2. Measures beyond axes: point to point, between two faces.
3. Clicking an axis line in the 3D view (today: its row, or its parts).
4. A section plane through the assembly.
5. Sorting and colouring the tree's parts by volume, mass or kind (as Assembly Visualization does).
6. Saving more than one explosion (steps).
