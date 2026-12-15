# SolidCraft project folder

A studio workspace for what is designed in the Model tab ([SolidCraft](https://github.com/tangency-labs/solidcraft), hosted by the studio; install it
with `python tools/get_solidcraft.py`). Open it as a workspace:

    worldstudio/run.sh project examples/solidcraft/crx10ia_compare      # the two arms side by side
    python -m worldstudio examples/solidcraft                           # the workspace: Model tab, its designs, its projects

| folder | what |
|---|---|
| `models/` | designs, as the editor saves them (`NAME.sc.json`: Model tab, Save; the list there shows these) |
| `robots/` | robots exported from the editor with *Robot to the studio*: `NAME/` (URDF, one mesh a link) and the robotnode config `NAME.yaml` |
| `NAME/` | a project for each imported robot (`project.yaml`) |
| `build/` | recipes that make a design, and checks of it against a reference |
| `reports/` | what the checks wrote |

## Example: the FANUC CRX-10iA

The robot of `examples/robots/fanuc_crx10ia` (FANUC's `fanuc_description`, Apache-2.0: Collada visual meshes, STL collision meshes, a
URDF with masses and limits), rebuilt in SolidCraft and compared with it.

1. `python build/crx10ia_build.py` reads the reference URDF and its collision meshes and writes `build/crx10ia.build.json`, 27 editor
   commands (mm, degrees, kg): `file.new`; a component for each link, a box or cylinder sized to the reference's collision
   bounding box; `joint.create` (revolute, at the reference's position, axis and limits) with `joint.dynamics` (its effort and velocity);
   `component.physical_override` (its mass, centre of mass and inertia).
2. In the editor's frame the commands run with `window.solidcraft.execute(command, params)` for each; *Robot to the studio* (name
   `crx10ia_sc`) exports the URDF and imports it: `robots/crx10ia_sc/`, `robots/crx10ia_sc.yaml`, the project `crx10ia_sc/`. The saved
   design is `models/crx10ia_sc.sc.json`: open it in the Model tab to edit the parts.
3. `python build/compare_crx10ia.py` puts both URDFs through forward kinematics and compares them in the base frame
   (`reports/crx10ia_compare.md`); `build/compare_crx10ia_mujoco.py` does the physics in MuJoCo (gravity torques, body poses).
4. `crx10ia_compare/` puts the reference (left) and the SolidCraft model (right) in one project: pose both in the Teleop tab.

Result (reports/crx10ia_compare.md): positions, axes, limits, efforts and velocities of the six joints and the flange pose at random
poses agree to rounding; mass (38.027 kg), centres and inertias agree; gravity torques in MuJoCo agree at every pose tried. The
shapes are the difference: the SolidCraft parts are primitives, bounding boxes within 0 to 4 mm of the reference's for the arm
links (the shoulder drum is 44 mm narrower so it stays clear of the upper arm; the base is a cylinder), volumes differ both ways, and
the reference's detailed visual meshes (Collada) cannot be rebuilt from boxes. The editor cannot import URDF or Collada: shapes would
have to be modelled, or the reference's STL imported as mesh bodies.

Differences in how the files look: the editor writes every joint's axis as z and turns the link frame (the origin's rpy); its
root `base_link` is empty and the base part hangs on it by a fixed joint; the config's tip is the J6 link (the editor has no
tool frame), where the reference's `ee_link` is 0.16 m on.
