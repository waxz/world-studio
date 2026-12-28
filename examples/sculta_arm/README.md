# Sculta arm in Steel

A 4-joint aluminium arm, from CAD to simulation with the studio's own tools:

1. **CAD, in Sculta** (`cad/arm.sculta`; Sculta 0.5.0, a pure-Rust B-rep modeller, GPL-3, used as an outside program): five
   named solids. The base, the turret with the shoulder fork, the upper arm (a hub at each end), the forearm with the elbow fork and
   the wrist fork, the wrist with its flange. Its contracts check the assembly: every part clear of the next at rest (1.0 to
   5.0 mm) and the shoulder (60°) and wrist (90°) swings clear of their forks (2.5 and 3.0 mm at the closest).

       ~/.local/opt/sculta/sculta eval --scene --strict --out cad/arm.step --render cad/arm.png cad/arm.sculta

2. **STEP** (`cad/arm.step`, AP214): the five solids by name, 88 faces on exact planes and cylinders, in mm.
3. **Meshes and the URDF**, by the studio's converter (`cad/spec.json`: which part is which link, the joints' axes and places):

       python -m worldstudio.step_parts scan cad/arm.step cad/parts
       python -m worldstudio.step_parts mesh cad/arm.step cad/parts --ids 0,1,2,3,4
       python -m worldstudio.urdf_builder cad/spec.json cad/parts model --collision decompose

4. **Steel**: `sculta_arm.yaml` runs it in Steel (`runner.kind: steel`, robotnode/runner/steel.py); the studio's nodes' list switches
   the runner between MuJoCo, Isaac and Steel (the project's `nodes:` keeps the choice).

       worldstudio/run.sh project examples/sculta_arm

| Joint | Axis | Where (mm, at rest) | Range |
|---|---|---|---|
| j1 base → turret | z | (0, 0, 79) | ±170° |
| j2 turret → upper arm (shoulder fork) | y | (0, 0, 150) | ±60° |
| j3 upper arm → forearm (elbow fork) | y | (0, 0, 450) | −120° to +90° (the forearm meets the upper arm at +22°: Sculta's swing check) |
| j4 forearm → wrist (wrist fork) | y | (280, 0, 450) | ±90° |

## What was checked (2026-12-25, w1, RTX 3070)

| Check | Result |
|---|---|
| Volumes through STEP and back | the meshes within 0.73 % of the STEP's exact volumes (−0.73 % to +0.01 % a part); closed solids, the right boxes |
| Mass | 9.685 kg in the URDF and in Steel (aluminium 6061-T6, 2700 kg/m³); 9.711 kg from the STEP's exact volumes |
| Collision shapes | V-HACD at 2 000 000 voxels: 16 to 32 convex pieces a link, covering 1.02 to 1.03 times its volume, none into the 3 mm gap beside the wrist hub (one convex hull a part: the turret's 2.48 times, the forks filled) |
| Hold under gravity, Steel against MuJoCo | the same: sag 0.758°, 0.814°, 0.132° (j2 to j4), drive torques −7.93, −4.26, −0.07 N m |
| Speed in Steel | 4 ms steps (one Steel step each, as a CUDA graph) at 1.3 times real time; a 2 ms step takes about 2.4 ms of the card |
| Runner, controller and a task | a home task to (0.6, −0.3, 0.5, −0.4) rad done over the link |

Not checked: where Steel stops the elbow (Sculta's geometry: the forearm meets the upper arm at +22°; a Steel run with every
parent-child pair colliding was too slow to finish with 128 collision pieces), whether the studio's own Coal check stops it there,
the page in a browser, Isaac, a real arm.
