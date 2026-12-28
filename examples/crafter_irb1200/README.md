# ABB IRB 1200-5/0.9 Gen2, made from its STEP by model-crafter

A STEP with no sub-assemblies, one body a link: 7 links, 6 joints, 44 kg. MuJoCo, position drives. ABB publishes no URDF for it, so there
is nothing to compare the whole robot with.

| Value | From |
|---|---|
| Joint axes and places | The bores between the links in the STEP, rounded to the millimetre (they are within 0.1 mm). The wrist then reaches 910.7 mm, the figure in ABB's drawing |
| Joint limits, speeds, 44 kg | ABB's datasheet 9AKK108471A3483 |
| **Each link's mass: estimated** | The 44 kg shared by volume. The STEP is only the outer shape, so centres of mass and inertias are estimates too |
| **Joint torques: estimated** | ABB gives none. The values of `examples/robots/abb_irb1200.yaml` (the first generation): about three times gravity's |

Good for reach, layout and motion. **Do not size a motor or judge a load with it.**

Open it: `worldstudio/run.sh studio examples/crafter_irb1200`

**The meshes are not in git** (`.gitignore`): they come from ABB's STEP, which has no open licence. After a fresh clone, download the STEP
from ABB (document 9AKK108471A3961) and build, from this folder, with model-crafter beside this repository:

    python -m model_crafter build STEP --spec cad_robot.json --out ~/model-crafter-out/irb1200 --studio crafter_irb1200
