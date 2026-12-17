# Model attribution

reBot Arm B601-RS URDF and meshes, as used by this example (joints, masses and inertias unchanged; the meshes thinned to at most 8000
triangles each and their paths made local: tools/build_rebot.py).

| What | Source | Licence |
|---|---|---|
| Arm hardware, B601-DM model | [Seeed-Projects/reBot-DevArm](https://github.com/Seeed-Projects/reBot-DevArm) | CERN-OHL-W-2.0 |
| RS URDF and meshes (`rebot_b601_rs.urdf`, `meshes/`) | [LAN-GER/reBot-B601-RS-for-mujoco_sim](https://github.com/LAN-GER/reBot-B601-RS-for-mujoco_sim) (`Rebot_Arm_description/`, `source.json`) | **none found**: the repository has no licence file |

No licence was found for the RS meshes, so no right to redistribute them is granted by their author. They are included here as a reference
for this example, with the source above, and are not claimed as this project's work. If the author objects or adds a licence that
forbids it, remove `model/` and rebuild it from the source with `tools/build_rebot.py`.
