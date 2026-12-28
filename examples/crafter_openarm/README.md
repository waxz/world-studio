# OpenArm 2.0, the left arm, made from its STEP by model-crafter

Enactic's OpenArm 2.0: the left arm and its gripper, 262 of the STEP's 564 parts in 10 links, 7 joints and 2 fingers, 6.13 kg. The
pedestal, the cover and the right arm are in the STEP and left out. MuJoCo, position drives.

- **Same as the maker's robot.** Joints, frames, limits, torques, masses and inertias equal Enactic's own URDF
  (`examples/robots/openarm_v2/openarm_v2_left_gripper.urdf`, the left arm of their `v2.urdf`); the build compares them each time.
- **Masses are given, not weighed.** The STEP's motors are simplified and no part has its material set: weighed as aluminium the links
  come out 22 % too light to 29 % too heavy. Changing a part does not change the mass here.
- **Motors** by the bill of materials: J8009P (joints 1, 2), J4340P (3), J4340 (4), J4310 (5 to 7). They give the rotor inertia; their
  friction is an estimate.
- **The gripper's fingers** are held still: the controller moves the seven joints.

Open it: `worldstudio/run.sh studio examples/crafter_openarm`

Build it again, from this folder, with model-crafter beside this repository (the STEP is not in the repository; `cad.file` in
`project.yaml` says where it is expected):

    python -m model_crafter build STEP --spec cad_robot.json --out ~/model-crafter-out/openarm --studio crafter_openarm

Sources: the shapes from enactic/openarm_hardware 2.0.0, CERN-OHL-S-2.0 (`LICENSE.txt`); the numbers from enactic/openarm_description,
Apache-2.0.
