# reBot B601-DM, made from its STEP by model-crafter

Seeed's reBot arm with its gripper: 326 parts in 10 links, 6 joints and 2 fingers, 4.929 kg. MuJoCo, position drives.

- **Same as the maker's robot.** Joints, frames, limits, torques, masses and inertias equal Seeed's own URDF
  (`examples/rebot_b601_dm/model/rebot_b601_dm.urdf`); the build compares them each time.
- **Masses are live.** A link is what its parts and motors weigh plus a fixed correction, so changing a part or a motor changes the robot.
- **The gripper's fingers** are held still: the controller moves the six joints.

Open it: `worldstudio/run.sh studio examples/crafter_rebot_dm`

Build it again, from this folder, with model-crafter beside this repository (the STEP is not in the repository; `cad.file` in
`project.yaml` says where it is expected):

    python -m model_crafter build STEP --spec cad_robot.json --out ~/model-crafter-out/rebot --studio crafter_rebot_dm

Source: Seeed-Projects/reBot-DevArm, CERN-OHL-W-2.0.
