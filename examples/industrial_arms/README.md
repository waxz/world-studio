# Industrial arms

FANUC CRX-10iA (cobot, offset wrist), FANUC LR Mate 200iD, ABB IRB 1200-5/0.9, KUKA KR 6 R900 sixx, Universal Robots UR5e and Franka FR3 in one world.
Open it with `worldstudio/run.sh project examples/industrial_arms`; each arm has its own task controller (the Teleop and Tasks tabs).

The robots are in the shared library `examples/robots`: each model folder holds the expanded URDF, only the meshes it uses, the license and
SOURCE.md (repository, commit), made with `tools/vendor_model.py`; each arm's robotnode config beside them (`abb_irb1200.yaml`,
`lrmate200id.yaml`, `kr6r900.yaml`, `fr3.yaml`, `crx10ia_teleop.yaml`, `ur5e_teleop.yaml`). The industrial support packages
(ROS-Industrial) carry kinematics and geometry but no inertia: the LR Mate and the KUKA run on `*_sim.urdf` copies whose masses MuJoCo
estimates from the meshes (the controller's model still sees them massless: no gravity feed-forward).

Until 2026-12-25 this was a project of the main studio (`studio/`, retired; its Kinematics tab's "Arm design" and "Compare arms":
docs/design.md, section 3.13); the conversion: examples/README.md.
