# worldstudio

A light studio for robotnode's robots (`docs/architecture.md`). It reads a runner's config (the robot's URDF, its
link, its runner, its `world:`), verifies the model without a simulator, shows the robot and its world in the browser
(viser), and follows the robot on the data link (linkmsg on fastmq).

```bash
python -m worldstudio verify ../robotnode/examples/ur5e_reach.yaml      # the report in the terminal; exit 1 on an error
python -m worldstudio ../robotnode/examples/ur5e_reach.yaml             # the page: http://127.0.0.1:8092
python -m worldstudio CONFIG --port 8092 --host 127.0.0.1 --verify --no-link
```

Port 8092 by default; 8090 is the main studio's.

## verify

`verify(cfg)` returns a `Report` (`text()`, `markdown()`, `errors`, `warnings`), from Pinocchio and Coal on the URDF
(dryrun's `RobotModel`):

| check | |
|---|---|
| files | the URDF parses, its meshes are found |
| mass | the **compiled** model's total mass (always printed), against the URDF's `<mass>` values |
| inertia | positive eigenvalues, the triangle inequality |
| joints, tip | the config's joints are the URDF's moving joints; the tip frame exists |
| limits, initial | range, effort and velocity on every joint (full-turn ranges listed: real stops or placeholders?); the initial pose within them |
| actuator | the runner's actuator config reads (dryrun's `ActuatorSpec`) |
| gravity | the torque to hold the initial pose against the effort limits; the sag on the actuator's kp alone |
| self | the robot's own shapes at the initial pose (dryrun's collision filter) |
| world | the robot against the world's objects and the ground at the initial pose |
| plan | the `reach` plan sampled: every point by IK, and the self and world distances along it |

On `ur5e_reach.yaml`: 0 errors, 0 warnings, 21.70 kg, the closest the arm comes to the world along the plan is 68 mm
(upper_arm_link to the table).

## The page

- the robot (ViserUrdf) at `robot.base_pos`, the ground, the world's objects, the controller's points, the planned
  tool path, the tool frame;
- **Link**: the state topic's rate and time, and the run's status (`RunStatus`: state, phase, command);
- **Pose**: *Follow the link* (the runner's measured state) or *Sliders*. **Drive the robot** sends the sliders as
  `JointCommand`s, moving from the measured pose at `controller.max_speed`. fastmq allows one writer a topic, so
  this is refused while a controller runs;
- **Clearance**: the closest self pair and the closest link to the world at the pose shown, a few times a second;
- **Verify**: the report; **Show**: visual or collision meshes, world, points, plan, tool frame.

Following `state` beside the controller needs fastmq's **broadcast** mode (fastmq's `multi-consumer` branch), where
every reader gets every frame. On a queue topic a second reader would take frames from the controller. The studio
then reads the first `link.state_copies` topic if the config has one, and otherwise says why it is not following.

## Environments (w1)

The page runs in `~/.venv-studio` (viser, pinocchio, coal). The runner needs MuJoCo. For the new fastmq:
`PYTHONPATH=~/dev/fastmq-multi/build/python`. Inside this repository `linkmsg/`, `dryrun/` and `robotnode/` are put
on the path when they are not installed.

```bash
PYTHONPATH=~/dev/fastmq-multi/build/python ~/.venv-studio/bin/python -m pytest -q worldstudio/tests
```
