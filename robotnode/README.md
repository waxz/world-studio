# robotnode

A robot as nodes on fastmq (`docs/architecture.md`, step 2). Three parts, one config file:

| part | what | needs |
|---|---|---|
| `link` | the data link on linkmsg: the robot side writes `JointState` and reads `JointCommand`; the controller side reads `JointState`, writes `JointCommand` and `RunStatus`. Joint names mapped (`link.joints`). fastmq, or an in-process `Bus` | numpy, linkmsg, fastmq |
| `control` | Pinocchio kinematics and inverse kinematics, a quintic joint planner and a straight tool-line planner, the `reach` controller (the tool to each point, held, `cycles` times) | pinocchio |
| `runner` | what plays the robot: MuJoCo now (each joint a servo: kp, kd, feed-forward, clamped to the URDF's effort), the hardware later. Applies the newest command, steps, publishes the state; holds where it is before the first command and when commands stop for `command_timeout` s | mujoco, dryrun |

## Run the UR5e between two points

```bash
# one process, MuJoCo + Pinocchio, as fast as it goes (a check): exit 0 when every point is within --tol (2 mm)
python -m robotnode local examples/ur5e_reach.yaml

# two processes over fastmq, in real time
python -m robotnode sim examples/ur5e_reach.yaml        # the runner (MuJoCo)
python -m robotnode control examples/ur5e_reach.yaml    # the controller (Pinocchio), exits when done
```

On w1: `sim` runs in `~/.venv-mujoco4`, `control` in `~/.venv-studio`; `local` and the tests need both MuJoCo and
Pinocchio. Inside this repository `linkmsg/src` and `dryrun/src` are put on the path when not installed. Topics are
`{STUDIO_LINK_NS}_{name}` (default `studio_ur5e_state`, ...), so the studio can show the arm.

## Notes

- A fixed base's links are welded to the world, and MuJoCo does not filter contacts between a link and a parent
  welded to the world; the runner excludes every link-parent pair (the UR5e's shoulder sits 0.5 mm into
  `base_link_inertia`).
- A fastmq subscriber that attaches can be handed one old message; the controller skips states written more than
  0.1 s ago.
- The robot's time (the state's `t`) drives the controller, so a simulator faster or slower than real time is followed.

## Tests

```bash
python -m pytest -q robotnode/tests
```
