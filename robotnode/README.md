# robotnode

A robot as nodes on fastmq (`docs/architecture.md`, step 2). Three parts, one config file:

| part | what | needs |
|---|---|---|
| `link` | the data link on linkmsg: the robot side writes `JointState` and reads `JointCommand`; the controller side reads `JointState`, writes `JointCommand` and `RunStatus`. Joint names mapped (`link.joints`). fastmq, or an in-process `Bus` | numpy, linkmsg, fastmq |
| `control` | Pinocchio kinematics and inverse kinematics, a quintic joint planner and a straight tool-line planner, the `reach` controller (the tool to each point, held, `cycles` times) | pinocchio |
| `runner` | what plays the robot: MuJoCo now (Isaac and the hardware later), its joints driven by the configured actuator. Applies the newest command, steps, publishes the state; holds where it is before the first command and when commands stop for `command_timeout` s; the Coal collision check | mujoco, dryrun (pydantic); pinocchio for the Coal check |

## Run the UR5e between two points

```bash
# one process, MuJoCo + Pinocchio, as fast as it goes (a check): exit 0 when every point is within --tol (2 mm)
python -m robotnode local examples/ur5e_reach.yaml

# two processes over fastmq, in real time
python -m robotnode sim examples/ur5e_reach.yaml        # the runner (MuJoCo)
python -m robotnode control examples/ur5e_reach.yaml    # the controller (Pinocchio), exits when done
```

On w1: `control` runs in `~/.venv-studio`; `sim` in `~/.venv-mujoco4` with `collision.check: none` (it has no
Pinocchio), or in a venv with MuJoCo, Pinocchio and fastmq for the Coal check; `local` and the tests need MuJoCo and
Pinocchio. Inside this repository `linkmsg/src` and `dryrun/src` are put on the path when not installed. Topics are
`{STUDIO_LINK_NS}_{name}` (default `studio_ur5e_state`, ...), so the studio can show the arm.

## The actuator: `runner.actuator`

A file (`examples/ur5e_actuator.yaml`) or the same keys inline: dryrun's `ActuatorSpec`, Isaac Lab's models, so one
file serves every simulator runner (MuJoCo now, Isaac later) and PACE's identified models load as they are
(`from_file`).

| key | |
|---|---|
| `kind` | `implicit` (default): the simulator's joint drive, the PD inside the solver (MuJoCo: a position actuator, force range +-effort; Isaac: the PhysX drive). `pd_dc_motor`: explicit, dryrun's `DCMotorPD` every step: PD on the encoder's angle, the DC motor's torque-speed line, the effort limit, a torque delay |
| `kp`, `kd` | the gains when a command has none (and the hold before the first); a command's own gains win |
| `effort_limit`, `velocity_limit` | none: the URDF's |
| `saturation`, `delay_steps` | `pd_dc_motor`: the stall torque of the torque-speed line (none: a flat effort limit), the delay |
| `armature`, `damping`, `friction` | the joint's own: reflected rotor inertia, viscous, Coulomb |
| `encoder_bias`, `bias_convention` | the angle published is the encoder's (PACE's conventions) |
| `from_file` | a PACE model (pace_repro / pace_safety JSON): fills the joint parameters and the gains |

Per joint: a number, a list in joint order, or `{joint name or pattern: value, "*": default}`.

An explicit PD needs the drives' armature: its damping is stable only while kd dt / I < 2. The UR5e's wrist 3 alone
has I = 0.0003 kg m^2 (kd dt / I = 39 at 2 ms): the torque chatters between +-28 N m and the tool sits 4 to 9 mm off;
with armature 0.05 it reaches within 0.004 mm. The runner warns when a joint is over 1.

## Collisions: `runner.collision`

| key | |
|---|---|
| `simulator` | false (default): no pair of the robot's own bodies collides in the simulator. MuJoCo collides a mesh's convex hull, so concave links touch where the real ones do not. true: every pair but a link and its parent and pairs touching at the start pose |
| `check` | `coal`: Pinocchio + Coal (dryrun's `Guard`) on the URDF's own shapes, meshes as they are, at every published state; the pairs that can come within 5 cm (a sweep, cached). The same for any runner, the hardware too. `none` (default) |
| `margin` | m: closer is a hit (a pair already closer at the start gets half its start distance) |
| `on_hit` | `log`, or `hold`: the robot held where it is, commands ignored from then on |

On 3 000 random UR5e poses with MuJoCo's self-contacts on, 2 464 contacts: 2 447 where Coal finds the meshes overlap
too, 11 within 5 mm, and 6 false (upper arm and wrist 3, the meshes up to 16.5 mm apart).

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
