# The studio link and the collision guard

Status: steps A (the view), B (the guard) and C (the second opinion) done. It follows step 3 of [dryrun_standalone.md](dryrun_standalone.md) and comes before
step 4 (motorlab).

## The idea

dryrun's in-process simulators already run a whole command, fast and repeatable (the PACE spec: 47 140 steps in
8.2 s). They stay. The studio does not need to simulate anything for a dry-run: it **shows** it. And the
simulators' own collision detection is not what decides whether a command is safe: Pinocchio + Coal on the URDF's
shapes does, the same check on a simulated run and on the real robot.

```
                 where the command runs (a backend)          what watches every tick (any backend)
 dryrun run ──┬─ mujoco   (in-process, as now)          ──┬─ the safety monitor            (as now)
              ├─ isaac    (in Isaac's Python, as now)     ├─ the recording                 (as now)
              └─ hardware (Paced + a Driver: tcp, python, ├─ the collision guard: Coal     (new)
                 motorlab in step 4)                      └─ the studio view: fastmq       (new, optional)
```

So "one adapter" is the tick: every backend gives the same state each tick, and the same watchers run on it.

## 1. The studio view: one-way, positions only

The studio already moves a robot element from outside: `control: external` takes joint angles on its `command`
topic (`studio/robot_link.py`, fastmq, JSON) and follows them kinematically. `studio/dryrun/player.py` already plays
an exported run that way. The live view is the same thing from inside the run:

- `dryrun run SPEC --studio anymal` publishes the URDF angles (`q_sim`, or the measured angles on the robot, moved into
  the URDF's frame as `dryrun export` does) of the newest tick to the robot `anymal`'s `command` topic, at most
  once per studio scan (4 ms), with dq = 0. The studio needs no change: the project has the robot element with
  `control: external`.
- It never waits for the studio. No studio, or a slow one, changes nothing in the run.
- A simulated run is about 14× faster than real time. `--studio` alone shows it fast-forward (frames dropped);
  `--live [SPEED]` paces the simulator to the wall clock, so the studio shows it at the robot's speed (a rehearsal).
  On the robot the run is real time anyway, and the studio becomes a live view of the real robot.
- Afterwards: the player replays any run from its export, as now.

Cost: one JSON message per 4 ms on a topic nobody waits on.

## 2. The collision guard: Pinocchio + Coal, beside the simulator

**Why.** A simulator builds its own collision shapes from the URDF: MuJoCo makes a mesh its convex hull, Isaac a
convex decomposition, and both need pairs excluded where shapes overlap at the joints. So a simulator can report a
contact that the URDF's shapes do not have (a hull filling a concave link), or miss one. And on the real robot there
is no simulator at all. Coal uses the URDF's own shapes (meshes as BVHs, not hulls), and the same code runs in every
backend.

**What exists.** The analysis already computes the clearance with Pinocchio + Coal, after the run: along the targets
(the precheck) and along the simulated angles (`checks.py`: an overlap is a `contact` finding, a near pass a
warning). The pairs that touch in the start pose and the pairs on one body or across one joint are left out.

**What is new: the guard runs every tick, online.** Measured on this PC, ANYmal (42 shapes, primitives), 2 000
random poses:

| query | pairs | per pose |
|---|---|---|
| exact distances, all pairs | 702 | 540 µs |
| exact distances, pruned pairs | 192 | 107 µs |
| collision yes/no with a 1 cm margin, pruned pairs | 192 | 43 µs |

Pruned: before a run, a sweep over the joint ranges keeps only the pairs that ever come within a margin of each
other (192 of 702 for ANYmal); the others cannot touch whatever the command does. At 43 µs the guard fits in every
tick: 2 % of a 2.5 ms tick here, and a robot's ARM computer a few times slower still fits.

- **The tick:** the yes/no query on this tick's angles with the guard margin (`safety.collision_margin`, 1 cm). A hit
  trips the monitor, like a joint limit: the robot is damped and the run ends. In a simulator it is a "would stop".
- **The run:** the exact clearance per step as now (after the run, with a stride), for the report's chart and the
  closest pair.
- **The simulator's contacts become a second opinion.** Coal decides. The report compares the two: both see a
  contact: a real one; only the simulator: its shapes differ from the URDF's (named, with the pair), a warning, not
  a finding; only Coal: a finding, and the simulator's dynamics missed a contact. A robot whose hulls cause false
  contacts can turn the simulator's self-collisions off (`physics.self_collisions: false`), so they do not push the
  joints either.

## 3. Unchanged

- dryrun keeps MuJoCo (in-process) and Isaac (in Isaac's Python); `studio dryrun` keeps running them in its workers.
- The actuator model and every parameter stay in the spec; the studio gets nothing but angles.
- Step 4 (motorlab) is still a `Driver`. Whether it talks to motor-driver in-process (pybind) or over fastmq to a
  motor-driver process is decided there: the second keeps the CAN loop in C++ at its own rate and lets the studio
  read the same topic.

## Steps

A. **The view.** Done: `dryrun/view.py`, a watcher the run loop calls every tick (`plan["view"]`), publishing the
   URDF angles to a studio robot (fastmq, robot_link's message); `dryrun run` and `studio dryrun` take
   `--studio ROBOT` and `--live [SPEED]`; fastmq is the extra `dryrun[studio]`, and without it the run goes on
   unseen. Checked: the PACE spec's `real_commands` through `dryrun run` and through `studio dryrun`, with a studio
   MuJoCo worker holding ANYmal as an external robot: every pose the studio showed was one of the run's (1.5e-6 rad),
   it ended on the run's last pose, `--live 4` took 5.5 s for 21 s of motion, and the run's 22 arrays are
   bit-identical with and without the view. Not yet tried on a real robot or with the web app open.
B. **The guard.** Done: `RobotModel.near_pairs` (the sweep, cached) and `Guard` in `analysis/model.py`; the
   monitor's `collision` trip on the robot (dryrun's Session and `studio dryrun --on hardware`; refused without
   Pinocchio unless `safety.collision_margin: null`); the analysis applies it after a simulated run (a serious
   `collision` finding); `control_collision`. Measured on ANYmal: 180 of 702 pairs, 16 us a check, the same answer as
   Coal's exact distances on 2 000 poses. The margin is 3 mm, not the 1 cm planned: ANYmal's PACE commands pass
   6.5 to 8.8 mm close, and 1 cm stopped every one of them. A pair built closer than twice the margin at the start gets
   half its start distance. The PACE spec: 11/11 expectations met, the two real commands pass the guard, and
   `self_collision` and `control_collision` are found. Checked on the emulator with a test arm folded into its base.
C. **The second opinion.** Done: `checks.contact_pairs` (both, simulator, urdf; `checks.contact_agree`, 5 mm), the
   report's table "Self-contacts: the simulator against the URDF's shapes", `contact_pairs` in `analysis.json`;
   `physics.self_collisions: false` now turns off every pair of the robot's own bodies in MuJoCo. ANYmal (PACE
   spec): the three commands that touch are all "both", 11/11 expectations met. UR5e (meshes): no contacts, 5/5
   met, the guard watches 15 pairs. Meshes made the exact clearance after a run slow (5.3 ms a pose, the analysis
   2 min 35 s): it now measures only the pairs a yes/no query finds within `checks.clearance_range` (5 cm), and the
   pair sweep uses the yes/no query too: 34 s, the same `analysis.json`. Isaac's contacts go through the same
   table; not run here for step C.

## The dryrun link (after step C)

A config file shared by an inner controller (`studio:dryrun_link.py`: per robot a topic, the joint names, the robot
moved, the run's state shown and logged) and an external one (`studio:dryrun`: the runs, Start and Stop, in a simulator
or on the robot). See docs/dryrun.md, "The dryrun link". The studio gained, for any controller entry, `config` and
`autostart`, and for an inner controller, `io.robot(id).follow(q, status)` and `.link(name, connected)`.

## Open points

- **Pruning by sampling** can miss a pair that only comes close in a corner of the joint ranges. The sweep uses a
  larger margin than the guard (5 cm against 1 cm) and many poses; a pair the run itself brings close is checked
  after the run anyway (the exact clearance covers all pairs).
- **Meshes.** Measured on the UR5e: the guard's yes/no query 0.05 ms a pose, an exact distance on every pair 5.3 ms.
  The guard fits in every tick; the exact clearance is now limited to the pairs within 5 cm.
- **The base.** A fixed base, as now. A standing robot also needs robot-ground contacts, which the guard does not
  check.
