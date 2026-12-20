# Why an explicit PD drive shook, and what decides it

*Found on the PAROL6 PD and MIT projects (`examples/parol6_pd`, `examples/parol6_mit`), 2026-12-20. Numbers are from the MuJoCo
runner at the PAROL6 home pose; the scripts were throw-away sweeps, the conclusions are reproducible with `hold` and the actuator file.*

## What was seen

Holding still, with no task but `hold`, the joints of both projects shook: joint speeds of 0.3 to 4 rad/s, torque swinging by up to
3.7 N m about a 2.8 N m gravity load. The reBot examples, driven the same way, were rock steady.

## Which drive computes what

| kind | who computes the PD torque | stability |
|---|---|---|
| `implicit` | the simulator's own solver (MuJoCo position actuator, PhysX drive) | unconditionally stable: the damping is inside the integration |
| `pd_dc_motor`, `mit` | robotnode, once per step: `tau = kp (q* - q) + kd (dq* - dq) + tau_ff`, clipped, delayed, then applied as a joint torque | a discrete feedback loop: stable only while the gains are small enough for the inertia it pushes, the step and the delay |

The PAROL6 gains (`kp 60..10`, `kd 4..0.5`) were chosen for the `implicit` drive of `examples/parol6`. Moving the same gains to an
explicit drive changed the loop from "always stable" to "stable under a condition", and nobody had checked the condition.

## The condition

For one joint of inertia `J` (the link's own, `M_ii` of the mass matrix, plus the drive's `armature`), step `dt`, and the torque
applied `d` steps late (`delay_steps`, a bus latency, a current loop), the velocity feedback alone is a discrete loop

    v[k+1] = v[k] (1 - kd dt / J)          with d = 0:  stable for  kd dt / J < 2
                                           with a delay of one step: stable for  kd dt / J < about 1, in practice 0.3 to 0.4
                                           once the joints couple through the arm

and the position term adds `kp dt^2 / J`, which only matters when it approaches 1.

So **one number** decides it per joint: `r = kd dt / (J_link + armature)`. A big `kd`, a big `dt`, a small `J`, a delay: each pushes
`r` up. Gain and armature are not two causes: they are the two sides of one ratio.

## The measurements

PAROL6 PD project, hold, dt 2 ms, delay 1 step. "shakes" = joint speed above 0.05 rad/s after settling.

| run | worst `kd dt / J_eff` | result |
|---|---|---|
| as built: real rotor armature (1e-4 .. 2e-3), gains as designed | 2.5 (wrists), 0.41 (elbow) | shakes: 0.07 .. 4.0 rad/s |
| armature x3 | 1.2 | shakes (wrist 3.1 rad/s) |
| armature x10, x30, x100 | 0.3 and below | still |
| armature x30, **kd x3** | above 1 | shakes again (0.9 rad/s) |
| armature x30, kd x10, x30 | far above 1 | shakes (1.1 rad/s) |
| armature x30, **kp x10** | `kp dt^2 / J` = 0.44 | still |
| armature x30, kp x30 | `kp dt^2 / J` = 1.3 | shakes (4 rad/s) |
| real armature, **all gains x0.3, x0.1, x0.03, x0.01** | | still |
| real armature, **dt 1, 0.5, 0.25 ms** | | still |
| armature x3, **delay 0** | | still |
| armature x3, delay 1 | | shakes |
| armature x3, delay 2 | | shakes (5.4 rad/s) |
| real armature, wrist gains cut to `kd = 0.28, 0.24, 0.14` only | wrist 0.4, elbow 0.41 | shakes: **the elbow** now (0.68 rad/s), the loop couples the joints |
| same, wrist gains cut again by 3 | | still |

The link inertias at the home pose (kg m^2): base 0.085, shoulder 0.148, elbow 0.037, wrist 1 0.0013, wrist 2 0.0011, wrist 3 0.00011.
The three wrist joints have almost no inertia of their own, and the real reflected rotor inertia (1e-4 .. 6e-4) is of the same size.
With the real armature, `kd dt / J_eff` was 0.1 to 0.4 for the three big joints and 1.5 to 2.5 for the wrists.

## The verdict

**Neither alone; the gains were wrong for the inertia, under a delay.** In order of weight:

1. **The one-step delay** (`delay_steps: 1`, the DC motor's torque lag; the MIT drive adds a bus delay and a current loop) cuts the
   stable limit of `r` from about 2 to 0.3 .. 0.4. With the delay removed even a 3x armature is stable.
2. **`kd`**, which enters `r` linearly (x3 broke a stable setup). `kp` is a distant second: it took x30 to break it.
3. **The inertia of the wrist**: three small links (0.1 .. 1.3 g m^2) carrying `kd` 0.5 .. 1.5, designed for a solver that cannot
   go unstable. The big joints were never the problem.
4. **`dt`** (a smaller step is the cheap cure when the run can afford it: 2 ms to 0.5 ms made the real armature stable).

Raising the armature was a valid cure (it lowers `r`) but it treats the symptom: the wrists were 8x to 45x heavier than they are,
the loop's natural frequency of wrist 1 fell from 147 to 52 rad/s, and any other effect of rotor inertia (acceleration limits,
back-driving) became wrong in the same proportion.

## What the examples do now

`parol6_pd` and `parol6_mit` first used a stand-in armature (`[0.02, 0.06, 0.04, 0.01, 0.01, 0.005]`, `r` at most 0.27): stable, but
the wrists became 8x to 45x heavier than they are. They now keep **the real rotor armature** (`2.3e-4 .. 2.3e-3`) and take the
**gains from the inertia** (option 1 below): `kd <= 0.2 J_eff / dt` with `J_eff` the lightest link inertia of the joint over the
workspace plus the armature, and `kp <= kd^2 / (4 J_eff)` (critical damping), never above the old gains:

| joint | kp (was) | kd (was) | `kd dt / J_eff` (was) |
|---|---|---|---|
| base | 50.7 (60) | 2.03 (4) | 0.2 |
| shoulder | 120.8 (200) | 4.83 (12) | 0.2 |
| elbow | 86.7 (120) | 3.47 (8) | 0.2 |
| wrist 1 | 2.26 (30) | 0.091 (1.5) | 0.2 |
| wrist 2 | 2.89 (30) | 0.115 (1.5) | 0.2 |
| wrist 3 | 1.7 (10) | 0.068 (0.5) | 0.2 |

Hold: joint speed and torque noise zero; a move to a bent pose settles with no residual motion (peak 0.6 of rated at the
shoulder); the selftest reaches the target within 0.006 mm (PD) and 0.04 mm (MIT) because the controller's feed-forward torque does the
work, not the gains. The wrist gains are low because the wrist links weigh 0.1 to 1.3 g m^2: the stiffness of such a joint is
a design choice the inertia limits (a heavier tool raises it). The controller's own `kp`/`kd` were removed from the two robot
configs: they would override the actuator's, and the gains now live in one place, `parol6_*_actuator.yaml`.

## Doing it in the web UI

Control tab, **Model card, Actuator**: the table's `kp`, `kd` and `armature` are inputs (when the actuator is a file of its own),
with the links' lightest inertia and the live **`kd dt / J`** next to them (green below the limit, amber above, red above 1.5x). The
torque delay is an input too. **Suggest from inertia** fills in the gains the inertia allows (as the table above), **Save** writes
kp, kd, armature and delay_steps into the actuator file (other keys and comments stay), **Save and restart runner** also restarts
the robot's runner node, which reads the file when it starts. If the robot's config sets `controller.kp/kd` the card says so: they
override the actuator's.

## The other cures, for a different compromise

1. **Gains from the inertia** (what the examples do now).
2. **A smaller `dt`** for the explicit PD (0.5 ms), if the simulation speed allows.
3. **`delay_steps: 0`** if the torque lag is not what the study is about (it is a model of the stepper driver; a placeholder).
4. The armature as a stand-in (what the examples did first).

## How to check a drive yourself

* **The Actuator card** (Model card in the Control tab) warns "stability: kd x dt / armature is above 1" for an explicit drive. It
  uses the armature alone (the link inertia is not known to the card), so it is a floor: a joint can shake below it, as the elbow did
  at 0.41 with a delay.
* **A hold test**: start the project, press Hold, watch the Load check's speed and torque columns; or in code, run
  `ControllerNode` with `start_task("hold")` and look at the joint speeds (see `test_the_parol6_pd_and_mit_drives_hold_still`).
* **Rule of thumb** with a one-step delay: `kd dt / (J_link + armature) < 0.3` per joint, from the mass matrix's diagonal at the
  pose where the arm is lightest in that joint (usually folded in); `kp dt^2 / J < 0.1`.

## The gains a control mode sends are held to the same limit

The actuator file's gains are not the only ones the explicit drive gets. The Control tab's modes send their own with every command:
Joint MIT (your kp, kd), Cartesian impedance and Force (a joint damping of 1 N m s/rad and a tool damping of 40 N s/m, 0.3 N m s/rad
on the rotations, whose joint-space sum is `J^T D J`), and your own control laws. Defaults made for a UR5e were 10 to 20 times what the PAROL6's
wrist links bear: with the actuator file fixed the joints still shook (up to 4 rad/s) as soon as Impedance or Force was selected.

For an explicit drive (`pd_dc_motor`, `mit`) the teleop controller now holds every compliance command to the bound at the measured pose:

* `kd_max = r (M_ii(q) + armature) / dt`, with `r` 0.5 with no torque delay, 0.2 with one to three steps (delay_steps + cmd_delay_steps +
  current_tau / dt), 0.1 above; `kp_max = 0.1 (M_ii + armature) / dt^2`. Joint mode and your laws: kd, kp cut to those.
* Cartesian impedance and force: the joint damping is cut to half of `kd_max`; the tool's damping is scaled so that `sum_i D_i J_ij^2`
  is at most the other half on every joint.
* The task's message says what was cut ("gains limited for stability: ...") and the result carries `limited`. An implicit drive is not
  bounded (the solver does its PD).

Joint mode and the other modes also start from the actuator file's kp and kd when the config has no `controller.kp` / `kd`, so the gains
live in one place. The same PAROL6 MIT arm, impedance mode: joint speed 3.5 .. 4.1 rad/s before, below 0.003 rad/s now.
