# PACE's ANYmal D in-air experiment as a dry-run project

This folder reproduces the recording in PACE's dataset (`1_in_air/anymal`: ANYmal D hung in the air, 12 joints,
16.7 s at 400 Hz). The project reads no recording. Every input is written in it:

| file | what |
|---|---|
| `spec.yaml` | the dry-run spec: robot, actuator, initial state, the command, finish and safety |
| `pace_authors.json` | the PACE authors' actuator fit per joint (armature, damping, friction, encoder bias, delay), converted from the dataset's `fitting.npy` |
| `verify.py` | checks a dry-run against PACE's own data (`data.npy` in the dataset) |

The URDF is ANYbotics' `anymal.urdf` in `examples/robots/anymal_d`.

## How each part is defined

- **Robot.** The base is fixed 1 m up, with no ground: the robot hangs in the air. The 12 joints are listed in
  PACE's order, and `dt` is 2.5 ms.
- **Actuator.** PACE's PaceDCMotor:
  - a PD on the encoder angle, with kp 85 and kd 0.6;
  - the DC motor's torque-speed line (140 N·m stall, 8.5 rad/s no-load), capped at 89 N·m;
  - a 3-tick torque delay;
  - per-joint armature, damping, friction and encoder bias from the authors' fit.
- **Initial state.** The 12 angles the robot hung at when the recording began, written as numbers. The simulation
  starts there at rest and is held 1 s against gravity, until still. The command's first target is a few degrees
  away (HAA 6–7°), so the command starts with a step, as on the robot.
- **Control.** One closed-form `wave`: centre + sign · amplitude · w(t) per joint, where w is:
  - a ramp to the crest in 2.27 s;
  - waves rising from 0.46 to 2 Hz by 12.2 s;
  - 2 Hz to the end.
  
  `studio curve fit` found this shape in the recording's targets once. The spec holds only the curve.
- **Collection.** Every tick is recorded: the command sent (q\*, dq\*, τ_ff, kp, kd) and the state (q, dq, τ, …).
  `pace_in_air.npz` holds the command alone: 6680 samples from t = 0, where sample k is the state before command k,
  as PACE records it. `pace_in_air.log.npz` holds the whole run: the hold before, the command, the stop after.
- **After the command.** PACE's command ends at 2 Hz, the knees at 6 rad/s. The stop brings the joints to rest:
  - 0.14 s, no jump in speed;
  - 0.41 rad on from the last target, inside the command's own swing;
  - the same peak torque and tracking error as during the command.
  
  Then it holds them 0.5 s.

## Run and verify

```bash
OMNI_KIT_ACCEPT_EULA=YES studio dryrun examples/dryrun/pace_anymal_in_air/spec.yaml -o out/pace --gif
python examples/dryrun/pace_anymal_in_air/verify.py out/pace --official path/to/pace.zip
```

`--gif` also draws the run as `out/pace/pace_in_air.gif` (below; MuJoCo draws it offscreen, whichever simulator ran
it).

![The dry-run in MuJoCo: the hold, PACE's command, the stop](pace_in_air.gif)

The spec runs in Isaac Sim (PhysX), as PACE's own simulation did. `--simulator mujoco` runs it in MuJoCo, without
Isaac.

`pace.zip` is the PACE dataset (ETH Zurich, CC BY 4.0, doi.org/10.3929/ethz-c-000783505). `verify.py` reads
`pace_data/1_in_air/anymal/data.npy` from it, or the extracted `data.npy`. That file holds the robot's targets,
angles, speeds and torques (`real`), and PACE's simulations of the same run:
- `sim_method`, their fitted model ("Ours (sim)" in the paper);
- `sim_nothing`, no actuator model;
- `sim_act_net`, an actuator network.

The dry-run passes in both simulators (Isaac Sim 10.9 s, MuJoCo 7.7 s), with the torque finding it expects (below).
`verify.py` then gives, Isaac Sim / MuJoCo:

| check | result | limit |
|---|---|---|
| 1. command: the targets against those sent to the robot | 0.212° RMS (mean of the joints; worst LF_KFE 0.29°, largest error 2.39° in the last 80 ms) | 0.5° |
| 2. start: the angles at t = 0 against the robot's | 0.015° / 0.000° | 0.1° |
| 3. model: the angles against the robot's | 1.080° / 1.087° RMS; PACE's no-model simulation is 11.4° | 0.25 × 11.4° |
| 4. torque limit: the hips' peak where they meet the torque-speed line, from 12.28 s | 43.1 / 43.2 N·m (both simulators); PACE's simulation 41.3 / 41.4 | ±10 % |

It also reports how close the model gets:

| RMS over the 6680 samples, mean of the 12 joints | dry-run, Isaac Sim | dry-run, MuJoCo | PACE's simulation |
|---|---|---|---|
| angle against the robot | 1.080° (worst LH_HFE 1.86°) | 1.087° (worst LH_HFE 1.86°) | 0.831° |
| angle against PACE's simulation | 0.644° (worst LH_HFE 1.47°) | 0.656° (worst LH_HFE 1.47°) | |
| speed against the robot | 0.267 rad/s | 0.265 rad/s | |
| torque against the robot's measured torque | 11.8 N·m | 11.8 N·m | 12.4 N·m |
| torque against PACE's simulated torque | 1.3 N·m | 1.3 N·m | |

`verify.html` (19 MB: every sample of every joint) draws, per joint, the angle and the torque: the target sent, the dry-run's target, the robot, PACE's
simulation and the dry-run.

![LH_HFE and LF_HAA from 11 to 14 s: the target sent, the robot, PACE's simulation and the dry-run in Isaac Sim and
MuJoCo](verify_zoom.png)

The window PACE's own plotting script zooms into (11–14 s). The dry-run in Isaac Sim and in MuJoCo lie on top of each
other, in phase with the robot. At 2 Hz the dry-run's LH_HFE swings 2–3° wider than the robot and PACE's simulation
at both crests and troughs: that is most of the gap below.

## What the numbers say

- **The command and the start are reproduced.** The closed-form curve is within 0.21° RMS of the recorded targets.
  Replaying the recorded targets themselves through the same model (MuJoCo) moves the result by only 0.02–0.04°:
  0.620° from PACE's simulation and 1.071° from the robot, against 0.656° and 1.087°. PACE's simulation also starts at the
  robot's angles, at rest, as this spec does.
- **The dry-run is 0.25° further from the robot than PACE's published simulation (1.08° against 0.83°).** This gap
  is in the model, not in the command, the start or the simulator:
  - Isaac Sim, which PACE used, and MuJoCo give the same result within 0.01°.
  - A torque delay of 2 ticks instead of the fit's 3 brings it to 1.03° in MuJoCo (0.57° from PACE's simulation);
    0, 1 or 4 are worse. No delay closes it.
  - The difference is amplitude, not phase. At 2 Hz the dry-run's hips swing wider: with the authors' parameters,
    this model damps the HFE joints less than PACE's simulation did.
  - Run with the same authors' fit, robot_world's Isaac Lab dry-run (`pace_safety`) and this one agree within 0.02°.
    So PACE's `sim_method` was likely made with something else: another robot asset, or parameters other than
    `fitting.npy`'s best.
- **The torque limit is the same as in PACE's simulation, not the measured one.** From 12.3 s, at 2 Hz, the hips
  reach the DC motor's torque-speed line. The dry-run's check finds this (`expect: [torque]`), and PACE's simulation
  peaks there too. The robot's measured torque peaks at 28 N·m. It is a different quantity: both simulations are
  about 12 N·m RMS from it over the whole run.
