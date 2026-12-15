# From motor datasheet to verified payload: the joint torque workflow

Seven steps, one command, one input file. Run it, then verify the inputs it marks as assumed.

```
python tools/payload_workflow.py                 # inputs: examples/parol6/payload_workflow.yaml, the arm's weight from the URDF
python tools/payload_workflow.py --arm report    # the arm torque as an earlier report estimated it (to check that report's arithmetic)
```

(Needs the WSL venv: pinocchio and scipy for the URDF part. The same torques feed the studio: `examples/parol6/parol6_actuator.yaml`,
the Control tab's *Load check* and *Drives* cards; this workflow adds the friction, the holding regime and a payload answer.)

## How to read a number: four statuses

Every input in `payload_workflow.yaml` is one of:

| status | meaning | what to do |
|---|---|---|
| datasheet | printed by the maker for this part | quote the page |
| firmware | read from the controller source or its config | quote file and line; re-read after every firmware update |
| measured | you measured it on this arm | keep the log |
| assumed | a catalogue value or a guess | **the result is provisional until measured** |

The earlier report tagged its inputs `[VERIFIED]` when they came from documentation, and then called its result "verified" because it
matched the manual's 0.5 kg. That match proves little: the link masses and centres of gravity it used were guesses (its own
`[TO VERIFY]`), and with the URDF's masses the same chain gives **0.27 kg**, not 0.43 (see the end). A result is verified only when
the weights on the arm hold (step 7 below), not when it agrees with a rating.

## The mechanism, step by step

### 1. Motor torque: what current makes

A stepper (or a servo) makes torque from current in the windings: τ = K_t · I, with K_t in N·m/A. A stepper's datasheet gives the
*holding torque at the rated current* instead of K_t, so K_t ≈ τ_rated / I_rated; this is linear only while the iron is not saturated
(k_sat = 1 at or below the rated current; above it the torque grows more slowly).

Three things set the current, and the smallest wins:

* **the thermal limit**: the winding heats as I²·R. The rated torque is the one at which the motor, in still air at a reference
  temperature, reaches its allowed temperature. A motor inside a PETG housing that softens at ~80 °C is derated (k_thermal < 1).
* **the driver's setting**: the firmware's maximum current. For a stepper driver check whether it means RMS or peak: peak = RMS × 1.41,
  and a datasheet rated current is RMS-like (per phase).
* **the standstill reduction**: steppers hold a load at a lower current (`hold`: 0.5 to 0.9) to stay cool. Holding torque scales with it,
  so a pose the arm cannot reach moving may still be held, and the other way round: the holding torque is the smaller number.

*Not in the seven steps, and it matters for a stepper*: the torque falls with speed. The winding's inductance and the motor's
back-EMF cut the current that can be driven at high step rates, so the datasheet's holding torque is the most the motor ever gives, at
standstill; at the speeds of a quick move it can fall to half. The numbers here are therefore the *slow-move and holding* torque. A
stepper has no feedback: when the load passes the pull-out torque the rotor skips steps and the arm silently loses its position (a
servo, by contrast, errors and faults). So the margin for acceleration (`k_dyn`) is not a luxury here.

### 2. The reduction: torque up, speed down, friction takes its share

A gear stage with ratio i (motor turns per output turn) turns the speed ω into ω/i and, with no loss, the torque τ into τ·i. Losses
take a share:

* **efficiency η**: the part of the input power that reaches the output (planetary stage 0.90 to 0.96, timing belt 0.94 to 0.98,
  harmonic 0.75 to 0.85). Stages multiply: two stages of 0.94 and 0.90 give 0.85. η is not a constant: it is lower at light load (the
  fixed drag dominates), lower cold (grease is stiff) and higher running than at the instant of break-away.
* **drag torque**: a part of the friction does not depend on the load: the seal's lip, the bearing's preload, the grease's viscosity.
  It is subtracted at the output as a fixed Coulomb torque (plus a term proportional to speed, small at robot speeds).
* **break-away (static friction) is larger than sliding friction** (the Stribeck curve): the moment the joint starts to move needs
  5 to 15 % more than keeping it going. That is why the holding column uses the lower static efficiency.
* **the reflected inertia grows with i²**: the motor's rotor looks i² times heavier from the joint. A high ratio makes a stiff, slow
  joint that resists being pushed: good for holding, bad for acceleration and for impact (see the collision hold in the studio).
* **backlash**: a gearbox's play (a planetary of this size: 0.5 to 1 degree at the output) is a position error that grows at the
  end of a long arm; a belt has less, a printed pulley more.

**Holding: does friction help or hurt?** It depends on who drives. When the *motor* drives the load up, friction takes a share (η < 1,
the output is η·i·τ). When the *load* tries to turn the motor (gravity pulling the arm down), friction *helps* hold it: the motor
needs only τ_load · η_b / i, where the backdrive efficiency of a gear stage is η_b = 2 − 1/η (valid for η > 0.5; below 0.5 the stage is
self-locking, as a worm gear usually is). So a stage that is 0.85 efficient running is 0.82 backdriven, and the load the motor can
*hold* is τ_motor · i / η_b, larger than the break-away figure η·i·τ. The workflow prints both: the conservative holding payload (break-away efficiency: no sag into the
backlash) and the one with friction helping. The truth lies between and **only a bench test says where** (verification A below).

### 3. The limits of the gearing itself

The joint can never give more than the weakest element carries, however strong the motor: the gearbox's rated torque (tooth fatigue,
output bearing), the belt's tooth shear (the maker's pitch-capacity chart), a printed pulley's yield (FEA: this studio's Design tab).
`gear_limit` in the input file caps the torque; **null means "not known, no limit applied"** and the report must say so.

Also check at the speed you need: the supply voltage must exceed the back-EMF plus the resistive and inductive drop
(V_req ≈ √((I·R + K_e·ω_motor)² + (ω_motor·L·I)²) ≤ V_bus/√3 for a three-phase drive; a stepper is rated by its pull-out curve at the
driver's voltage). Without this check the torques above are valid only at low speed.

### 4-5. The arm's own weight

At a pose the joint j carries the weight of every link beyond it: τ_arm,j = Σ m_k · g · x_k, x_k the horizontal distance from the joint's
axis to the link's centre of mass. The workflow takes the masses and centres from the URDF (pinocchio's gravity vector), at the pose of
the *longest reach of the payload point* (found by search over the pitch joints' limits), not at a guessed straight-out arm. Only the
joints whose axis is horizontal (shoulder, elbow, wrist pitch) carry gravity; the turning joints are the ones the load only spins.

### 6-7. The payload

The torque left at each pitch joint is what it gives minus the arm: holding τ_out,hold − |τ_arm|, moving τ_out,run·(1 − k_dyn) − |τ_arm|
(k_dyn keeps a share for accelerating the arm's own inertia: 0.15 to 0.30 for a smooth move). A kilogram at the tool adds g·x
(the Jacobian's transpose times the weight: it is read from the URDF) at each joint; the payload is the torque left divided by that,
and the **joint with the smallest payload, moving or holding, is the bottleneck**.

## Run it, then verify it

1. Fill `payload_workflow.yaml` (status in the comments), run the script. It prints each step's table and ends with the payload limit
   and the list of inputs still assumed.
2. Turn assumptions into measurements, most valuable first:

| # | verify | how (about 30 min each, the tools are a spring scale, a ruler, a kitchen scale, a multimeter) |
|---|---|---|
| A | **gearing friction** (η and drag, per joint) | power the joint off, hang a weight on a lever arm at the output and find the smallest weight that backdrives it: that torque is the break-away friction seen from the load; then hold the joint with the motor at several currents and see where it just slips. The results replace `eta_static`, `drag` and tell you η_b |
| B | **the link masses and centres** | weigh each link off the arm; compare with the URDF's `<mass>`; balance on a knife edge for the centre. Correct the URDF: the studio's Design tab and the Load check read it |
| C | **the holding payload at the bottleneck** | put the arm at the pose the script printed (joints in degrees), hang the payload at the tool's point (a bag, a kitchen scale for the weight) and add weight until the joint sags or skips: that weight is the measured holding limit; the script's holding payload must be at or below it (and the friction-helps column above it) |
| D | **the firmware currents** | measure the motor current with a clamp meter or the driver's report while holding the pose; compare `I_hold` of the table |
| E | **temperature** | run the worst repetitive move for an hour; the housing stays below the material's softening point with margin (PETG 80 °C: stop at 65 °C) |
| F | **the speed limit** | accelerate the joint at the speed you want with the payload: if it skips steps the torque at that speed is lower than the table says: reduce speed or add `k_dyn` |

3. Put the measured values in the yaml and re-run. The result is *verified for this arm* when C agrees with the script within 20 %
   and no assumption remains in the "still assumed" list for the bottleneck joint.

## The studio's Load test: the same numbers, measured on the simulated arm

Control tab, *Load test* card (the Drives card above it holds the motor data; the Load check shows the live torque against both limits).

**Limits.** Each joint has a *rated* torque (what it holds for ever, heat) and a *peak* torque (a moment). They come from the motor data in the
actuator file: `motor_peak` and `motor_rated` (N m at the rotor), `ratio`, `efficiency` and a `current` factor give
`peak = motor_peak x current x ratio x efficiency` and `rated = motor_rated x ratio x efficiency`; the Drives card edits them as a what-if
(integrated actuators such as the reBot's DM and RS motors quote the torque at the output: `ratio` is then only the data sheet's gear ratio).
The Load check shows each joint's torque as % of rated and % of peak, now and the largest seen.

**1 - workspace scan: where the arm is weak or strong.** Payload in kg (one input, used by both parts) and the limit to judge by.
*Scan* draws poses (collision-free by the runner's own check, tool above the base plane) and, at each, the torque the arm's weight asks of
every joint plus the torque each kilogram at the tool adds; the payload a pose holds is the largest mass that keeps every joint within the limit.
Poses are spread evenly over the tool's reach and height (*random angles* is the plain draw, which crowds near the base). The *sampling space*
gives the range each joint is drawn from: the first joint turns the arm about the vertical and does not change a torque, so it defaults to
+-10 degrees and the samples go to the other joints. The plot (payload held against reach: wheel zoom, drag pan, double click all, click a
dot) marks the weakest and the strongest pose; a pose where the arm alone is over the limit shows "arm alone: 138 %" (a continuous hold at the
rated torque is then impossible, the peak torque is what it would need). A selected pose lists each joint's torque with and without the payload
against rated and peak, and can be sent to the *teleop target* (the arm goes there), shown in 3D (a see-through arm; *Show samples in 3D*
draws every tool position: blue holds the payload, orange does not), or taken as the start or end of a path.

**2 - path test: the load along a path.** A path in joint space from a start to an end pose (typed, from *now*, from the scan, *Weakest ->
strongest* or *Random path*); the runner's collision check is applied along it before the test starts. *Static*: the arm stops at each sample for
the dwell time, the torque is the mean of the settled part (the holding torque by reach). *Moving*: one smooth move without stops, the torque
binned along the path, mean and largest (gravity, the motion's acceleration, friction). The payload is added at the tool frame by inverse
dynamics of the arm's model, inertia included when moving (the simulated arm itself carries no mass there). The table and the chart show % of
rated, % of peak or N m per joint; the worst joint and sample are named; *CSV* exports the rows.

**Reading it against a data sheet.** A published payload is rarely tied to a reach. The scan gives the share of the workspace where the
published figure holds by rated and by peak torque (for the reBot B601-RS: 2.5 kg is within the peak torque everywhere but a continuous hold
only in the poses near the base; 5 kg is a near-base figure). `tools/check_rebot_specs.py` prints the same comparison without the studio.

## PAROL6: what the check shows (inputs of the report, provisional)

| arm torque from | shoulder holding | shoulder moving | elbow holding | wrist 2 holding |
|---|---|---|---|---|
| the report's guessed masses (`--arm report`) | 0.43 kg | 0.53 kg | 0.94 kg | 0.98 kg |
| the URDF's masses (default) | **0.27 kg** | 0.38 kg | 0.71 kg | 1.08 kg |

* The motor torques reproduce the report's table (3.12, 9.32, 5.39, 1.18, 1.18, 1.10 N·m moving; 2.07, 7.01, 4.01, 0.90, 0.90, 0.90 holding).
* With the URDF's masses the **shoulder is the bottleneck by a wide margin**: the arm's own weight takes 5.9 of its 7.0 N·m holding,
  and the 0.5 kg full-reach rating is **not** reached under the conservative friction model (0.27 kg holding, 0.38 kg moving).
  With the friction helping (backdrive efficiency) the shoulder holds about 1.1 kg: the rating is plausible only if the real friction is
  close to that. **Bench test A and C decide it.**
* Not decided by this file: the printed parts (FEA), the stepper's torque at speed, the belt's and the planetary's rated torque
  (`gear_limit` is null for every joint: the EG gearbox and belt datasheets are the next inputs to find).
* The `i_max` of J3 and J6 are the report's moving currents divided by 0.85: check them in `constants.h` / `motor_init.cpp`.
