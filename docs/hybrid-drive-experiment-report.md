# Drive architecture experiment: all QDD, all high-ratio, hybrid

Results of the experiments run with the Drive study tools, and an evaluation of the workflow that produced them.
Date of the runs: 2026-12-21. Robot: the reBot Arm B601-RS (6 joints), model from `examples/rebot_b601_rs`. Every number comes from the model
(Pinocchio dynamics, the actuator library's estimates); **nothing here is bench-measured**.

**The reproducible version of this study** (a spec file, headless runner, figures, every split) is in `docs/hybrid-drive-study/` (see `docs/drive-study-infrastructure.md`).

Companion document: `docs/hybrid-drive-analysis.md` (the model and its assumptions).

> **Corrections (after the MuJoCo verification, same day).** Two formulas used for this report were wrong; the study folders `docs/hybrid-drive-study/` and
> `docs/rebot-bom-study/` are rerun with the corrected model and every number there is checked against MuJoCo simulations (their *Is the model right?* section).
> 1. **Contact force** used `v·√(m·k)` with `k` the servo stiffness from `kp`. The servo spring is not between the arm and the obstacle, so that was not a contact
>    force. It is now the transient contact of ISO/TS 15066 Annex A: `F = v·√(k·μ)`, `μ = (1/m_robot + 1/m_body)⁻¹`, a hand (75 N/mm, 0.6 kg). At 0.5 m/s this gives
>    **about 97–99 N for every design**, against 21–46 N here: the hand's own mass dominates `μ`, so the arm's reflected inertia barely changes the first-contact force.
>    The last two rows of section 4.4 are superseded, and so is the claim that a high ratio gives a lower contact force.
> 2. **Dynamic payload** moved the joints by the least kinetic cost, which lets the tool turn to make the move cheaper. It now moves the tip at the acceleration with the tool
>    kept from turning (the linear task first, then no rotation in the joints left over). The payloads are 5–60 % lower; the shares and verdicts do not change
>    (same rated torque: the hybrid keeps 99 % of the payload gain; library ratings: 23 %).
> 3. **Safe stop** (a later revision). The push the monitor sees was taken in its *most* sensitive direction, so a hybrid with a QDD shoulder tied the all-QDD
>    arm; a contact can come from any side, so it is now the *least* sensitive direction, computed exactly (a vertex of the polytope ∣aᵢ·u∣ ≤ θᵢ; sampling 150
>    directions had underestimated it by up to 23 %). Two metrics are added, each computed by a closed-form equation and again by a MuJoCo simulation of the whole arm:
>    the peak force on a hand trapped under the tool when the monitor stops the drives, and the force left on it after the stop. The 0–100 % "share of the gain
>    kept / cost paid" analysis is withdrawn from the study reports: designs are now compared by their values and the change from a reference.
> 4. **The reBot hardware, payload and the stop** (a later revision). The hybrid study now runs on the real reBot B601 actuators (RS06 / RS00 QDD as built, the
>    DM-J4340P 40:1 as the high-ratio drive) instead of a CubeMars AK80-8 and a NEMA 17 stepper. The headline payload is the arm maker's rating: the mass moved at the
>    peak torque at 2 m/s², at 90 % of the workspace (2.55 kg for the B601-RS against its published 2.5 kg); the payload within the continuous torque, whose median was 0,
>    is a thermal limit and is reported separately. The monitor's threshold adds the gear mesh's load-dependent friction, and the library's gear efficiency falls with each
>    planetary stage (40:1: 0.81). The trapped hand now holds the speed until the drives saturate, so the force at the stop is the trip force plus k·v·t_r: the earlier
>    model's drives pushed at full peak torque from the first instant and the peak measured the drive's strength, not the monitor.

## 1. Question

Does an arm with high-reduction-ratio motors on the wrist (J4–J6) and QDD on the shoulder and elbow (J1–J3) keep QDD's
back-drivability and compliance while gaining payload and efficiency? Three architectures are compared:

| Architecture | Joints 1–3 | Joints 4–6 |
|---|---|---|
| All QDD | CubeMars AK80-8 (8:1) | AK80-8 |
| All high-ratio | Pololu NEMA17 42×38 stepper at 50:1 | same |
| Hybrid | AK80-8 | NEMA17 at 50:1 |

The stepper is treated as a high-ratio motor: a motor, a ratio, an efficiency, a friction and an armature (`Jm·N²`). Nothing else distinguishes it.

## 2. Method

- Drives are applied through the Drive-study card (the same preset path the web UI uses), saved to a temporary copy of the project, the URDF is rebuilt
  with the drive mass swap (URDF baseline 0.25 kg per drive), and the model is hot-reloaded.
- **Payload (static):** the largest push along a direction that every joint can hold within its limit, against the arm's own weight, over 300 poses sampled
  evenly in reach and height (collisions left out). Both senses; the worse is reported.
- **Payload (dynamic):** the heaviest tip payload that can be carried while the tip accelerates at 2 m/s² from rest along a direction (the worse sense), within
  the limits; includes gravity, the arm's inertia and the rotors' reflected inertia.
- **Back-drivability:** over ~600 directions on the sphere, the push (or moment) that first turns some joint: `min_i breakaway_i / |(Jᵀu)_i|`. The joint
  breakaway is `(output friction + ratio × motor drag) / efficiency`, with a motor drag of 0.02 N·m (an estimate).
- **Safety stop:** the external torque a torque (current) monitor can tell from the drive's own, `σ·N·noise + unc·breakaway`
  (σ = 3, motor-side noise 0.01 N·m, 30 % of the breakaway torque unknown while moving), as a push or moment through the Jacobian. Also the contact force before a stop can act (corrected: ISO/TS 15066 transient contact, see the corrections above).

## 3. Verification of the workflow

An independent check (`verify_arch.py`, plain Pinocchio and NumPy on the derived URDF; session scratchpad) recomputed the key quantities for all three
architectures. **24 of 24 checks passed.**

| Check | Result |
|---|---|
| Limits in the saved file = motor × ratio × efficiency | pass (QDD 25 / 10 N·m peak / rated; NEMA17 15.4 / 15.4) |
| Armature = `Jm·N²` for motors with a stated rotor inertia | pass (shares the library's formula: wiring check only) |
| Model mass = URDF mass + Σ(drive − URDF kg) | pass to 1e-6 kg |
| Tip apparent mass along z = (Jz M⁻¹ Jzᵀ)⁻¹, armature on the diagonal | pass (1.234 / 1.099 / 1.075 kg) |
| Static push capacity = brute-force bisection | pass (14.4 / 19.2 / 37.1 N) |
| Easiest back-drive push = minimum over 20 000 random directions | pass within 0.3 % |
| Ordering: high-ratio harder to back-drive than QDD; hybrid between; mass high-ratio < hybrid < QDD | pass |

The dynamic payload matches a hand calculation on a one-link arm (`(L − (M·a/ℓ + g)) / ((a+g)·ℓ)`); unit tests also cover breakaway, detection
and impact formulas.

**Not verified:** a simulator push test (MuJoCo / Isaac); anything against a real drive.

## 4. Results

### 4.1 Same rated output torque (25 N·m on every joint, peak = rated)

Ratio, efficiency, friction, armature and mass differ; the output rating does not. Medians over 300 poses.

| | All QDD | Hybrid | All high-ratio |
|---|---|---|---|
| Drive mass | 3.45 kg | 2.58 kg | 1.71 kg |
| Static payload, push held along z | 42.8 N | 49.1 N | 49.2 N |
| Static payload, 10th-percentile pose | 10.2 N | 16.7 N | 17.8 N |
| Easiest back-drive push | 1.84 N | 1.84 N | 4.70 N |
| Hardest back-drive push | 9.8 N | 13.4 N | 25.1 N |
| Hardest back-drive moment | 1.9 N·m | 3.7 N·m | 4.9 N·m |
| Rotor share of tip mass | 40 % | 45 % | 45 % |

Findings:

1. **Back-drivability** is best for all-QDD and worst for all-high-ratio, as expected. A high-ratio joint needs about 2.6 N·m at the output to turn
   from outside against about 1 N·m for QDD.
2. **Payload gain comes from mass, not ratio.** With the same drive mass in all three, the static payload is *identical*. At equal rated torque the gain is
   entirely the lighter motors carrying less of the arm's own weight.
3. **The hybrid takes almost all of that gain** (99 % of the median) by changing only joints 4–6: weight at the far end of the arm costs the most torque.
4. **The hybrid keeps QDD's easiest push** (1.84 N) because a push is yielded to by the first joint that gives, which is a QDD joint. The cost is in
   **orientation**: for moments about the tip, joints 5–6 give first in about half of the directions in the all-QDD arm. In the hybrid, joints 1–2 give
   first in ~93 %, so turning the tool without moving the arm is blocked, and the hardest moment is 1.9× higher.

### 4.2 Each architecture at its own library ratings (reBot, median over 300 poses)

| | All QDD | Hybrid | All high-ratio |
|---|---|---|---|
| Rated / peak torque (joints 1–3) | 10 / 25 N·m | 10 / 25 | 15.4 / 15.4 |
| Rated / peak torque (joints 4–6) | 10 / 25 N·m | 15.4 / 15.4 | 15.4 / 15.4 |
| Static push held along z, rated | 1.6 N | 7.4 N | 20.8 N |
| Static push held along z, peak | 38.8 N | 45.5 N | 20.8 N |
| Dynamic payload at 2 m/s² along z, rated | 0 kg | 0.49 kg | 1.65 kg |
| Dynamic payload at 2 m/s² along z, peak | 3.14 kg | 3.79 kg | 1.65 kg |
| Give along z | 5.1 mm/N | 5.6 mm/N | 8.3 mm/N |

At 10 N·m rated the QDD arm cannot hold its own weight over much of the workspace (median push held 1.6 N), so its sustained payload is small; the stepper's
15.4 N·m rating, and its lighter drives, give the high-ratio arm the sustained advantage. The QDD arm wins on short bursts because its peak is 2.5× its rated and the
stepper's is not. The hybrid is the best at peak (45.5 N, 3.79 kg) because the lighter wrist also unloads the shoulder. "High-ratio has the best payload" holds for
sustained loads only.

### 4.3 What the gear ratio brings (NEMA17, all joints, output rating held)

| Ratio | Armature kg·m² | Joint turns from outside at | Rotor share of tip mass | Easiest push | Monitor sees push | Dynamic payload (rated) |
|---|---|---|---|---|---|---|
| 5 | 0.0001 | 0.26 N·m | 2 % | 0.49 N | 0.43 N | 0.94 kg |
| 15 | 0.0008 | 0.77 N·m | 12 % | 1.46 N | 1.29 N | 0.94 kg |
| 50 | 0.0088 | 2.58 N·m | 49 % | 4.88 N | 4.31 N | 0.92 kg |
| 100 | 0.035 | 5.15 N·m | 70 % | 9.76 N | 8.61 N | 0.84 kg |

Reflected inertia grows as N² and friction as N (the rotor's drag is multiplied by the ratio). The dynamic payload is almost insensitive to the ratio up to
about 50 and loses ~10 % at 100: the cost of a high ratio appears first in back-drive and detection, then in payload.

### 4.4 Safety stop through torque (current)

| | All QDD | Hybrid | All high-ratio |
|---|---|---|---|
| Push the monitor can see | 0.83 N | 0.83 N | 3.5 N |
| Moment the monitor can see, easiest direction | 0.54 N·m | 0.54 N·m | 2.3 N·m |
| Moment the monitor can see, hardest direction | 0.91 N·m | 3.1 N·m | 3.8 N·m |
| Contact force at 0.5 m/s, median direction | ~~5.7 N~~ | ~~5.2 N~~ | ~~4.4 N~~ |
| Contact force at 0.5 m/s, worst direction | ~~46 N~~ | ~~42 N~~ | ~~32 N~~ (superseded: about 97–99 N for all three, see the corrections) |

A high ratio multiplies the motor-side current noise by N at the output and so makes the monitor less sensitive. The hybrid's wrist is the part a torque
monitor sees late. The contact force before any stop can act is of the same order for all three: it depends on the tip mass and stiffness, so detection *speed*
matters more than detection *threshold* for first contact.

## 5. Verdict on the expectation

| Expectation | Outcome |
|---|---|
| All high-ratio has the best payload | **Partly.** True for sustained (rated) load, from its higher rated torque and lower mass; at equal rating the gain is the lower mass alone. At peak the hybrid and QDD are better. |
| All QDD has the best back-drivability and the worst payload | **Yes** for back-drivability; worst payload only through its mass (and at rated torque). |
| Hybrid is a good trade-off | **Yes for pushes, with a cost in orientation.** It keeps the easiest push and ~99 % of the payload gain; moments about the tip are 1.9× harder to back-drive and 3.4× harder for a monitor to detect. |

## 6. Evaluation of the workflow

**What works**

- One Drives card holds the whole drive: motor, ratio, rated and peak torque, current, efficiency, friction, damping, armature, drive mass. They save to
  the actuator file (with rollback), hot-reload the model, and carry into the sweep.
- The three-architecture run (about 8 s) keeps three comparable runs in the report folder, ticks them and fills the compare table; the user's own edits are put back.
- The analysis is checked against independent calculations (section 3), and the checks run as unit tests (robotnode 117 tests, worldstudio 99).
- Ratio, mass, friction and inertia are separated, so an effect can be attributed (section 4.1, same-mass run).

**Gaps and risks**

1. **Library values are estimates.** Rotor inertia, motor drag (0.02 N·m everywhere), friction and efficiency are flagged estimates; the stepper's rotor inertia is a
   stand-in. The results show the method, not the hardware. A bench measurement is needed before choosing a drive.
2. **Efficiency of reverse drive is assumed equal to the forward efficiency**, and a self-locking drive (reverse efficiency near zero) is capped rather than treated as locked.
3. **One friction number for static and dynamic.** Static breakaway is probably 10–50 % higher; a velocity-dependent (Stribeck, viscous) term is not in the monitor model.
4. **Load-dependent friction is missing.** Gearbox loss grows with the torque it carries (for example while holding the arm's weight); the map uses one breakaway value per joint.
5. **Detection is a threshold model**, with no filtering, no delay and no stopping distance. The defaults (σ = 3, noise 0.01 N·m, 30 % unknown friction) are assumptions.
6. **No simulator cross-check.** *(Done since: `robotnode/drive_verify.py` finds every number again in MuJoCo; it found the two errors in the corrections above.)*
7. **Efficiency and energy are not built:** copper loss, holding power, cycle energy, stepper torque–speed limit and step loss.
8. **Mass swap assumptions.** The drive mass difference is a point mass at each joint's parent link; the URDF baseline must be set (the swap refuses an impossible
   inertia). Motor mass at a different ratio is not modelled (a high-ratio motor of the same output torque is lighter; the library gives one mass per entry).
9. **A silent trap found while writing this report (fixed).** The drive-mass swap was ignored whenever the "URDF kg" was blank on *any* joint: the sweep used the model
   as loaded and the payload comparison then showed no mass effect (an earlier draft of section 4.2 was affected). Run the three now fills a blank baseline with the
   lightest of the two motors (heavier drives add the difference, nothing is taken off a link) and says so; a scorecard warns if masses are missing from a run.
   A related bug (a re-run within the same minute showed the previous run's numbers from a page cache) is also fixed.
10. **Static versus dynamic payload** uses the least-kinetic-cost joint motion, not the controller's actual path.

**Recommended next steps**

1. Bench-measure breakaway, dynamic friction, reflected inertia and reverse efficiency for the two drives (the protocol in the bench report, with its corrections),
   and enter them as "measured" in the library.
2. Add a simulator push test to cross-check the back-drive and hold figures.
3. Add detection delay and stopping distance to the safety-stop check.
4. Add the efficiency step (copper loss, holding power, cycle energy).
5. Add load-dependent gearbox friction and a static versus dynamic friction split.

## 7. Changes made to the workflow after these results

- The Drive study card now opens on a **scorecard**: the three architectures side by side in plain words (payload, back-drivability, safety stop, weight and feel), the best of
  each row marked green and the worst red, a "best in…" line, and what each run gains and costs against the first. The single-run sweep, back-drive map, gear-ratio sweep,
  kept runs and the raw metric table are under "More tools".
- **Same rated torque** option in Run the three, to isolate the gearing from the ratings.
- Run the three handles the URDF baseline itself and reports what it assumed.

## 8. Reproduce

In the studio's Control tab, Drive study card: choose a QDD motor, a high-ratio motor and ratio, and how many joints are QDD; "Run the three". Set the dynamic
payload acceleration in the sweep controls; the torque monitor row and "Map the back-drive" give the safety-stop numbers; "Sweep the ratio" gives section 4.3.
Runs are kept in the project's `reports/drive_study` folder (JSON plus Markdown each).
