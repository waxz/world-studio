#import "lib.typ": *
= Case definition and design requirements <sec:case>

#startbox[Which arm and which tasks are studied, and which limits must be satisfied?][The requirements of @sec:needs and the gaps identified in @sec:robots.]

== Baseline arm

The baseline is the *reBot B601-RS*. It has six joints, a reach of 0.755 m with its gripper (0.588 m without), a mass of 6.7 kg and a price of about \$1,800 @seeed2026. The manufacturer specifies a payload of 2.5 kg and recommends own tests before continuous use in production. The arm was selected for three reasons. First, its design is open, so that masses and dimensions are accessible. Second, it approaches the requirements at a low price (@sec:why-arm). Third, it belongs to the class of *quasi-direct-drive* (QDD) arms, which combine high-torque motors with a low gear ratio, here 9:1 and 10:1. Such arms are easily back-driven and sensitive to contact. In return, the motors must carry static loads by continuous current, which causes heating. @tab:motors lists the motors.

#figure(
  table(
    columns: (.6fr, 1.7fr, 1.5fr, 1fr, 1fr, 1fr),
    table.header(table.hline(), [*Joint*], [*Function*], [*Motor*], [*Gear ratio*], [*Rated, N m*], [*Peak, N m*], table.hline(stroke: .5pt)),
    [J1], [base rotation], [RobStride RS06], [9:1], [11], [36],
    [J2], [shoulder pitch], [RS06], [9:1], [11], [36],
    [J3], [elbow pitch], [RS06], [9:1], [11], [36],
    [J4], [wrist pitch], [RobStride RS00], [10:1], [5], [14],
    [J5], [wrist yaw], [RS00], [10:1], [5], [14],
    [J6], [tool rotation], [RS00], [10:1], [5], [14],
    table.hline(),
  ),
  caption: [Motors of the reBot B601-RS. The _rated_ torque can be sustained for hours, the _peak_ torque only for a short time. Manufacturer data, not verified by measurement.],
) <tab:motors>
// src: robotnode/src/robotnode/actuator_library.yaml

== Task definition

Three cases are defined (@tab:cases). Case 1 represents the large class of light handling tasks identified in @sec:needs. Cases 2 and 3 are deliberately more demanding and serve to determine the limits of a lightweight arm. In addition, a small lathe is considered with the only part mass found for this application, 0.5 kg (F01).

#figure(
  table(
    columns: (1.25fr, 1.9fr, 1.6fr, 1.6fr),
    table.header(table.hline(), [], [*Case 1 (main): light items*], [*Case 2: lifting cell*], [*Case 3: sanding*], table.hline(stroke: .5pt)),
    [Handled mass], [items up to 2 kg, drawn from the published distribution (mean 0.64 kg); gripper 1 kg#super[A]], [part 3.5 kg (F15); gripper 1 kg#super[A]], [sander 1 kg#super[A]],
    [Load], [weight], [weight], [process force 48 N (S07)],
    [Target positions], [0.30–0.65 m from the base axis#super[A], 0–0.70 m above the table#super[A]], [0.45–0.65 m#super[A], 0–0.30 m#super[A]], [as case 1#super[A]],
    [Tool orientation], [down, 45°, forward#super[A]], [down, forward], [down, 45°, forward#super[A]],
    [Cycle time], [5 s#super[A], 6 s and 20 s (F02), 15 s (W16)], [16 s#super[A], 32 s (J16), 60 s#super[A]], [tool speed 0.016 m/s (S07), continuous#super[A]],
    [Tool speed], [1 m/s#super[A]], [0.25 m/s (J08)], [–],
    [Base height], [0.2 m above the table], [as case 1], [as case 1],
    table.hline(),
  ),
  caption: [Definition of the three cases. #super[A] Assumed value, no source found. Files: `tools/study_job_bench.yaml`, `_lift.yaml`, `_sand.yaml`. The height range of 0.70 m covers only a part of a real shelf (11 to 169 cm): with a table height of 60 cm, it corresponds to shelf levels from 60 to 130 cm.],
) <tab:cases>

Each case is stored as a _task file_. When a measured value becomes available, the file is updated and all calculations are repeated.

*Sampling.* For each case, 3,000 target poses are generated. A target pose consists of a position and a tool orientation, distributed uniformly over the ranges in @tab:cases. The joint angles are determined by inverse kinematics. Unless stated otherwise, results are reported as the value that is met or exceeded in *90 % of the target poses*; the median is given where the typical behaviour is of interest.

== Reachability of the baseline arm <sec:reach>

Reachability is a precondition for all further measures and is therefore evaluated first.

#figure(placement: auto,
  image("../figures/v7_mount.svg", width: 66%),
  caption: [Share of the 3,000 target poses reached by the baseline arm for seven base heights. Run `20261223-163034_study-reach-single`.],
) <fig:mount>

With the base at table height, the arm reaches 40 % of all target poses, but only 8 % of those with the tool pointing down (@fig:mount). Raising the base by 0.2 m increases these shares to 51 and 23 % at negligible cost. *A base height of 0.2 m is therefore used as the main case.* Results for a base at table height are given for comparison in @sec:data.

#figure(
  table(
    columns: (1.5fr, 1.3fr, 1.3fr, 1.3fr),
    table.header(table.hline(), [*Base 0.2 m above the table*], [*Tool down*], [*45° down*], [*Forward*], table.hline(stroke: .5pt)),
    [All target poses reached], [23 %], [73 %], [57 %],
    [Outer target poses, 0.55 to 0.65 m from the axis], [*0 of 278*], [177 of 285], [213 of 309],
    [95 % of the reached target poses lie within], [*0.50 m*], [0.63 m], [0.63 m],
    table.hline(),
  ),
  caption: [Reachability of the baseline arm by tool orientation. No target pose with the tool pointing down is reached in the outer zone. Runs `20261223-163034_study-reach-single`, `-163214_study-dir-heat`.],
) <tab:reach>

@tab:reach shows that averaging over orientations would conceal a relevant deficiency, since small parts are mostly handled with the tool pointing down (@tab:needs). Results are therefore also reported by orientation. Payload and thermal load are evaluated in the *outer zone* (0.55 to 0.65 m) for the forward and 45° orientations, and between 0.40 and 0.50 m for the downward orientation, because hardly any poses are reached beyond this distance.

== Design requirements

The task is translated into six design requirements (@tab:reqs). No quantitative limits from real workstations were found for R3 to R5; the baseline arm serves as the reference for these. Requirement R6 is less demanding than case 1, which extends to 0.65 m. Its outer limit of 0.50 m coincides with the distance at which the baseline arm ceases to reach the target poses.

#figure(placement: auto,
  table(
    columns: (.4fr, 2.6fr, 2fr, 1.1fr),
    table.header(table.hline(), [], [*Requirement for case 1*], [*Limit*], [*Source*], table.hline(stroke: .5pt)),
    [R1], [handling of the heaviest item including the gripper], [3 kg in 90 % of the outer target poses reached], [W02, F01],
    [R2], [operation over two or three shifts without motor overheating], [effective torque not above rated torque], [F02, F03, W16],
    [R3], [short stopping distance], [with 2 kg not longer than baseline], [need: @tab:voices],
    [R4], [contact sensitivity], [not worse than baseline], [F09],
    [R5], [low price], [motor cost not above baseline], [@sec:robots],
    [R6], [reachability with the *tool down*, 0 to 0.70 m above the table], [90 % of the target poses between 0.30 and 0.50 m. *R6a:* arbitrary jaw angle (round parts, suction). *R6b:* specified jaw angle (boxes)], [orientation: task 11; distance and limit: assumed],
    table.hline(),
  ),
  caption: [Design requirements that can be examined by calculation. R6 is defined in this work; the baseline arm fails it with 38 %.],
) <tab:reqs>

#endbox[The main case is the handling of items of up to 2 kg with a 1 kg gripper, one every 5 to 20 s, starting from the open reBot B601-RS. With the tool pointing down, the baseline arm reaches only a small part of the workspace. Two more demanding cases define the limits.][Task files in `tools/`, with every assumed value marked. The assumed reach and gripper mass can be refuted by workplace visits.][Six requirements to be expressed as torque, thermal load and stopping distance.]
