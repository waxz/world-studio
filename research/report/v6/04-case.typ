#import "lib.typ": *
= The case study: one arm, one main job, two border cases <sec:case>

#startbox[Which job and which arm do we study, and which numbers must be reached?][The needs of @sec:needs and the gap of @sec:robots.]

== The arm

We use the *reBot B601-RS* as the start. It has six joints, a reach of 0.755 m with its gripper (0.588 m without), a mass of 6.7 kg and a price of about \$1,800 @seeed2026. Its maker gives a payload of 2.5 kg, and advises own tests before continuous production. We choose it for three reasons. Its design is open, so masses and lengths can be read. It comes near the needs at a low price (@sec:why-arm). And it belongs to the class of *quasi-direct-drive* (QDD) arms: strong motors with a small gear, here 9:1 and 10:1. Such an arm is easy to push by hand and feels contact, but its motors must hold the load with current all the time, and they become warm.

#figure(
  table(
    columns: (.6fr, 1.7fr, 1.5fr, 1fr, 1fr, 1fr),
    table.header(table.hline(), [*Joint*], [*What it moves*], [*Motor*], [*Gear*], [*Rated, N m*], [*Peak, N m*], table.hline(stroke: .5pt)),
    [J1], [turns the whole arm], [RobStride RS06], [9:1], [11], [36],
    [J2], [shoulder, lifts everything], [RS06], [9:1], [11], [36],
    [J3], [elbow], [RS06], [9:1], [11], [36],
    [J4], [wrist, up and down], [RobStride RS00], [10:1], [5], [14],
    [J5], [wrist, sideways], [RS00], [10:1], [5], [14],
    [J6], [turns the tool], [RS00], [10:1], [5], [14],
    table.hline(),
  ),
  caption: [Motors of the reBot B601-RS. _Rated_ torque can be given for hours, _peak_ torque only for a short time. Vendor values, not measured by us.],
) <tab:motors>
// src: robotnode/src/robotnode/actuator_library.yaml

== The jobs

#figure(
  table(
    columns: (1.25fr, 1.9fr, 1.6fr, 1.6fr),
    table.header(table.hline(), [], [*Case 1 (main): light items*], [*Case 2: lifting cell*], [*Case 3: sanding*], table.hline(stroke: .5pt)),
    [In the hand], [items up to 2 kg, drawn from the real list (mean 0.64 kg); gripper 1 kg#super[A]], [part 3.5 kg (F15); gripper 1 kg#super[A]], [sander 1 kg#super[A]],
    [Force], [weight], [weight], [push 48 N (S07)],
    [Places], [0.30–0.65 m from the base axis#super[A], 0–0.70 m above the table#super[A]], [0.45–0.65 m#super[A], 0–0.30 m#super[A]], [as case 1#super[A]],
    [Tool points], [down, 45°, forward#super[A]], [down, forward], [down, 45°, forward#super[A]],
    [Time for one], [5 s#super[A], 6 s and 20 s (F02), 15 s (W16)], [16 s#super[A], 32 s (J16), 60 s#super[A]], [tool speed 0.016 m/s (S07), all the time#super[A]],
    [Tool speed], [1 m/s#super[A]], [0.25 m/s (J08)], [–],
    [Base of the arm], [0.2 m above the table], [the same], [the same],
    table.hline(),
  ),
  caption: [The three cases. #super[A] = assumed by us, because no source was found. Files: `tools/study_job_bench.yaml`, `_lift.yaml`, `_sand.yaml`. The height range of 0.70 m serves only a part of a real shelf (11 to 169 cm): with a table at 60 cm, the shelf boards from 60 to 130 cm.],
) <tab:cases>

Case 1 is the large and simple group of @sec:needs. Cases 2 and 3 are chosen because they are harder. They show where a light arm ends. We also calculate a small lathe with the only part mass that we found for one, 0.5 kg (F01).

A job is a _data file_. When a visit to a real workplace gives a better number, the file is changed and all calculations are repeated.

*How a job becomes test tasks.* A computer draws 3,000 tasks: a place and a direction of the tool, spread evenly over the ranges of the table. For each task it searches the joint angles. We always sort all places from weak to strong and report the value that *nine of ten places* reach or pass. Often we add the _typical_ value, the one in the middle.

== Which places does the arm reach at all? <sec:reach>

Before we ask how strong the arm is, we must ask where it can go.

#figure(placement: auto,
  image("../figures/v6_mount.svg", width: 66%),
  caption: [Share of the 3,000 places that the arm reaches, for seven heights of its base. Run `20261223-163034_study-reach-single`.],
) <fig:mount>

@fig:mount shows it for each direction. With the base on the table the arm reaches 40 % of all places, and only 8 % of those where the tool points down. A base 0.2 m higher costs almost nothing and raises this to 51 and 23 %. *We therefore use a base height of 0.2 m as the main case*, and keep the base at the table for comparison (@sec:data).

#figure(
  table(
    columns: (1.5fr, 1.3fr, 1.3fr, 1.3fr),
    table.header(table.hline(), [*Base 0.2 m above the table*], [*Tool down*], [*45° down*], [*Forward*], table.hline(stroke: .5pt)),
    [All places that are reached], [23 %], [73 %], [57 %],
    [Far places, 0.55 to 0.65 m from the axis], [*0 of 278*], [177 of 285], [213 of 309],
    [Nineteen of twenty reached places lie nearer than], [*0.50 m*], [0.63 m], [0.63 m],
    table.hline(),
  ),
  caption: [What the arm as sold reaches in each direction. In the far zone there is no place with the tool down. Runs `20261223-163034_study-reach-single`, `-163214_study-dir-heat`.],
) <tab:reach>

This table is a warning. Small parts are mostly handled with the tool pointing down (@tab:needs). So we may not hide this direction in a mean value. In all results on load and heat we use the *far zone* (0.55 to 0.65 m) for the directions forward and 45°, and for "tool down" the zone from 0.40 to 0.50 m, because farther out almost nothing is reached.

== What must be reached

@tab:reqs turns the job into six requirements. For three of them the arm as sold is the only measure that we have. R6 is easier than case 1, which goes out to 0.65 m: its limit of 0.50 m is also the distance at which the arm as sold stops reaching.

#figure(placement: auto,
  table(
    columns: (.4fr, 2.6fr, 2fr, 1.1fr),
    table.header(table.hline(), [], [*Requirement for case 1*], [*Limit*], [*Source*], table.hline(stroke: .5pt)),
    [R1], [carry the heaviest item with the gripper], [3 kg in 90 % of the far places that are reached], [W02, F01],
    [R2], [work for two or three shifts without a motor that is too hot], [effective torque not above rated torque], [F02, F03, W16],
    [R3], [stop in a short way], [with 2 kg not longer than today], [need: @tab:voices],
    [R4], [feel a touch], [not worse than today], [F09],
    [R5], [low price], [motors not more expensive than today], [@sec:robots],
    [R6], [reach parts with the *tool down*, 0 to 0.70 m above the table], [90 % of the places between 0.30 and 0.50 m. *R6a:* jaws at any angle (round parts, suction). *R6b:* jaws at a given angle (boxes)], [direction: card 11; distance and limit: assumed],
    table.hline(),
  ),
  caption: [Requirements that this research can test by calculation. For R3 to R5 we found no numbers for real stations, so the arm as sold is the measure. R6 is a need that we set ourselves, and the arm as sold fails it with 38 %.],
) <tab:reqs>

#endbox[Main job: items up to 2 kg with a 1 kg gripper, every 5 to 20 s. Start: the open reBot B601-RS. With the tool down it reaches only a small part of the table. Two harder cases show the border.][Job files in `tools/`; every assumed value is marked. Visits to workplaces can disprove the assumed reach and gripper mass.][Six requirements that must be turned into torque, heat and distance.]
