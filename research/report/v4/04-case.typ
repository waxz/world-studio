#import "lib.typ": *
= The case study: one arm, one main job, two border cases <sec:case>

#startbox[Which job and which arm do we study, and which numbers must be reached?][The needs of @sec:needs and the gap of @sec:robots.]

== The arm

We use the *reBot B601-RS* as the start. It has six joints, a reach of about 0.75 m, a mass of 6.7 kg and a price of about \$1,800 @seeed2026. Its maker gives a payload of 2.5 kg, and advises own tests before continuous production. We choose it for three reasons. Its design is open, so masses and lengths can be read. It is one of the few low-cost arms that comes near the needs. And it belongs to the class of *quasi-direct-drive* (QDD) arms: strong motors with a small gear, here 9:1 and 10:1. Such an arm is easy to push by hand and feels contact, but its motors must hold the load with current all the time, and they become warm.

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
    table.header(table.hline(), [], [*Case 1 (main): light items*], [*Case 2: small lathe*], [*Case 3: sanding*], table.hline(stroke: .5pt)),
    [In the hand], [items up to 2 kg, drawn from the real list (mean 0.64 kg); gripper 1 kg#super[A]], [part 3.5 kg (F15); gripper 1 kg#super[A]], [sander 1 kg#super[A]],
    [Force], [weight], [weight], [push 48 N (S07)],
    [Places], [0.30–0.65 m from the base axis#super[A], height 0–0.70 m#super[A]], [0.45–0.65 m#super[A], 0–0.30 m#super[A]], [as case 1#super[A]],
    [Tool points], [down, 45°, forward#super[A]], [down, forward], [down, 45°, forward#super[A]],
    [Time for one], [5 s#super[A], 6 s and 20 s (F02), 15 s (W16)], [16 s#super[A], 32 s (J16), 60 s#super[A]], [tool speed 0.016 m/s (S07), all the time#super[A]],
    [Tool speed], [1 m/s#super[A]], [0.25 m/s (J08)], [–],
    table.hline(),
  ),
  caption: [The three cases. #super[A] = assumed by us, because no source was found. Files: `tools/study_job_light.yaml`, `_lathe.yaml`, `_sanding.yaml`.],
) <tab:cases>

Case 1 is the large and simple group of @sec:needs. Cases 2 and 3 are chosen because they are harder. They show where a light arm ends. An honest study needs both.

A job is a _data file_. When a visit to a real workplace gives a better number, the file is changed and all calculations are repeated.

*How a job becomes test tasks.* A computer draws 3,000 tasks: a place and a direction of the tool, spread evenly over the ranges of the table. For each task it searches the joint angles. 296 reached tasks lie in the _outer zone_, 0.55 to 0.65 m from the base axis; they decide the load. We always report the value that holds in *90 % of the tasks*, and often the _typical_ value, the median.

*In many tasks the arm fails before the motors matter.* With the base on the level of the lowest place, only 40 % of the drawn tasks can be reached at all. The joints do not turn far enough, mainly when the tool must point down (@fig:mount). A base 0.2 m higher raises this from 42 to 53 % in a test with 1,000 tasks. This costs almost nothing, and no motor can do it.

#figure(
  image("../figures/v4_mount.svg", width: 62%),
  caption: [Share of the tasks that the arm can reach, for five heights of its base. Run `20261223-153433_study-mount`.],
) <fig:mount>

== What must be reached

#figure(
  table(
    columns: (.4fr, 2.6fr, 2fr, 1.1fr),
    table.header(table.hline(), [], [*Requirement for case 1*], [*Limit*], [*Source*], table.hline(stroke: .5pt)),
    [R1], [carry the heaviest item with the gripper], [3 kg in 90 % of the outer tasks], [W02, F01],
    [R2], [work for two shifts without a motor that is too hot], [effective torque not above rated torque], [F02, F03, W16],
    [R3], [stop in a short way], [not longer than today], [need: @tab:voices],
    [R4], [feel a touch], [not worse than today], [F09],
    [R5], [low price], [motors not more expensive than today], [@sec:robots],
    [R6], [reach shelf and bench], [at least the tasks reached today], [W26, E06],
    table.hline(),
  ),
  caption: [Requirements that this research can test by calculation. For R3 to R6 we found no numbers for real stations, so the arm as sold is the measure.],
) <tab:reqs>

#endbox[Main job: items up to 2 kg with a 1 kg gripper, every 5 to 20 s. Start: the open reBot B601-RS. Two harder cases show the border.][Job files in `tools/`; every assumed value is marked. A visit to three workplaces can disprove the assumed reach and gripper mass.][Six requirements that must be turned into torque, heat and distance.]
