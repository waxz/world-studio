= Research background: importance and value <sec:background>

== The need in the real world

*Many robots, but few beside people.* In 2025, 603,307 industrial robots were installed worldwide, 11 % more than the year before, and 5,079,078 were in use @ifr2026. Collaborative robots, which are made to work close to people, were about 66,000 units, or 11 % of the installations. They grew by 7 %, which is slower than the whole market @ifrcobot2026. These numbers do not say why. This report studies two possible technical reasons: price, and the difficulty of being safe and useful at the same time.

*Fewer people of working age.* In the European Union there were 34.5 people aged 65 or more for every 100 people of working age on 1 January 2025. The projection for 2100 is 59.7 @eurostat2026. This is one argument for machines that help with physical work. It is not a proof that low-cost arms will be bought.

*Robot learning needs many arms.* Methods that learn from demonstrations need recorded movements of real arms. The DROID dataset has 76,000 recorded movements, or 350 hours, made by 50 people in 12 months @droid2024. A person guides the arm, and contact with objects is normal. The authors of the MEVION arm name data collection for robot learning as the purpose of their design @mevion2026.

*Prices have fallen.* @tab:prices lists low-cost arms. A few thousand dollars make arms possible for schools, laboratories and small workshops. The table mixes shop prices of a finished arm with authors' parts costs, so it shows only the order of magnitude.

#figure(
  table(
    columns: (1.4fr, 1fr, 1.4fr, 2.9fr),
    table.header(table.hline(), [*Arm*], [*Price, one arm*], [*Payload*], [*Source and remark*], table.hline(stroke: .5pt)),
    [SO-101], [\$120], [not given], [table in @mevion2026; plastic, 4 joints and a gripper],
    [reBot B601-RS], [\$1,712.80], [2.5 kg rated, 5 kg maximum], [shop price @seeed2026: assembled arm with gripper (\$1,619.10), power supply and clamp; no test conditions],
    [ARMADA], [\$3,040], [2.5 kg], [authors' parts cost @armada2025],
    [OpenArm], [\$3,200], [4.5 kg peak], [as stated by the authors of @mevion2026, arm stretched out],
    [MEVION], [\$3,500], [7.6 kg peak], [authors' value @mevion2026, arm stretched out],
    [Blue], [below \$5,000], [2 kg], [authors' target @gealy2019, for a run of more than 1,500 arms],
    table.hline(),
  ),
  caption: [Low-cost robot arms. "Peak" payload is a short-time value and must not be compared with a rated value.],
) <tab:prices>
// src: MEVION Table I and section II; ARMADA Table I; Seeed page opened 23 December 2026

== Why load, stopping distance and touch together

*Load* decides which jobs are possible. A small arm must first carry itself. In the stretched pose the shoulder of our baseline arm needs 15.3 N m for its own weight, but its motor can give only 11 N m continuously and 36 N m for a short time. // src: docs/design-metrics.md; research/arm-codesign/3-results.md
Every gram far from the shoulder therefore costs load.

*Stopping distance* is one part of the distance that a robot must keep from a person. In _speed and separation monitoring_, a sensor watches the person, and the robot must stop before contact. In simplified form (terms from @marvel2017, without the sensor's own errors) the distance is

$ S = v_h (T_r + T_s) + v_r T_r + d, $ <eq:separation>

with the walking speed $v_h$ of the person, the speed $v_r$ of the robot, the reaction time $T_r$, the stopping time $T_s$ and the stopping distance $d$. If the person is not measured, $v_h = 1.6$ m/s is used @tonola2025. An example shows the size of our topic. For $v_r = 1$ m/s, $d = 0.14$ m, and assumed times $T_r = 0.1$ s and $T_s = 0.2$ s, $S$ is 0.72 m. A stop that is 20 mm shorter, our estimate for the job, saves only 3 % of this. If the stopping _time_ falls in the same proportion, the saving is about 9 %. So a shorter stop has value, but it is not the largest term, and the time matters more than the distance. We report the distance, because it can be compared over poses, and we will record the time in all new tests. // src: arithmetic: 1.6*0.3+0.1+0.144=0.724; 0.020/0.724=2.8 %; (1.6*0.2*0.139+0.020)/0.724=8.9 %; 144.5 and 124.4 mm: run 20261223-134224

The new edition of the industrial robot standard, ISO 10218:2025, also deals with stopping. According to a published comparison, it describes functions that limit stopping time and distance. For robots _without_ these functions, it has an annex on stopping data at 33, 66 and 100 % of speed, load and extension @hartmann2026. We could not open the standard itself.

*Touch* decides what happens when contact occurs. A QDD motor has a small gear ratio (between 6:1 and 10:1 for most motors in our catalogue), so a push on the arm turns the motor back easily. We call this back-drivability. Then the motor current can show the contact without an extra force sensor. Blue used this idea for a low-cost arm @gealy2019.

These goals fight each other. A stronger motor lifts more, but it is heavier and has more friction. A longer arm reaches further, but it stops later. A spring carries weight, but its guide has friction and hides a touch.

== Value of the research

- *For makers of small arms:* to know how much a more complicated elbow drive is worth, before it is built.
- *For users:* load and stopping distance over the whole work space, and at the torque that the driver really allows.
- *For research:* a repeatable test in which one change of a design is judged alone, at equal reach, equal motors and equal controller stiffness.

This value exists only if the numbers are right. Validation is therefore a part of the research question. The report uses three labels for our own results. *[S]* simulated: calculated with our model and checked with a second method. *[E]* estimated: calculated, but with assumed or ideal parts. *[P]* planned: not done. No result in this report was measured on hardware of ours.
