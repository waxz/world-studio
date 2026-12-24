#import "lib.typ": *
#import "prices_rows.typ": motor-rows, bom-rows
#import "market_rows.typ": price-rows, cap-rows, soft-rows
#import "class_rows.typ": class-rows
= Assessment of existing robot arms <sec:robots>

#startbox[Which commercially available or openly published arms satisfy the requirements according to their published data, which requirements remain uncovered, and why is further research needed although many types of robot arm exist?][Required payload and reach derived from @tab:needs.]

== Data and method of comparison

The data set `robots.csv` contains 69 arms in six groups: 18 industrial cobots, 17 low-cost cobots, 4 small conventional robots, 16 research arms, 9 open-source arms and 5 arms of humanoid robots. Both payload and reach are published for 61 of them. These two values are compared with the requirements of seven tasks, where the required payload is the sum of object and gripper mass. Tasks dominated by process forces (clip insertion and sanding) are excluded, because a rated payload does not describe the ability to exert a process force.

A positive result means only that _the published values do not exclude the arm_. It does not demonstrate suitability. Three limitations apply:

- *Payload is not defined uniformly.* At least four definitions are in use: valid in the entire workspace; valid only with the load close to the flange; valid only in a part of the reach (70 % for the reBot B601-DM); or valid only for a limited time (one minute for the OpenArm 2.0).
- *Reach is measured to different reference points.* Values for the same arm differ by up to 0.1 m, and in one case by 0.18 m. The reach of the reBot B601-RS is 754.7 mm with its gripper and 587.5 mm without.
- *No price was found for 24 of the 69 arms.* Statements on cost are therefore restricted to arms _with a published price_.

== Results of the comparison

@fig:robots shows the published values together with the requirements, and @tab:match gives the number of arms that are not excluded for each task.

#figure(
  image("../figures/v7_robots.svg", width: 96%),
  caption: [Published payload and reach of 61 arms, and requirements of the seven tasks (stars) with a gripper mass of 1 kg. An arm satisfies a requirement if it lies above and to the right of the star. The reach of 0.65 m is an assumption.],
) <fig:robots>
// src: run 20261224-013819_study-robot-match; research/requirements/robots.csv

#figure(placement: auto,
  table(
    columns: (1.75fr, .8fr, .7fr, 1.3fr, 2.1fr, .95fr),
    table.header(table.hline(), [*Task*], [*Payload, kg*], [*Reach, m*], [*Arms (gripper 0.5 / 1 / 1.5 kg)*], [*Price below 5,000 (gripper 1 kg)*], [*Own mass ≤ 10 kg*], table.hline(stroke: .5pt)),
    [Small parts up to 1 kg], [2.0], [0.65], [39 / *37* / 32], [reBot RS, YAM, Fairino FR5, BIG YAM], [7],
    [*Items up to 2 kg*], [3.0], [0.65], [32 / *31* / 28], [Fairino FR5, BIG YAM], [1],
    [Items up to 5 kg], [6.0], [0.65], [15 / *15* / 12], [none; none below 10,000], [0],
    [Small lathe, 0.5 kg], [1.5], [0.65], [39 / *39* / 37], [6 arms, including both reBot models], [9],
    [Lifting cell, 3.5 kg], [4.5], [0.65], [28 / *26* / 26], [Fairino FR5], [0],
    [Tending of two machines, 3.5 kg], [4.5], [1.0], [7 / *6* / 6], [none; none below 10,000], [0],
    [Grocery cases], [11.6], [1.44], [1 / *1* / 1], [none], [0],
    table.hline(),
  ),
  caption: [Number of arms, of 61, that are not excluded by their published values. Price classes combine euros and US dollars. Run `20261224-013819_study-robot-match`.],
) <tab:match>

== Market gaps

*Low-cost arms for light parts: no gap.* For small parts, 37 of 61 arms satisfy the requirements, four of them at a price below 5,000. For items of up to 2 kg, two arms below 5,000 remain, the Fairino FR5 and the BIG YAM. The class with a payload of more than 5 and up to 10 kg and a reach of 0.5 to 1 m is the largest group of commercial cobots, with 91 of 176 models @taesi2023. A further low-cost arm for light parts would not address an uncovered requirement.

*Low-cost cobots with documented stopping behaviour: no gap.* Stopping data were found for 13 of the 69 arms, including one with a price of 4,900 euros. According to the manual of the Fairino FR5, after an emergency stop at maximum speed, reach and load, joint 1 rotates by a further 0.51 rad within 0.42 s and joint 2 by 0.63 rad within 0.50 s @fairinomanual. At a reach of 0.92 m this corresponds to path lengths of about 0.47 m and 0.58 m. For comparison, 0.29 rad within 0.17 s is stated for the Doosan A0509 @doosanstop.

*Lightweight arms with documented continuous payload and stopping distance: possible gap.* An arm is classified here as lightweight if its own mass is 10 kg or less. Among these arms, stopping data were found only for the Meca500, which has a payload of 0.5 kg. The continuous payload, that is, the load that can be handled over hours, is published for few of them. The manufacturer specifies 2 kg for the Kinova Gen3 @kinovagen3, and a distributor specifies 3 kg at 0.6 m for the Galaxea A1X. The authors of RAIPAL report 5 kg for 25 minutes @raipal2026, and the authors of Blue estimate about 2 minutes for 2 kg at full reach @gealy2019. No lightweight arm with both values was found.

*Low-cost arms with higher payload: possible gap.* For a required payload of 6 kg, no arm with a published price below 10,000 was found.

These statements refer to _published values that were found_ in the present search. The missing prices of 24 arms, or a manual that was not located, could close either gap.

== Case study: conventional, collaborative and open arms <sec:cases>

The preceding comparison treats every arm as one point in a data set. This section examines three classes on representative products, in order to explain _why_ the classes differ and which limitations remain after several decades of development.

- *Conventional industrial arms*, designed for speed and precision behind a safeguard: FANUC LR Mate 200iD and ABB IRB 1200-5/0.9.
- *Collaborative arms*, designed for operation near people: FANUC CRX-5iA, Universal Robots UR5e and, as a low-cost example, Fairino FR5.
- *Open arms*, whose design files or software are published: reBot B601-RS and OpenArm 2.0 with low gear ratios, PAROL6 and AR4 with stepper motors.

The products were selected because they are widely known, similar in size, and documented by their manufacturers. They are examples and not a statistical sample. @tab:classvalues lists the published values.

#figure(placement: auto,
  [#show table: set text(size: 7.7pt)
  #table(
    columns: (1.25fr, 1fr, 1fr, 1fr, 1.05fr, 1.1fr, 1.1fr, .95fr),
    inset: (x: 3pt, y: 3.4pt),
    table.header(table.hline(), [], [*LR Mate 200iD*], [*IRB 1200-5/0.9*], [*CRX-5iA*], [*UR5e*], [*reBot B601-RS*], [*OpenArm 2.0*], [*PAROL6*], table.hline(stroke: .5pt)),
    [Class], [conventional], [conventional], [collaborative], [collaborative], [open], [open], [open],
    [Payload, kg], [7], [5], [5], [5], [2.5, at 70 % of the reach], [4.1, for one minute], [0.5 to 1],
    [Own mass, kg], [25], [54], [25], [20.6], [6.7], [5.5], [5.5],
    [Payload / own mass], [0.28], [0.09], [0.20], [0.24], [0.37], [0.75 (one minute)], [0.09],
    [Reach, m], [0.72], [0.90], [0.99], [0.85], [0.75 with gripper], [0.61], [0.41],
    [Repeatability, mm], [0.01], [0.025], [0.03], [0.03], [0.1], [not found], [0.1],
    [Maximum speed, m/s], [11 (calculated)], [not found], [1; 2 with area sensor], [4], [not found], [not found], [not found],
    [Stopping data], [published], [published], [published], [published], [not found], [not found], [not found],
    [Safety function on contact], [none found], [none found], [contact stop, PL d], [force limit, PL d], [none found], [none found], [none found],
    [Protection class], [IP67], [IP40; IP67 option], [IP67], [IP54], [not found], [not found], [not found],
    [Open design files], [no], [no], [no], [no], [yes], [yes], [yes],
    [Price], [17,500 USD (estimate)], [not found], [43,207 USD (estimate)], [30,619 EUR (successor UR7e)], [1,799 USD], [6,500 USD for two arms], [not found],
    table.hline(),
  )],
  caption: [Published values of seven arms @lrmatemanual @irb1200 @irb1200ps @crxmanual @ur5esheet @ur5emanual @seeed2026 @openarm2026 @parol6repo. "Not found" refers to the documents read and does not prove absence. PL d is a safety performance level according to ISO 13849-1. The masses exclude the controller. Data: `case_arms.csv`, `robots.csv`.],
) <tab:classvalues>

#figure(placement: auto,
  image("../figures/v7_cases.svg", width: 100%),
  caption: [(a) Payload and own mass; the dashed lines denote constant ratios of payload to own mass. (b) Approximate distance that must be kept from a person, from the stopping data of the base joint (Worked example 1). The stops differ in kind and speed: LR Mate, power-off stop; FR5, category 0; CRX-5iA, smooth stop. The values therefore show orders of magnitude and not a ranking. Run `20261224-055812_study-case-arms`.],
) <fig:cases>

*Conventional arms* offer the best repeatability and the highest speed, and their maintenance is specified: for the LR Mate, the grease of the gearboxes is to be replaced after 4 years or 15,360 hours @lrmatemanual. They are the appropriate choice for large series behind a safeguard. The limitation follows from the same property, the high speed. After a power-off stop at maximum speed and payload, the base joint of the LR Mate rotates by a further 82° within 0.35 s @lrmatemanual. A person must therefore be kept at a distance by a fence or a sensor.

*Collaborative arms* reduce this distance by lower speed and by certified monitoring. The CRX-5iA stops on contact and is limited to 1 m/s in this mode; 2 m/s are permitted only if a separate sensor monitors the area, and the contact stop is then inactive @crxmanual. The UR5e provides 17 configurable safety functions @ur5esheet. The limitations are lower speed, an own mass of 20 to 25 kg for a payload of 5 kg, and, for established manufacturers, a high price. The Fairino FR5 shows that the price is not an inherent limitation of this class.

*Open arms* are inexpensive, and their design can be examined and modified. The two arms with low gear ratios also have a higher ratio of payload to own mass (@fig:cases a). This advantage is not a property of open arms in general: the stepper-driven PAROL6 and AR4 have ratios of 0.09 and 0.16, no better than conventional arms. It also depends on the definition of payload, since the OpenArm holds its stated load for only one minute. For none of the four arms were stopping data, a certified safety function or a protection class found.

@tab:classes summarizes the comparison.

#figure(placement: auto,
  table(
    columns: (.85fr, 1.7fr, 1.8fr, 1.6fr),
    table.header(table.hline(), [*Class*], [*Strengths*], [*Limitations*], [*Suitable for*], table.hline(stroke: .5pt)),
    [Conventional], [speed; repeatability of 0.01 to 0.025 mm; specified maintenance; protection against dust and water], [safeguard required at full speed; heavy; closed design; changeover requires trained personnel], [large series, short cycles, harsh environments],
    [Collaborative], [certified contact stop or force limit; published stopping data; manual guidance], [slower near people; 20 to 25 kg for a payload of 5 kg; closed design; often expensive], [small and medium series near people, machine tending],
    [Open, low gear ratio], [light; low price; sensitive to contact without additional sensors; design can be modified], [continuous payload, stopping distance, service life and safety not documented; no certification found], [research, teleoperation, collection of training data],
    [Open, stepper motors], [very low price; simple to build; suitable for teaching], [low payload; no contact sensing found; same missing data], [education, light laboratory tasks],
    table.hline(),
  ),
  caption: [Strengths and limitations of the classes. The column "Suitable for" is an assessment by the authors based on @tab:classvalues and `robots.md`.],
) <tab:classes>

#hand[distance to a person][
  In speed and separation monitoring, the arm must have stopped before a person can reach it. In simplified form, the distance consists of three parts @marvel2017: the path of the person until the arm stands still, the path of the arm before braking begins, and the path of the arm while braking,
  $ S = v_"person" (t_"reaction" + t_"stop") + v_"arm" t_"reaction" + s_"stop". $
  With a walking speed of 1.6 m/s and an assumed reaction time of 0.1 s, the following values result for the base joint at maximum speed and full reach:

  - LR Mate: $1.6 dot (0.1 + 0.348) + 5.63 dot 0.1 + 1.433 dot 0.717 = 0.72 + 0.56 + 1.03 = 2.3$ m.
  - UR5e: $1.6 dot (0.1 + 0.164) + 2.67 dot 0.1 + 0.22 = 0.42 + 0.27 + 0.22 = 0.9$ m; for the slower stop of the shoulder joint, 1.3 m.
  - reBot B601-RS: _the calculation cannot be performed_, because $t_"stop"$ and $s_"stop"$ are not published.

  The third result does not mean that the reBot is dangerous. It means that a user cannot demonstrate a sufficient distance. Allowances for sensor and position errors are omitted, so that real installations require larger distances.
]

*Physical origin of the differences.* The classes represent different solutions to one conflict. A high gear ratio $N$ allows a small motor to hold a large load with little heat, but the inertia of the rotor acts at the joint with the factor $N^2$, and friction is amplified as well. A low gear ratio has the opposite effect. The calculation for two arms illustrates the magnitude: with a gear ratio of about 100, a person pushing against the tool of the UR5e perceives a mass of about 10.9 kg, of which the links contribute only 1.3 kg. For the reBot with ratios of 9 and 10, both values are about 0.4 kg, so that the rotors contribute little. The force required to move the unpowered arm is about 22 N for the UR5e and 2.4 N for the reBot. (Medians over 300 poses and random directions; calculated from motor data @clochiatti2024, not measured.) In return, the motors of the reBot must supply more current for every load they hold, and they become warmer. _Collaborative arms compensate for the high gear ratio with sensors and certified software; arms with a low gear ratio are inherently sensitive, but must solve the thermal problem._

== Parts cost and price <sec:bom>

The price determines whether a small enterprise can consider a robot at all. The purchase prices in @tab:classvalues cannot be compared directly, however. The price of an industrial arm generally includes assembly, testing, warranty, documentation and, for collaborative arms, a certified safety system. The price of an open arm covers little more than its parts. For the closed arms no parts lists are public, so that it cannot be determined here which share of their price is caused by components.

*Parts cost of the reBot B601-RS.* The manufacturer publishes a bill of materials with reference prices @rebotbom. @tab:bom shows the result. The motors account for about 70 % of the parts cost; the machined aluminium parts are the second-largest item. The sum of about \$1,600 without power supply is close to the price of \$1,799 for the assembled arm. Assembling a single arm from purchased parts therefore saves little, and working time is not included.

#figure(placement: auto,
  [#show table: set text(size: 7.6pt)
  #show link: set text(size: 6.6pt)
  #table(
    columns: (2.3fr, .4fr, .6fr, .6fr, .7fr, 3.6fr),
    align: (left, right, right, right, left, left),
    inset: (x: 3.5pt, y: 3pt),
    table.header(table.hline(), [*Item*], [*No.*], [*Each, \$*], [*Sum, \$*], [*Checked, UTC*], [*Address*], table.hline(stroke: .5pt)),
    ..bom-rows,
    table.hline(stroke: .5pt),
    [*Sum without power supply*], [], [], [*1,608*], [], [],
    [*The same with motors from AliExpress*], [], [], [*1,448*], [], [prices of @tab:motorprices],
    table.hline(),
  )],
  caption: [Parts cost of one reBot B601-RS. All times: 24 December 2026. For the two motors, the shop page was opened and confirms the price. For all other items, the time refers to the parts list of the manufacturer; the address is the one given there, and the present price in the shop was not checked. Machined and printed parts: average stated for the sister model B601-DM. Screws and cables have no published price and are omitted, as are shipping, tools and working time. Data: `bom_prices.csv`, run `20261224-032251_study-prices`.],
) <tab:bom>

*Motor prices.* @tab:motorprices lists the prices of the motors considered in this report, each with the time of the check and the address of the page. Three kinds of source were compared: specialized shops, the shop of the arm manufacturer (Seeed), and the marketplace AliExpress (Japanese site) @aliexpress2026.

#figure(placement: auto,
  [#show table: set text(size: 7.6pt)
  #show link: set text(size: 6.6pt)
  #table(
    columns: (1.75fr, .72fr, .95fr, .45fr, .95fr, .75fr, 3.7fr),
    align: (left, left, left, right, right, left, left),
    inset: (x: 3.5pt, y: 3pt),
    table.header(table.hline(), [*Motor*], [*Voltage*], [*Source*], [*\$*], [*Original price*], [*Checked, UTC*], [*Address*], table.hline(stroke: .5pt)),
    ..motor-rows,
    table.hline(),
  )],
  caption: [Prices of single motors without shipping and tax. All times: 24 December 2026, except the earlier price of the RS06, which was found by a search on 22 December; its exact page was not recorded and could not be opened again. One dollar corresponds to 161.8 yen (European Central Bank, 23 December 2026). AliExpress: selected low-priced offers that name the motor; the sellers were not verified, and other offers for the same motor were up to three times as expensive. Data with the selected variants: `motor_prices.csv`.],
) <tab:motorprices>

Three observations follow:

- *The marketplace is not generally cheaper.* The RobStride motors cost 7 and 20 % less than in the shops, whereas the DAMIAO and CubeMars motors cost 10 to 53 % more.
- *The motor type determines the price class of an arm.* A stepper motor costs about \$9, compared with \$117 for the smallest motor of the reBot. PAROL6 requires six stepper motors, three planetary gearboxes and belts @parol6bom. This explains its low cost, but also its low payload and the absence of contact sensitivity. For one arm of the OpenArm 2.0, seven motors cost about \$1,600 to \$2,100, or roughly half to two thirds of the price per arm.
- *The 48 V version of the DM-J4340P costs \$185 in a shop* and \$240 to \$279 on AliExpress, compared with \$175 for the 24 V version. The consequence for the proposed motor sets is stated in @sec:pairs: they are more expensive than the original motors.

Because the motors dominate the parts cost, selecting them according to the requirements of the task is also the most effective means of controlling the price. This is a further reason for the joint-by-joint analysis in @sec:results.

== Arms offered on a marketplace <sec:market>

A small enterprise or laboratory can also purchase a complete arm on a marketplace. AliExpress (Japanese site) was therefore searched on 24 December 2026 for the arms of this report and for general terms such as "collaborative robot arm 5 kg". Eleven products were selected, because their name or data allow identification. No offers were found in this search for the PAROL6, the Unitree Z1, the RealMan RM65 and complete OpenArm arms, nor for FANUC arms. For the OpenArm, only motor sets are offered.

*Limits of the data.* The prices originate from the lists of search results. After these lists had been read, the site requested a check against automated access, and the reading was ended. The product pages were not opened, so that the version, the completeness, the shipping cost and the seller of each offer are not verified.

#figure(placement: auto,
  [#show table: set text(size: 7.6pt)
  #show link: set text(size: 6.6pt)
  #table(
    columns: (2fr, .85fr, .5fr, .7fr, 2.3fr, .75fr, .8fr, 1.75fr),
    align: (left, right, right, left, left, right, left, left),
    inset: (x: 3.5pt, y: 3pt),
    table.header(table.hline(), [*Arm*], [*Ali\u{00AD}Express, \$*], [*Sold*], [*Read, UTC*], [*Address*], [*Other seller, \$*], [*Read*], [*Address*], table.hline(stroke: .5pt)),
    ..price-rows,
    table.hline(),
  )],
  caption: [Prices of complete arms. AliExpress: read in the search lists on 24 December 2026; the versions were not verified; "–": no number of sales shown. Other seller, 2026: manufacturer or reseller, in part without tax; AR4: parts cost. The scope of delivery may differ between the two columns, for example for the SO-101. The notes for each price are given in `aliexpress_arms.csv`. Run `20261224-053613_study-market`.],
) <tab:market>

*Price.* For all ten arms with a second price, the AliExpress offer was higher, by 1 to 92 %. The larger differences are not a like-for-like comparison: the SO-101 offer contains two assembled arms instead of a kit, the AR4 is compared with its parts cost, and the price of the PiPER excludes tax and gripper. For the arm under study, the offer was about 20 % above the price of the manufacturer (\$1,940 compared with \$1,619). No price advantage of the marketplace was therefore found for the arms examined.

*Offers with implausible prices.* Several offers named "FR5" cost \$1,095 to \$1,649, which is 21 to 32 % of the price of a reseller. The reason is not known; the price may refer to a component, a deposit or another version. Such offers were not used in this report, and they should not be used as evidence for a price of a cobot.

#figure(placement: auto,
  [#show table: set text(size: 7.8pt)
  #table(
    columns: (2.1fr, .65fr, .8fr, .7fr, .75fr, 1fr, 2fr, .8fr),
    align: (left, right, right, right, right, right, left, left),
    inset: (x: 3.5pt, y: 3pt),
    table.header(table.hline(), [*Arm*], [*Joints*], [*Payload, kg*], [*Reach, m*], [*Mass, kg*], [*Repeata\u{00AD}bility, mm*], [*Drives*], [*Case 1*], table.hline(stroke: .5pt)),
    ..cap-rows,
    table.hline(),
  )],
  caption: [Capability and hardware according to manufacturers and resellers, without gripper joint. "Case 1" means that the published values do not exclude an item of 2 kg with a gripper of 1 kg at 0.65 m. The definitions of payload and reach differ. The reBot B601-RS is rated for 2.5 kg at 70 % of its reach. "Not found" refers to the documents read.],
) <tab:marketcap>

*Capability.* Only for the two cobots, each with an own mass of more than 20 kg, do the published values not exclude case 1. The arms with hobby servos cost less than \$500, but carry 0.2 to 0.5 kg and, for the two with published values, repeat a position within 4 to 5 mm. They are suitable for education and for the collection of training data. Among the arms in @tab:marketcap with an own mass below 10 kg, the reBot B601-RS has the highest published payload.

#figure(placement: auto,
  [#show table: set text(size: 7.8pt)
  #table(
    columns: (2.1fr, 1.9fr, 1.2fr, 1fr, .8fr, 1fr),
    align: left,
    inset: (x: 3.5pt, y: 3pt),
    table.header(table.hline(), [*Arm*], [*Published design files*], [*Python library, licence*], [*ROS 2 package*], [*LeRobot*], [*Joint torque command*], table.hline(stroke: .5pt)),
    ..soft-rows,
    table.hline(),
  )],
  caption: [Software, read in the repositories on 24 December 2026. "LeRobot": a driver is contained in the main repository of this library for robot learning @lerobot2026. "Joint torque command": the library contains a function that transmits a torque or a torque with position and stiffness to each joint. The functions were found in the program code and were not tested.],
) <tab:marketsoft>

*Software.* All arms for which a library was read can be controlled from Python, so that this is no longer a distinguishing feature. Two differences are relevant for research. First, a joint torque command was found only for the reBot arms, the PiPER and the FR5. It is a precondition for compensating the weight of the arm and for compliant control. Second, only the reBot arms combine this command with published hardware files. For the spring and the motors proposed in this report, both are required, because the controller must account for the spring and the parts must be modified.

*Conclusion for the choice of the arm.* For the task alone, the FR5 is the suitable product among the arms examined. For the investigation of design changes, the reBot B601-RS remains the most suitable arm: it can be modified, it accepts torque commands, and it carries the highest load among the light arms offered there. (The BIG YAM carries more, @sec:why-arm, but its design files are not published.) Its limitation is unchanged, since it does not satisfy case 1 without modification.

== Strengths and limitations of all surveyed arms <sec:classes>

The case study explains the differences between classes on selected products. This section extends the analysis to all 69 arms. They are divided into seven classes by purpose and drive. For each arm, fixed rules convert the published values into strengths and limitations, so that the assessment does not depend on the opinion of the author. The result for every single arm is given in @tab:allarms in the appendix.

#figure(placement: auto,
  image("../figures/v8_classes.svg", width: 92%),
  caption: [Published payload and own mass of the arms for which both values are available. Filled symbols: stopping data were found. Shaded: own mass of 10 kg or less. Run `20261224-055728_study-classes`.],
) <fig:classes>

#figure(placement: auto,
  [#show table: set text(size: 7.8pt)
  #table(
    columns: (1.75fr, .5fr, .85fr, .85fr, .9fr, .95fr, 1.5fr, .8fr, .7fr, .75fr, .75fr),
    align: (left, right, right, right, right, right, right, right, right, right, right),
    inset: (x: 3pt, y: 3pt),
    table.header(table.hline(), [*Class*], [*Arms*], [*Pay\u{00AD}load, kg*], [*Reach, m*], [*Own mass, kg*], [*Payload / own mass*], [*Price, \$*], [*Case 1*], [*Stop data*], [*Dura\u{00AD}tion*], [*Open hard\u{00AD}ware*], table.hline(stroke: .5pt)),
    ..class-rows,
    table.hline(),
  )],
  caption: [Medians of the published values by class; the number of arms with a value is given in brackets. Price: lowest to highest, 1 EUR = \$1.07; for some open arms, the price is the cost of the parts. "Case 1": arms with 3 kg or more at 0.65 m or more. "Duration": the documents state for how long, or that continuously, a payload can be held. Run `20261224-055728_study-classes`.],
) <tab:armclasses>

@fig:classes shows all arms, and @tab:armclasses the medians of each class. Three findings follow.

*Finding 1: the requirement of case 1 separates heavy from light arms.* Of 34 arms with an own mass above 10 kg, 29 satisfy case 1 according to their published values. Of 23 arms of 10 kg or less with published payload and reach, only the BIG YAM does. This result depends on the assumed reach: at 0.60 m instead of 0.65 m, the OpenArm 2.0, the Galaxea A1X and the RealMan RM65 would be added. The lightest arm above 10 kg that satisfies case 1 is the xArm 6 with 12.5 kg.

*Finding 2: light arms are the more efficient structures, but the less documented products.* The median payload per own mass is 0.42 for the light research arms and 0.22 to 0.24 for the cobots. Stopping data were found for 12 of the 34 heavier arms, but only for one of the 25 lighter ones, the Meca500. Conversely, a duration for the payload was found only for light arms (four of 25) and for Blue, whose own mass is not published. The values range from one minute to continuous operation, so that the word "payload" describes different properties.

*Finding 3: no arm with open hardware satisfies case 1.* Published hardware files were found for ten arms. For six of them, payload and reach are published; none reaches 3 kg at 0.65 m.

@tab:swot summarizes the strengths and limitations of each class, their technical cause, and the options for this research.

#figure(placement: auto,
  [#show table: set text(size: 7.8pt)
  #table(
    columns: (1.05fr, 1.6fr, 1.85fr, 1.9fr),
    align: left,
    inset: (x: 3.5pt, y: 3.5pt),
    table.header(table.hline(), [*Class, examples*], [*Strength and cause*], [*Limitation and cause*], [*Option for this research*], table.hline(stroke: .5pt)),
    [*Conventional arms* \ LR Mate 200iD, VT6L, Meca500], [repeatability of 0.005 to 0.1 mm and high speed, due to stiff structures and high gear ratios; stopping data for 3 of 4], [safeguard required; lowest payload per own mass (0.13); closed design], [use their practice as a model: stopping distance stated as a function of load, speed and extension],
    [*Established cobots* \ UR, CRX, GoFa, Franka], [designed for operation near people, with certified safety functions (@sec:cases); 16 of 18 satisfy case 1; stopping data for 8 of 18], [own mass of 11 to 64 kg; prices from about \$19,600; closed design; no statement on the duration of the payload found], [reference for safety; use of the published stopping tables to verify the calculation method],
    [*Low-cost cobots* \ Fairino, JAKA, xArm, Lite 6], [best ratio of price to payload for a stationary workplace (FR5: 5 kg for about \$5,200)], [stopping data for 2 of 17; cobots with 5 kg weigh 12.5 kg or more; the models below 10 kg carry 0.25 to 2 kg], [economic reference: a new light arm must justify itself against the FR5 (@sec:why-arm)],
    [*Light research arms* \ PiPER, YAM, Gen3, RM65], [low own mass (median 4.5 kg); high payload per own mass (median 0.42); joint torque command found for the PiPER], [only 1 of 13 satisfies case 1; no stopping data; duration stated for 2 of 13; hardware closed], [next arms for testing whether the rules can be transferred, in particular BIG YAM],
    [*Open QDD arms* \ reBot, OpenArm, Blue, MEVION], [sensitive to contact, due to low gear ratios; design can be modified; \$1,599 to \$6,500], [motors become warm when holding a load; payload valid for minutes or in a part of the reach; no stopping data], [*object of this study*: distribute motors, gear ratios and springs joint by joint],
    [*Open stepper and servo arms* \ PAROL6, AR4, SO-101], [lowest price (from \$122); easily repaired; suitable for teaching and data collection], [payload of 0.5 to 1.9 kg; short reach (median 0.46 m); no joint torque command found for AR4 and SO-101], [not suitable for case 1; low-cost test bench for reachability and mounts],
    [*Humanoid arms* \ G1, H1-2, RAIPAL], [high payload per own mass (RAIPAL: 5 kg for 25 minutes with 8.9 kg)], [mostly part of an expensive robot; few data for the arm alone], [example of a measured thermal limit; the test method can be adopted],
    table.hline(),
  )],
  caption: [Strengths, limitations and options for this research by class. The options in the last column are proposals; only the row in bold is carried out in this report. Values from @tab:armclasses, `robots.csv` and @sec:cases.],
) <tab:swot>

*Consequence.* Three tasks follow for research with the means of this project. The first is _design_: an open light arm must be modified such that it satisfies case 1 without the own mass of a cobot (@sec:results). The second is _documentation_: payload with duration and stopping distance must be stated together, as in the data sheet proposed in @tab:sheet. The third is _transfer_: the design rules must be tested on a second light arm. The first task is treated here by calculation, the second is proposed, and the third remains open.

== Construction of the arms according to their design files <sec:cad>

The preceding sections compare published values. This section examines how the arms are built. For this purpose, the three-dimensional design files published by the manufacturers and projects were collected and measured. ABB offers STEP files without registration, and FANUC offers surface models under an open licence; for the KUKA KR 6, a surface model of the ROS-Industrial project was used, because the files of the manufacturer require an account. *The files of the closed arms show only the outer surface.* Wall thicknesses, gears and bearings can therefore be examined only for the open arms (reBot, OpenArm, SO-101, PAROL6). All sources are listed with address, version and checksum in `cad_sources.csv`.

*Mass per volume.* For six closed arms, the own mass was divided by the volume enclosed by the outer surface. The values range from 1.28 kg/L (LR Mate 200iD) to 1.72 kg/L (UR5e), compared with 2.7 kg/L for solid aluminium. Industrial and collaborative arms do not form separate groups. The range permits a first mass estimate from a sketch: an arm with an outer volume of 5 L can be expected to weigh 6 to 9 kg if it is built like these arms.

#figure(placement: auto,
  image("../figures/v9_sections.svg", width: 100%),
  caption: [Middle section of the upper arm at the same scale. Vertical: lifting direction; horizontal: axis of the shoulder joint. Closed arms: outer contour only. reBot: metal section of the two plates. Run `20261224-065707_study-cad`.],
) <fig:sections>

*Shape of the upper arm.* @fig:sections shows three types: round tubes (CRX-5iA, 97 mm; UR5e, 85 mm), a half-moon section that is deep in the lifting direction (GoFa, 132 × 61 mm), and boxes (LR Mate, IRB 1200, KR 6) that are only 98 to 105 mm deep in the lifting direction but 137 to 227 mm wide along the joint axis. All closed arms examined use a _closed outer contour_ of at least 61 mm in each direction. The reBot instead uses two separate plates of 3 × 40 mm.

*Distribution of mass.* In the reBot, motors account for 3.10 kg (46 % of the own mass) and metal parts for 2.33 kg (35 %). In one arm of the OpenArm 2.0, motors account for 3.80 kg (69 %) and the metal parts of the joints for only 0.65 kg (12 %). The difference follows from the construction: in the OpenArm, the motors are arranged in line and their housings carry the load, whereas in the reBot the motors are suspended between plates. The reach differs as well (0.754 m and 0.606 m), so that the comparison is not one of construction alone.

#figure(placement: auto,
  image("../figures/v9_rebot_plate.png", width: 52%),
  caption: [Upper arm of the reBot: two plates of 3 mm aluminium (orange), offset by 15 mm in the middle, and a printed box between them (green). Drawn from the design files of Seeed Studio (CERN-OHL-W-2.0).],
) <fig:plate>

*Stiffness of the links.* The plates of the reBot are offset by 15 mm in the middle (@fig:plate). In the offset region, the bending moment partly acts as a torsional moment on a thin strip. The effect was calculated with finite elements for the upper arm and the forearm (@tab:plates). All metal parts between the joints were taken from the design files and connected at their screws, including the two brackets and the cross piece at the elbow. According to the parts list, the box between the plates is printed in ABS with 30 % infill; it is held by four screws on each side near the ends. The values used up to version 8 were obtained from beam theory and assumed that both plates act as one straight beam.

#figure(
  table(
    columns: (2.7fr, 1fr, 1fr, 1fr, 1fr, 1.05fr),
    align: (left, right, right, right, right, right),
    table.header(table.hline(), [*Links*], [*Upper arm, mm*], [*Forearm, mm*], [*Both, mm*], [*Both, sideways, mm*], [*Both, links 30 % longer, mm*], table.hline(stroke: .5pt)),
    [Beam theory, one straight beam (up to version 8)], [0.85], [0.33], [1.2], [–], [–],
    [Present links, no box], [5.7], [2.4], [8.1], [12.9], [11.1],
    [*Present links, printed box on its screws*], [4.3], [1.8], [*6.1*], [8.3], [8.9],
    [Present links, solid box, fully bonded (limit)], [1.3], [0.63], [2.0], [1.5], [3.0],
    table.hline(stroke: .5pt),
    [Straight plates, nothing between them], [0.59], [0.37], [0.96], [1.4], [1.7],
    [*Straight plates, aluminium tube of 2 mm on the same screws*], [0.35], [0.24], [*0.59*], [0.38], [0.89],
    [Straight plates, tube of 3 mm], [0.32], [0.22], [0.54], [0.34], [0.80],
    table.hline(),
  ),
  caption: [Calculated static deflection at the tool with 2 kg and a horizontal, extended arm. "Sideways": the same force along the joint axis. Flexibility of motors, gears and bearings is not included. The modulus of the printed box (0.7 GPa) is assumed. Run `20261224-090623_study-links`.],
) <tab:plates>

The deflection of the baseline arm was therefore *underestimated by a factor of about 5* (1.7 to 7, depending on the effect of the box). The two limits differ because the design files do not show how firmly the box supports the surfaces of the plates. The forearm contributes about 30 %. The elbow brackets account for only 0.1 mm of this. Straight plates agree with beam theory in order of magnitude, so that the difference is due to the offset and not to the method.

*Consequences for this study.* Payload and thermal load are determined by torque and mass and are not affected. Reachability is not affected either, but the _accuracy_ at the target pose is. The deflection is static and can be compensated by the controller if it is known; the lower stiffness also reduces the natural frequency, which was not considered in the calculation of the stopping distance. For the links that are 30 % longer, the present construction would result in about 9 mm (3 to 11 mm). *The long mount therefore requires new links.*

*Closed links.* A replacement was designed for both links (@fig:closed). The plates are straight, and a rectangular aluminium tube of 40 × 59.5 × 2 mm takes the place of the printed box. Motors, brackets and screw positions remain unchanged. Three results follow from @tab:plates:

- *Most of the improvement in the lifting direction comes from the straight plates.* They reduce the deflection from 6.1 to 0.96 mm, and the arm becomes about 0.13 kg lighter, because the printed box is omitted.
- *The tube is required for lateral loads and long links.* It reduces the lateral deflection from 1.4 to 0.38 mm. It adds 0.14 kg compared with the present links, which reduces the payload by about 0.04 kg at full reach. For the long links, the values are 0.25 kg and 0.09 kg.
- *The screws are the weak point.* With 2 kg at rest, a screw transfers up to 132 N by friction, compared with about 350 N for a tightened M3 screw of class 8.8 and 250 N for a stainless screw (friction coefficient of the surfaces 0.15, assumed). At the peak torque of the elbow motor of 36 N m, the most heavily loaded screw would have to hold 491 N, and the connection would slip. Twice the number of screws reduces the force only to 378 N. The design therefore includes eight locating pins of 4 mm per tube, one beside each screw. Without any friction, a pin transfers at most 543 N (610 N for the long links), which causes a pressure of 68 MPa in the wall of the tube. Pins on the centre line of the plates would transfer almost no force, because the plates and the tube slide against each other mainly near their edges. Run `20261224-103648_study-tube-joint`.

#figure(placement: auto,
  grid(rows: 2, gutter: 6pt, image("../figures/v11_closed_links.png", width: 78%), image("../figures/v10_links.svg", width: 92%)),
  caption: [Top: closed links in the assembly of the reBot (grey); straight plates orange, aluminium tubes green. Bottom: calculated deflection of the tool. The black line shows the range between no box and a fully bonded box. STEP files: `research/closed-link`.],
) <fig:closed>

*Limitations of this design.* It has been neither manufactured nor tested. In the drawn pose, no collision with the remaining parts was found; as the new parts lie within the outline of the removed parts, none is expected in other poses, but this was not calculated. The handle, the covers and the lateral fillers of the maker no longer fit. Wiring through the tube must be examined. The screws of the tube engage in strips of 5 mm thickness inside the tube, because its 2 mm wall is too thin for a thread; strips and pins add 0.11 kg and reduce the payload at full reach by a further 0.03 kg. *The improvement for the complete arm is smaller than for the links*: if each joint had a stiffness of 3,000 N m/rad (assumed), the shoulder and elbow would contribute a further 5.3 mm, and the total would decrease from about 11 to 6 mm. The joint stiffness of the reBot is unknown and must be measured.

*Design rules.* Four rules result from the comparison: (1) use closed sections; (2) where plates are used, keep them straight or connect them at the offset; (3) let the motor housings carry load where possible; (4) support highly loaded joints on both sides. The first two are supported by the calculation, the last two by the comparison of designs only. The complete analysis is documented in `research/cad-lessons`, and a design guide with worked examples in `research/cookbook`.

== Screw joints and bearings of the baseline arm <sec:screws>

The preceding section showed that the screws may be the weak point of the links. This section examines the screw joints and bearings of the reBot. Numbers, sizes and positions of screws, pins and bearings were read from the design files of the manufacturer. The strength class of the screws, their tightening torque and the friction of the surfaces are not documented and were assumed.

*Suitability of the calculation program.* The strength check of the project (linear finite elements) was compared with known solutions. All 26 of its own tests pass. The highest stress at a hole deviates by 3 % with a plain mesh and by less than 1 % with a refined mesh; the expansion of a ring under internal pressure deviates by less than 1 %. For the strength of single parts, the program is therefore suitable. It joins parts as if they were glued. Screw preload, opening and sliding cannot be represented, and a bearing seat is held on its entire circumference, whereas a real bearing only pushes. For a flange under a tilting moment of 32 N m, the glued model gives less than half of the rotation of the screwed model.

A second program was therefore written for this section (`tools/fea_joint.py`). It includes contact without tension, Coulomb friction, preloaded screws and pins. It was checked with three known results: the balance of forces of a preloaded joint is satisfied exactly; the pressure below a ball agrees with the theory of Hertz within 1 % (the contact radius is 8 % too small on the coarse mesh used); and a flange slides at a torque 0 to 17 % above the value of the simple formula $T = n mu F_V r$. A finer mesh changes the rotation at 30 N m by 1 %.

#figure(
  image("../figures/v11_joints.svg", width: 100%),
  caption: [Left: force on the most heavily loaded screw divided by the force that friction can hold; above 1, this screw slips. Stainless screws (A2-70), friction coefficient of the surfaces 0.15. Right: rotation of the bracket on the shoulder motor. Run `20261224-100922_study-joints`.],
) <fig:screws>

*Screw joints.* The loads were obtained from 20,000 random poses with 2 kg at the gripper, at rest and in motion.

- *The joint between the elbow bracket and the forearm plate is the weakest* (@fig:screws). On the motor side, four M3 screws without pins transfer practically the entire elbow torque. The four screws on the other side transfer about one tenth of this, because that bracket turns freely in its bearing. With stainless screws, the most heavily loaded screw reaches its friction limit with 2 kg at rest (1.16), and the average of the four screws reaches 0.88. At the peak torque of the motor, the joint slides even with screws of class 8.8 (average 1.27).
- *Sliding does not mean fracture.* The screws then carry the load by shear, for which they are strong enough. However, the holes are 0.2 mm larger than the screws, so that the forearm can shift by about 0.1 mm in each direction. At the tool, about 0.5 m away, this corresponds to 0.6 mm if the other bracket guides the forearm firmly (lever of 84 mm to the joint axis), and to about 3 mm if it does not (screw circle with a radius of 15 mm). Repeated sliding also loosens screws. The assembly guide of the manufacturer itself warns that the screws may loosen in long operation.
- *The thread in the plate limits the tightening torque.* The plate is 3 mm thick. The thread strips at about 3.0 kN (calculated with a handbook value), and a screw of class 8.8 is preloaded with 2.3 kN. Considerably stronger tightening is not possible.
- *The faces of the shoulder and elbow motors are adequately designed.* Six M4 screws alone would reach 1.17 of their friction limit at peak torque with stainless screws. Three tight dowel pins of 4 mm prevent sliding. In the model, each pin transfers 0.17 kN. Pins with a play of 0.02 mm had no effect up to this torque.
- *The remaining joints examined hold with a margin.* The screws between shoulder motor and plates use 0.41 and those of the wrist motor 0.70 of the friction limit at peak torque.

*Remedy.* Two dowel pins of 4 mm between the elbow bracket and the plate on the motor side are sufficient by estimate: if they carried the entire force alone, the pressure in the hole would be about 100 MPa, half of the yield strength of the plate. The forearm plate of the closed links (`research/closed-link`) contains the pilot holes: two pins of 4 × 10 mm, 34.9 mm apart, which the cross piece and the cover hold in place. With them, the pressure is 104 MPa. A bonded joint is an alternative.

*Bearings.* The small ball bearings opposite the motors (type 6803) carry at most 0.24 kN. The static safety is at least 6, and the calculated life exceeds one million hours even if the highest load acted continuously. *Their load capacity is not a limitation.* Their play is more relevant: 18 µm, the upper limit of the normal class, allow the arm to tilt sideways by about 0.2 mm at the tool.

*The base joint is the open question.* The mass of the extended arm and the load produce a tilting moment of up to 32 N m at rest and 39 N m in motion. This moment is not a motor torque and is therefore not visible in the motor data. The flat needle bearing (AXK5578) below the rotating base is loaded to less than 1 % of its capacity, but it can only push. The weight of the arm holds the bearing closed only up to about 3 N m. The remainder must be carried by the bearing inside the motor: either as a tilting moment or, if this bearing yields to tilting, as a pull of up to 0.9 kN at rest and 1.1 kN in motion. *No permitted value of the manufacturer was found for this load.* A figure of 735 N was found in a search result from a user forum; the page could not be opened, so that the value is unconfirmed. The wrist joints 5 and 6 are also supported only by the motor bearing, with up to 4.8 N m at rest.

*Limitations.* The motor faces were modelled as flat aluminium discs; the actual material and the interior of the motors are unknown. The strength of the screws under alternating load was not calculated. A friction coefficient of 0.10 instead of 0.15 increases all values in @fig:screws by one half. No joint was tested. A simple test is described as T0c in @tab:tests.

== Evaluation of five open arms with the analysis tools <sec:open>

The preceding sections examined the reBot in detail. This section applies the same tools to five open arms and derives for each arm its strengths, weaknesses, working limits and the most effective improvement. The arms are the reBot B601-RS, the OpenArm 2.0, the PAROL6, the SO-101 and, as a new case, the Faze4. *All results are calculated from published models, parts lists and design files. No arm was measured.*

*The Faze4.* This is a printed arm with six joints and stepper motors @faze4. Five of its joints use cycloidal gearboxes that the builder prints and assembles; the shoulder ratio is 27:1. The project states a mass of 14 to 15 kg and a cost of \$1,000 to \$1,500. Print files, a parts list, an assembly guide and a robot model are available under an open hardware licence. Editable files of all parts are offered in the shop of the project; their price could not be read. No payload was found in the project files examined, so that the arm is not included in the statistics of @tab:armclasses. Three results are specific to this arm:

- *The robot model is too light.* Its masses add up to 9.1 kg. Scaled uniformly to 14.5 kg, the torque of its own weight at the shoulder rises from 12.6 to 20.0 N m. A simulation with the published model therefore overestimates the payload.
- *The parts list is incomplete.* The quantities of all steps of the assembly guide were added up. Of 32 types of screws, nuts and bearings, 25 agree with the list. The list contains 40 bearings of 3 × 10 × 4 mm, whereas the guide uses 64. Motor drivers, controller, power supplies, wiring and an emergency stop are not listed.
- *The shoulder gearbox is built with half of its pins.* Its disc has 27 lobes, which requires 28 pins, of which 14 are present. At the full holding torque of the motor (76 N m at the joint, without losses), the calculated force on a pin is 327 N instead of 157 N. The bearings that serve as rollers can carry about 268 N per disc at rest.

*Method.* For each arm, the largest load was calculated as a function of the horizontal distance from the shoulder axis, in the least favourable of the sampled poses. Two limits are distinguished: the _rated_ torque, which can be held continuously, and the _peak_ torque, which is available for seconds. The first four arms agree with an earlier, separate calculation within 0.05 kg. For the Faze4, the motor currents of its wiring guide were used. Its gear efficiency is unknown and was assumed to be 0.65, a value measured on another printed cycloidal gearbox @cychow.

#figure(placement: auto,
  image("../figures/v12_limits.svg", width: 100%),
  caption: [Largest load at the tool against distance, at rest and in the least favourable pose. Star: required load in case 1 (item of 2 kg and gripper of 1 kg at 0.65 m). The mass of the gripper is contained in the models of the reBot and the SO-101. Faze4 scaled to 14.5 kg. Run `20261224-130157_arm-limits`.],
) <fig:limits>

*Result.* No arm holds the required load of case 1 continuously (@fig:limits). Only the reBot reaches it at 0.65 m for seconds (3.3 kg). At 70 % of its reach, the reBot cannot remain within its rated torque in every pose, even without a load. The OpenArm has the highest continuous payload (1.4 to 1.5 kg) and shows almost no decrease with distance, because wrist and elbow joints limit it and not the shoulder.

#figure(placement: auto,
  [#show table: set text(size: 7.9pt)
  #table(
    columns: (1.55fr, 1fr, 1fr, 1fr, 1fr, 1fr),
    align: (left, right, right, right, right, right),
    inset: (x: 3.5pt, y: 3.2pt),
    table.header(table.hline(), [*Working limit*], [*reBot B601-RS*], [*OpenArm 2.0*], [*Faze4*], [*PAROL6*], [*SO-101, 12 V*], table.hline(stroke: .5pt)),
    [Reach from the shoulder axis, m], [0.77], [0.61], [0.62], [0.41], [0.41],
    [Stated payload, kg], [2.5 at 70 % of the reach], [4.1 for 1 min], [not found], [0.5 to 1], [0.5],
    [Continuous load, 70 % of the reach, kg], [0], [1.5], [0.7], [0.45], [0.07],
    [Continuous load, full reach, kg], [0], [1.4], [0.5], [0.28], [0.03],
    [Load for seconds, 70 % / full reach, kg], [4.1 / 2.8], [4.1 / 4.0], [1.9 / 1.4], [1.1 / 0.7], [0.75 / 0.5],
    [Share of time the stated payload may be held], [16 to 21 %], [18 %], [–], [79 % (0.5 kg)], [12 %],
    [Temperature range stated], [−20 to 50 °C], [not found], [not found], [not found], [not found],
    [Protection class, stopping data], [not found], [not found], [not found], [not found], [not found],
    [Brake in the parts list], [no], [no], [no], [no], [no],
    [Emergency stop in the parts list], [no], [no], [no], [yes], [no],
    table.hline(),
  )],
  caption: [Working limits of five open arms. The loads are calculated for the least favourable pose at rest. "Share of time": squared ratio of rated to required torque, at the condition of the stated payload (reBot: 70 % of the reach, least favourable to median pose; others: full reach). It assumes that the heat is averaged over minutes and that the motor is cooled as in its data sheet. For the PAROL6, it is a guide value only, because the current of a stepper motor does not follow the load. The SO-101 with 7.4 V holds half as much for seconds (0.26 kg at full reach) and nothing continuously. "Not found" does not mean that the value does not exist.],
) <tab:limits>

@tab:openeval combines these limits with the findings on construction, parts lists and reports of builders.

#figure(placement: auto,
  [#show table: set text(size: 7.7pt)
  #table(
    columns: (.72fr, 1.6fr, 1.95fr, 1.6fr),
    align: left,
    inset: (x: 3.5pt, y: 3.5pt),
    table.header(table.hline(), [*Arm*], [*Strengths*], [*Weaknesses*], [*Suitable and unsuitable use*], table.hline(stroke: .5pt)),
    [*reBot B601-RS*], [longest reach; highest load for seconds; low gear ratios, sensitive to contact; metal links; complete design files], [motors overloaded in continuous holding; offset plates (about 6 mm deflection with 2 kg); elbow screws without pins; tilting moment at the base without a permitted value; falls without power (report of a user); cable at the elbow without a guide], [suitable: research, short lifts with pauses in a folded pose. Unsuitable: holding loads, continuous operation],
    [*OpenArm 2.0*], [best continuous load; motor housings carry the load; torque reserve evenly distributed; payload stated with duration], [short reach; stated payload valid for one minute only; plugs can come loose (report of a user); no power supply, wiring or emergency stop in the parts list], [suitable: two-arm handling and data collection up to about 1.4 kg. Unsuitable: distances above 0.6 m],
    [*Faze4*], [cables inside the arm; replaceable printed gearboxes; bearings on both sides of the large joints; moderate cost], [heaviest arm with a small load (payload per own mass about 0.03 continuously); model and parts list incorrect; almost 1,000 parts; efficiency and play not measured; no torque measurement found], [suitable: teaching of gearbox design, slow movements of up to 0.5 kg. Unsuitable: fast work, contact tasks, mobile use],
    [*PAROL6*], [holds its lower stated payload almost everywhere for a long time; only list with an emergency stop; low gearbox play (0.7 mm at the tool, calculated)], [short reach; own weight causes three quarters of the shoulder torque; pneumatic gripper holds only 0.17 to 0.35 kg by the rule of its manufacturer; stepper motors can lose steps without notice], [suitable: light laboratory work with parts of up to about 0.3 kg. Unsuitable: 1 kg at full reach],
    [*SO-101*], [lowest cost (\$122); 17 lines in the parts list; large user community], [play of about 1° per joint (3.4 mm at the tool, calculated); motors overloaded by the stated payload; loose fits depend on the printer], [suitable: learning, demonstrations with objects of about 0.1 kg. Unsuitable: precise or continuous work],
    table.hline(),
  )],
  caption: [Strengths, weaknesses and use of the five arms. The first two columns summarize results of @sec:cad, @sec:screws, @tab:limits and the runs `20261224-110118`, `20261224-115317` and `20261224-120543`. The last column is an assessment by the authors.],
) <tab:openeval>

*Possible improvements.* Three uniform changes were applied to every model (@tab:whatif): a spring that carries 80 % of the weight torque at the shoulder, a wrist including gripper that is 30 % lighter, and a limiting joint with 50 % more torque. The spring is an ideal case, because a real spring matches the weight only approximately. The additional mass of stronger motors was not considered.

#figure(placement: auto,
  [#show table: set text(size: 8pt)
  #table(
    columns: (1.5fr, 1fr, 1.15fr, 1.15fr, 1.15fr),
    align: (left, right, right, right, right),
    inset: (x: 3.5pt, y: 3.2pt),
    table.header(table.hline(), [*Arm*], [*Present*], [*Shoulder spring*], [*Wrist 30 % lighter*], [*Limiting joint +50 %*], table.hline(stroke: .5pt)),
    [reBot B601-RS], [0 / 2.76], [*0.72 / 4.26*], [0 / 3.19], [0.16 / 4.26],
    [OpenArm 2.0], [1.42 / 4.01], [1.42 / 4.01], [*1.67 / 4.07*], [1.42 / 4.02],
    [Faze4], [0.48 / 1.42], [*1.32 / 1.88*], [0.88 / 1.82], [*1.32 / 1.88*],
    [PAROL6], [0.28 / 0.72], [*0.87 / 1.30*], [0.58 / 1.02], [*0.87 / 1.30*],
    [SO-101, 12 V], [0.03 / 0.52], [*0.18* / 0.69], [0.07 / 0.56], [0.15 / *0.86*],
    table.hline(),
  )],
  caption: [Load at full reach in kg, continuous / for seconds, after one change. Bold: largest gain. Run `20261224-130157_arm-limits`.],
) <tab:whatif>

The most effective change differs between the arms:

- *reBot:* a shoulder spring. It also provides continuous payload, which a stronger shoulder motor hardly does. Closed links (6.1 to 0.59 mm) and two pins at the elbow remove the mechanical weaknesses (@sec:cad, @sec:screws). This agrees with the selection in @sec:results, which was obtained with a different calculation.
- *OpenArm:* no single motor. Several joints reach their limits at nearly the same load, so that one stronger motor yields 0.01 kg. A lighter wrist or gripper yields 0.25 kg. Locked plugs and a complete parts list require little effort.
- *Faze4:* first the motor currents. The wiring guide operates the shoulder motor at 2.7 A, although 4 A are stated for it, and the elbow motor at 2.2 A instead of 2.8 A. With the full currents, the calculated load at full reach rises from 0.5 to 1.9 kg continuously and from 1.4 to 2.6 kg for seconds. The additional heat acts on printed PETG housings and must be measured first. The force on a gearbox pin would then be about 180 N at the shoulder, below the limit of 268 N but with little reserve; all 28 pins would halve it.
- *PAROL6:* a lighter wrist or a balanced shoulder, and a gripper whose jaws enclose the part. At 70 % of the reach, the lighter wrist is as effective as the spring for the continuous load (0.45 to 0.88 kg).
- *SO-101:* the version with 12 V servos, which doubles the load for seconds. Precision is limited by play: in recordings of 280 arms evaluated by a company, the spread of the median arm was 3.6 mm if targets were approached from one side, and 9.2 mm from any side @soplay. A program that always approaches from the same side therefore costs nothing.

*Common pattern.* Four observations apply to all or most of the arms. (1) For four of the five arms, balancing the own weight is among the most effective measures at full reach; for the OpenArm it has no effect. (2) No arm has a brake in its parts list, and stopping data were found for none. (3) Of four stated payloads, only that of the OpenArm includes a duration. (4) Published models and lists must be checked before use: differences were found in all three arms for which a list could be compared with a second source (reBot, OpenArm, Faze4).

*Limitations.* The loads apply at rest; acceleration reduces them. The rated torque of the SO-101 servos and the losses of the PAROL6 and Faze4 gearboxes are assumptions, and the additional mass of the Faze4 was distributed uniformly. With the unscaled model, its continuous load at full reach would be 1.7 instead of 0.5 kg; weighing the arm is therefore the first test. The rating of the Faze4 applies only within the torque curve of its motors, which was not considered. The assessment covers no reliability or safety approval.

== Need for further research after decades of development <sec:need>

The case study raises an obvious question: why is further research required, if robot arms have been developed for decades and many types are available? For a large part of the requirements, it is not required. Precision, speed, protection against dust, certified contact stops and documented stopping behaviour are available on the market. This report does not claim an improvement in any of these.

The need arises because no class combines all required properties, and because the knowledge needed to combine them is not public. @tab:need states each remaining limitation with its evidence.

#figure(placement: auto,
  [#show table: set text(size: 8.3pt)
  #table(
    columns: (1.25fr, 1.75fr, 1.75fr, 1.15fr),
    table.header(table.hline(), [*Limitation*], [*Available solution*], [*Remaining question*], [*Treatment in this report*], table.hline(stroke: .5pt)),
    [Low mass _and_ continuous operation], [cobots of 20 kg or more; Kinova Gen3 with 8.2 kg, 2 kg continuous payload and a price of 28,750 EUR], [which motors, gear ratios and springs allow continuous work with a light, low-cost arm?], [@sec:results],
    [Low mass _and_ known stopping distance], [heavier arms with published tables; among light arms only the Meca500 with 0.5 kg], [which design variables determine the stopping distance of a light arm?], [@sec:stop],
    [Low gear ratio: sensitive, but warm], [more gear ratio, or force sensors], [at which joint does a higher ratio help, and what does it cost in sensitivity?], [@sec:results],
    [Vague definition of payload], [manufacturer-specific definitions], [a definition with pose, duration and temperature], [@sec:case, requirements R1 to R6],
    [Price determined by the motors], [motors costing \$9 to \$600], [which joint needs which motor, so that no unnecessary torque is purchased?], [@sec:bom, @sec:pairs],
    [Closed designs], [open arms without test data], [design rules that others can verify and reuse], [open data and scripts, @sec:register],
    [Integration, programming, changeover], [suppliers and integrators], [often the largest barrier for small enterprises], [*not treated*],
    table.hline(),
  )],
  caption: [Remaining limitations of existing arms and their treatment in this report.],
) <tab:need>

Independent evidence supports two of these points. In interviews with European robot manufacturers, integrators and users, inflexibility was a common theme of all interviews, and one manufacturer stated that measures such as payload and sensitivity are vaguely and inconsistently defined for lightweight arms @sanneman2020. The same study also reports that lightweight arms can still be hazardous despite their limited payload. Low mass is therefore not a substitute for a known stopping distance.

Three objections must be considered:

- _"The gap concerns documentation and not technology."_ This is partly correct. A manufacturer could close the first two rows of @tab:need by publishing two tables. The calculation in @sec:results indicates, however, that the arm under study would not satisfy the requirements even with complete documentation; its design must be modified.
- _"A cobot can be used instead."_ For a stationary workplace this is often the better solution (@sec:why-arm).
- _"Continuous payload is not stated for established arms either."_ This is correct for the documents examined here. The manual of the CRX warns that motion programs may overheat the robot even within its specification, and refers to a simulation program of the manufacturer for the evaluation @crxmanual. For the open arms, no comparable tool was found.

The contribution of further research is thus limited but specific: _not a better robot arm in general, but verifiable design rules for one class of arms whose behaviour in continuous operation is at present undocumented._

== Justification of the arm under study <sec:why-arm>

Given that a cobot with a payload of 5 kg is available for 4,900 euros, the investigation of a lighter arm requires justification. @tab:rivals compares the arm under study with the two low-cost arms that satisfy the requirement for items of up to 2 kg.

#figure(placement: auto,
  table(
    columns: (1.5fr, 1.4fr, 1.4fr, 1.4fr),
    table.header(table.hline(), [], [*Fairino FR5*], [*BIG YAM*], [*reBot B601-RS*], table.hline(stroke: .5pt)),
    [Price], [4,900 EUR (distributor)], [4,999 USD], [1,799 USD],
    [Payload; own mass], [5 kg; 22 kg], [4 kg; 5.3 kg], [2.5 kg; 6.7 kg],
    [Reach], [0.92 m], [1.06 m], [0.75 m with gripper],
    [Stopping data], [published], [not found], [not found],
    [Open design files], [no], [no], [yes],
    table.hline(),
  ),
  caption: [Two low-cost arms that satisfy the requirement for items of up to 2 kg, compared with the arm under study. Published values @fr5price @seeed2026; `robots.csv`.],
) <tab:rivals>

If the only objective is to handle 2 kg close to a person, the FR5 is at present the more suitable choice. Three arguments support the study of a lightweight arm, although none of them is conclusive on its own:

- *Mass.* A lightweight arm can be relocated easily and has a lower moving mass in the event of a collision. The value of this property to users is not documented and will be examined in the planned workplace visits (@sec:field).
- *Price.* The price difference is about 3,000. However, the arm accounts for only about one third of the system cost.
- *Open design.* All lengths, motors and gear ratios are accessible and can be modified. The arm is therefore suitable as an _object of study_, and the findings are intended to be transferable to other lightweight arms.

High contact sensitivity, a further common argument for lightweight arms, does not apply here, because the modifications examined in this report reduce it. The motivation of this work is therefore primarily scientific: *which properties must a lightweight arm have so that continuous operation and a known stopping distance can be demonstrated?*

#endbox[Many arms are available for light work. Of 34 arms above 10 kg, 29 satisfy case 1 according to published values; of 23 lighter arms, only one does, and none of the open arms. Conventional arms are fast and precise but require a safeguard; collaborative arms are certified for operation near people, but those examined weigh 20 to 25 kg for a payload of 5 kg; light open arms are inexpensive and sensitive, but undocumented in continuous operation. At least one low-cost cobot has published stopping data. Motors account for about 70 % of the parts cost of the arm under study. Of eleven arms offered on AliExpress, two cobots are not excluded for case 1, and only the reBot arms combine torque commands with published hardware files. The design files show closed link sections in all closed arms, but two offset plates in the reBot, whose deflection was underestimated in earlier versions of this report; straight plates with a tube reduce it from about 6 to 0.6 mm (@sec:cad). Of five open arms evaluated with the same tools, none holds the load of case 1 continuously; balancing the shoulder is among the most effective improvements at full reach for four of them (@sec:open). No _lightweight_ arm with documented continuous payload and stopping distance was found, and no low-cost arm with a payload of 6 kg.][Runs `20261224-013819_study-robot-match`, `20261224-055812_study-case-arms`, `20261224-032251_study-prices`, `20261224-053613_study-market`, `20261224-055728_study-classes` and `20261224-130157_arm-limits`, reproducible with `python tools/study_match.py`, `study_case_arms.py`, `study_prices.py`, `study_market.py`, `study_classes.py` and `study_arm_limits.py`. A single arm of 10 kg or less with both published values would close the first gap.][The motivation for a lightweight arm, and an arm with openly available design data.]
