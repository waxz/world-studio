// Build: typst compile --root .. main.typ cookbook.pdf
#import "lib.typ": *
#set document(title: "Robot Arm Design Cookbook")
#set page(paper: "a4", margin: (x: 2.3cm, y: 2.1cm), numbering: "1", number-align: center)
#set text(font: "New Computer Modern", size: 10.5pt, lang: "en")
#set par(justify: true, leading: 0.62em, spacing: 0.95em)
#set heading(numbering: "1.1")
#show heading.where(level: 1): it => { v(.9em); text(size: 15pt, it); v(0.3em) }
#show heading.where(level: 2): it => { v(0.5em); text(size: 12pt, it); v(0.1em) }
#show link: set text(fill: rgb("#1a4f8b"))
#show figure.caption: set text(size: 9pt)
#show figure.where(kind: table): set figure.caption(position: top)
#show figure.where(kind: table): set block(breakable: false)
#set table.cell(breakable: false)
#set table(stroke: none, inset: (x: 4pt, y: 3.6pt), align: left)
#show table: set text(size: 8.8pt)
#show table: set par(justify: false)
#show regex(" %"): "\u{00A0}%"
#let H(..c) = table.header(table.hline(), ..c.pos().map(x => strong(x)), table.hline(stroke: .5pt))
#let end = table.hline()

#align(center)[#set par(justify: false)
  #v(1em)
  #text(size: 20pt, weight: "bold")[Robot Arm Design Cookbook]
  #v(.2em)
  #text(size: 12pt)[Materials, manufacture and assembly, from the first arm to doctoral research]
  #v(.1em)
  Version 5, 24 December 2026]
#v(.6em)

*What this book does.* It shows how to design a small robot arm step by step: what it must carry, which motors it needs, which material and process suit each part, how the parts are joined, in which order they are assembled, and how the finished arm is tested. One example arm runs through all chapters. It carries *1 kg at a distance of 0.5 m*. All its numbers were calculated by one program and can be repeated (@sec:repro).

*How to read it.* Every section carries a level. Each level builds on the one before.

#table(columns: (auto, 1.2fr, 1.5fr, 1.3fr), H([Level], [You know], [You learn], [Read]),
  [#lv("B")], [school physics: force, weight, lever], [to plan, build and test a simple arm safely], [@sec:start to @sec:need, then @sec:asm and @sec:test],
  [#lv("E")], [statics, strength of materials, CAD], [to size links, screws and bearings, and to choose material and process], [@sec:need to @sec:test, @sec:case],
  [#lv("A")], [vibration, finite elements, statistics], [to find what limits precision, and to remove it], [@sec:tol and @sec:adv],
  [#lv("P")], [optimization, identification, literature work], [to turn design questions into research that can be tested], [@sec:phd],
  end)

*How sure is a statement?* Numbers in square brackets are sources, listed at the end. "Calculated" means calculated here for the example arm. "Assumed" means a value was chosen without a source. "Rule of thumb" means common practice that you must check for your case. *The example arm has not been built.*

#outline(depth: 1, indent: auto)

= The recipe on one page <sec:recipe>

#recipe[
#set enum(spacing: .7em)
+ *Write down the task.* Load, distance, speed, precision, hours per day, people nearby. → one table with numbers
+ *Draw the arm as lines.* Joints as points, links as lines. Check that the tool reaches every place, with the right direction.
+ *Estimate the masses,* then the torque at each joint, with the arm stretched out level.
+ *Choose motors and gears* from the wrist to the shoulder, because each motor is a load for the joints below it.
+ *Repeat steps 3 and 4* until the masses no longer change.
+ *Choose the shape of the links.* Closed and as large in diameter as the space allows.
+ *Choose material and process together* for each part.
+ *Design the joints:* bearings first, then shafts and seats, then screws, then cables.
+ *Plan everything around the arm:* gripper, power, wiring, boards, reference switches, emergency stop, fixing to the table (@sec:around).
+ *Set tolerances* only where they matter for the tool.
+ *Write the parts list and plan the assembly* before the drawings are released. Every part of the CAD model stands in the list, with its number. Every screw must be reachable with a tool.
+ *Build one joint first.* Measure torque, temperature, play and stiffness.
+ *Build the arm, measure it, and compare* with the calculation.
]

*The most common mistake* is to start at step 6, with a good-looking CAD model. Steps 1 to 5 fit on one sheet of paper and decide most of the result.

= Start here: what an arm is <sec:start>
#lv("B")

#figure(image("figures/anatomy.svg", width: 82%), caption: [The parts of a robot arm. The horizontal distance from a joint to a weight is the lever arm of that weight.]) <fig:anatomy>

An arm is a chain of *links* (stiff parts) and *joints* (parts that turn). Each joint contains a motor, usually a gear, bearings, and a sensor that measures the angle. Six joints let the tool reach a place from any direction. Three or four joints are enough for many tasks, and a much better start.

#table(columns: (auto, 1fr), H([Word], [Meaning]),
  [Torque], [turning force: force times lever arm. Unit: newton metre (N m). Holding 1 kg at 0.1 m takes about 1 N m],
  [Gear ratio], [how many turns the motor makes for one turn of the joint. A high ratio gives more torque and less speed],
  [Stiffness], [how little a part gives way under a load. *Not the same as strength*],
  [Strength], [how much load a part takes before it bends for good or breaks],
  [Play (backlash)], [free movement when the direction changes],
  [Repeatability], [how well the arm returns to the same place],
  [Accuracy], [how close the arm comes to the place you asked for],
  [Payload], [the mass the arm may carry, *including the gripper*. Ask: at which distance, and for how long?],
  end)

#hand[the most important calculation][An arm holds a load of 1 kg and a gripper of 0.3 kg at 0.5 m from the shoulder. The weight is $1.3 dot 9.81 = 12.8$ N. The torque at the shoulder is $12.8 dot 0.5 = 6.4$ N m. *This is only the load.* The arm's own weight comes on top. It about doubles the torque of the example arm (@sec:torque). In published open arms with their stated payload, the factor lies between 1.4 and 3.9 (@sec:case).]

== A first project
#lv("B")

Do not begin with six joints. Build in this order:

+ *One joint.* A motor on a board, a stick of 0.2 m, a weight of 0.2 kg. Learn to move it, stop it and measure its temperature.
+ *Two joints.* Shoulder and elbow in one plane. Learn how the second motor loads the first one.
+ *An open design.* Build a published arm, for example the SO-101 or the PAROL6. Their files are free, and others have solved the first problems.
+ *One change.* Change one link of that arm, predict the effect, and measure it. This is already how engineers work.

#recipe[*Safety from the first day.*
- An arm without brakes *falls* when the power fails. Put a soft stop below it.
- Keep fingers out of joints and gears. Tie back hair and loose sleeves.
- Have a switch that cuts the motor power, within reach but outside the arm's range.
- First runs: low speed, low torque limit, nobody within reach.
- Motors and drivers get hot. Batteries need a fuse.
- A home-built arm must not work next to people. The rules for that are in ISO 10218, which was revised in 2025 and now includes the former rules for collaborative use #c("iso10218").]

= From the task to torque and motors <sec:need>

== Write the task down
#lv("B", "E")

#figure(table(columns: (auto, 1fr, 1.4fr), H([Question], [Example arm], [Why it matters]),
  [What is carried?], [1 kg load + 0.3 kg gripper], [sets the torque],
  [Where?], [0.5 m from the shoulder, any height], [sets the lengths],
  [Tool direction?], [pointing down for picking], [often reduces the usable reach strongly],
  [How precise?], [error below 2 mm, repeat within 0.2 mm], [sets stiffness and tolerances],
  [How fast?], [tool 1 m/s, joints accelerate at 8 rad/s²], [adds torque],
  [How long?], [all day], [heat decides, not peak torque],
  [Who is near?], [nobody during a run], [sets the safety concept],
  end), caption: [The task of the example arm. All values are chosen for this book.]) <tab:task>

== Torque with the arm's own weight <sec:torque>
#lv("B", "E")

Put the arm in its worst pose: stretched out and level. Each mass $m_i$ at the horizontal distance $r_i$ loads the shoulder:

$ tau_"hold" = g sum_i m_i r_i, quad quad tau_"move" = tau_"hold" + alpha sum_i m_i r_i^2 $

Here $g = 9.81$ m/s² and $alpha$ is the angular acceleration of the joint.

#figure(table(columns: (1.6fr, auto, auto, auto), align: (left, right, right, right), H([Part], [Mass, kg], [Distance, m], [Torque, N m]),
  [Upper-arm tube], [0.20], [0.125], [0.25], [Elbow motor and bracket], [0.41], [0.250], [1.01], [Forearm tube], [0.12], [0.335], [0.39],
  [Three wrist motors and bracket], [1.03], [0.420], [4.24], [Load and gripper], [1.30], [0.500], [6.38], table.hline(stroke: .5pt), [*Sum: hold still*], [3.06], [], [*12.3*], [*With 8 rad/s²*], [], [], [*16.7*], end),
  caption: [Shoulder torque of the example arm. Lengths: 0.25 m, 0.17 m, and 0.08 m from the wrist to the load. Brackets of 0.10 kg per place are assumed.]) <tab:torque>

*Read the table twice.* The load is only half of the torque. The three wrist motors cost 4.2 N m, more than all other parts of the arm together. Saving mass at the wrist is worth far more than saving it at the shoulder. Five published models confirm this: wrist and gripper cause 60 to 70 % of the own weight's torque (@sec:case).

== Choosing the motor
#lv("E")

A motor has two torque limits. *Peak torque* is available for seconds. *Rated torque* is available without end, if the motor can give off its heat. Check both:

$ tau_"peak" >= 1.3 dot tau_"move", quad quad tau_"rated" >= tau_"rms" = sqrt(1/T integral_0^T tau^2 dif t) $

*Rated torque needs a heat path.* The maker of the RS06 states its 11 N m for a motor on an aluminium plate of 200 × 200 mm #c("rs06"). A motor inside a printed housing has no such plate and must be loaded less. Copper loss grows with the square of the current: twice the torque means four times the heat, or more.

The factor 1.3 is a reserve for friction and mistakes (rule of thumb). The effective torque $tau_"rms"$ follows from one full work cycle of duration $T$. For the example, 70 % of the stretched holding torque is assumed: 8.6 N m at the shoulder and 3.5 N m at the elbow.

#figure(table(columns: (1.5fr, auto, auto, auto, 1fr, 1fr), align: (left, right, right, right, left, left), H([Motor with gear], [Peak], [Rated], [Mass], [Elbow (5.9 / 3.5 N m)], [Shoulder (16.7 / 8.6 N m)]),
  [DM-J4310, 10:1], [7], [3], [0.30], [too weak], [too weak],
  [RS00, 10:1], [14], [5], [0.31], [*fits, lightest*], [too weak],
  [DM-J4340P, 40:1], [27], [9], [0.38], [fits], [*fits, lightest*; rated reserve only 5 %],
  [AKE80-8, 8:1], [30], [12], [0.57], [fits], [fits, rated reserve 40 %],
  [RS06, 9:1], [36], [11], [0.62], [fits], [fits, rated reserve 28 %],
  [DM-J8009P, 9:1], [40], [20], [0.93], [fits], [fits, reserve 133 %],
  end), caption: [Six motors for two joints (N m, kg). Motor values from the makers. In brackets: moving and lasting torque.]) <tab:motors>

*Read a payload with its time.* A payload without a time and a distance says little. The payloads that makers of open arms state lie far above what their motors hold at rated torque (@fig:open). If your arm must hold a load all day, size it by rated torque and not by a comparison with such numbers.

*The lightest motor is not always the best.* The DM-J4340P reaches its torque with a gear of 40:1. It is slower, and a hand that pushes the arm feels more friction and more inertia: the rotor's inertia counts with the *square* of the ratio. If the arm must feel contact, the AKE80-8 is the better shoulder motor. It costs 0.2 kg, but the shoulder motor sits on the base and loads no other joint.

#hand[check the speed][The tool moves at 1 m/s at 0.5 m. The shoulder must turn at $1 \/ 0.5 = 2$ rad/s = 19 turns per minute. Compare this with the speed the motor reaches *under load*, not with its no-load speed.]

== Which gear?
#lv("E", "A")

#table(columns: (1.1fr, 1.3fr, 1.5fr, 1.3fr), H([Type], [Strength], [Weakness], [Typical place]),
  [Planetary, 6:1 to 10:1], [cheap, efficient, easy to push by hand], [some play; motor gets warm when holding], [light and research arms],
  [Strain wave (harmonic)], [almost no play, high ratio, light], [expensive; flexible; friction], [cobots, wrists],
  [Cycloidal], [takes shocks, stiff], [heavier, some vibration], [shoulders of large arms],
  [Belt], [light, quiet; moves the motor away from the joint], [stretches; needs tensioning], [wrist and elbow drives],
  [Worm], [cheap, can hold without power], [low efficiency, wear], [simple slow joints],
  end)

*Stepper motors.* Holding torque is the largest number in the data sheet, but it is valid only at standstill. Use the torque curve at your speed and keep 30 to 50 % in reserve: a stepper without a sensor loses steps without a message #c("step"). It needs a reference switch after every start.

*Belts and pulleys.* The belt pulls with $F = 2 tau \/ d$, with the pulley diameter $d$ = teeth × pitch $\/ pi$. Compare $F$ with the belt maker's limit for your width, keep at least six teeth in contact (rule of thumb), and plan a tensioner that can be reached after assembly.

#hand[pull in a belt][A joint gives 5.5 N m through a pulley with 42 teeth of 3 mm pitch. $d = 42 dot 3 \/ pi = 40.1$ mm, so that $F = 2 dot 5.5 \/ 0.0401 = 274$ N, or 28 kg on a belt 6 mm wide. The same torque on 60 teeth pulls with only 192 N. *Make the driven pulley as large as the space allows.*]

*Shaft couplers and separate gearboxes.* Check the peak torque of coupler and gearbox, not only that of the motor. Prefer clamping hubs or a flat on the shaft over a single set screw on a round shaft, which slips and marks the shaft. Read the play of the gearbox in arc minutes and multiply it by the distance to the tool: 20 arc minutes at 0.4 m are 2.3 mm.

The table is general engineering knowledge, not a measurement. For a strain wave gear, four different limits must be checked: average torque, repeated peak torque, momentary peak torque (a collision) and the torque at which the teeth jump #c("hd").

== Building your own cycloidal gearbox <sec:cyclo>
#lv("E", "A")

This gear can be printed. An eccentric shaft pushes a disc with $z$ lobes around inside a ring of $z + 1$ pins. For each turn of the motor, the disc turns back by one lobe: *the ratio is $z$ : 1.* Rollers on the output shaft stand in larger holes of the disc and take off the slow rotation.

*Geometry.* Choose the ratio $z$, the radius of the pin circle $R$, the roller radius $r$ and the eccentricity $e$.
- $K = e (z + 1) \/ R$ must stay below 1, or the lobes get loops. The printed discs measured here have 0.5 to 0.85.
- Holes in the disc: radius of the output roller plus $e$. For a roller of 5 mm and $e$ = 1.2 mm: 6.2 mm.
- Use two discs, turned by half a turn against each other. One disc alone shakes the arm.

*Forces.* With the torque $T$ of one disc, and if all pins are built, exact and equally stiff:

$ F_"pin" = (4 T) / (K z R), quad F_"output" = (4 T) / (n R_"out") $

with $n$ output rollers on the radius $R_"out"$. Real gaps let fewer rollers carry: keep a reserve of 2 (rule of thumb).

#hand[pin force][Two discs share 19 N m, so that $T$ = 9.5 N m. $z$ = 15, $R$ = 37.6 mm, $e$ = 1.2 mm: $K$ = 0.51 and $F = 4 dot 9.5 \/ (0.51 dot 15 dot 0.0376) = 132$ N. A ball bearing 3 × 8 × 4 mm as roller may carry 179 N at rest #c("nskmini"). *That is a reserve of only 1.4 for one bearing for each disc.*]

*Making it.* Print one test disc and one ring first and correct the outline by what you measure. The rollers must turn freely after the screws are tight. Mark the position of both discs. Fix the eccentric shaft on a flat of the motor shaft.

*Before it goes into the arm:* turn it by hand through a full output turn; measure play with a lever; let it run for some hours and measure again; measure the efficiency. Three builders' tests found 55 %, 65 % and 92 % for printed gears of this type #c("cyster")#c("cyhow")#c("cyhack"). *Do not calculate a payload with an efficiency that you have not measured.*

= Links: shape before material <sec:link>

== Why diameter wins
#lv("E")

A link of a small arm hardly ever *breaks*. It *bends*. For a tube with outer diameter $D$ and wall $t$:

$ I = pi/64 [D^4 - (D - 2t)^4] approx pi/8 D^3 t, quad quad m approx pi D t L rho $

Stiffness grows with $D^3$, mass only with $D$.

#grid(columns: (1.15fr, 1fr), gutter: 12pt, align: horizon,
  [#figure(image("figures/diameter.svg"), caption: [Drop of the tool caused by the upper arm alone. Aluminium tube, 0.25 m, 1.3 kg. Calculated.]) <fig:diameter>],
  [#hand[bigger tube, thinner thinking][A tube of 50 × 1.5 mm is replaced by 60 × 1.5 mm. The mass grows by 21 %. The stiffness grows by 75 %. A thicker wall of 1.8 mm instead would cost about the same mass and give only about 18 % more stiffness.]])

#hand[strength or stiffness?][The example's upper arm, 50 × 1.5 mm, carries 16.7 N m at the shoulder. The stress is $sigma = M D \/ (2 I) = 16.7 dot 0.050 \/ (2 dot 6.73 dot 10^(-8)) = 6.2$ MPa. Aluminium 6061-T6 yields at about 276 MPa #c("asm"). The tube is 45 times stronger than needed, but it still lets the tool drop by 0.10 mm. *Stiffness decides.*]

== What published arms show
#lv("E")

#figure(image("figures/cad_sections.svg", width: 100%), caption: [Middle sections of the upper arms of real robots, all at the same scale. Measured from published design files.]) <fig:sections>

All seven upper arms in @fig:sections were measured for this project (`research/cad-lessons`). All closed arms have a closed outer contour. Only the low-cost reBot uses two open plates.

#figure(table(columns: (1.1fr, 1.6fr, 1.8fr, 1.2fr), H([Way of building], [Good for], [Watch out], [Example]),
  [Two plates], [one-off arms, cheap machining, easy access], [soft against twist and sideways force; keep them straight; connect them], [reBot],
  [Motors in line, short brackets], [light arms; the motor housing carries the load], [the housing and its bearing must be made for it], [OpenArm],
  [Round tube with end pieces], [stiff, light, simple to calculate], [the joint between tube and end piece], [UR type, CRX type],
  [Cast or milled housing], [series production, sealing, cables inside], [tool cost or long machining], [IRB 1200, LR Mate],
  [Printed body], [first models, covers, small arms], [thick walls needed; warm motors; layers], [PAROL6, SO-101],
  end), caption: [Five ways to build a link. Judgement based on the measured files.]) <tab:build>

#grid(columns: (1fr, 1fr), gutter: 12pt, align: horizon,
  [#figure(image("figures/cad_rebot_plate.png", width: 95%), caption: [Upper arm of the reBot. The plates step inwards by 15 mm. Drawn from files of Seeed Studio (CERN-OHL-W-2.0).]) <fig:plate>],
  [*A warning from a real design.* A simple beam formula says that the links of this arm let the stretched tool drop by 1.2 mm with 2 kg. Finite elements with the real parts give about *6 mm* (2 to 8 mm, depending on how firmly the printed box holds the plates). The reason is the step. It turns bending into twist, and a thin strip resists twist badly.])

*The repair.* The same arm was redesigned on the computer. Motors and screw positions stay the same.

#figure(table(columns: (2.2fr, auto, auto, auto), align: (left, right, right, right), H([Links (upper arm and forearm)], [Drop with 2 kg], [Sideways], [Mass change]),
  [stepped plates, printed box (today)], [6.1 mm], [8.3 mm], [–],
  [straight plates, nothing between], [0.96 mm], [1.4 mm], [−0.13 kg],
  [straight plates, aluminium tube 40 × 59.5 × 2 mm], [0.59 mm], [0.38 mm], [+0.14 kg],
  end), caption: [One real arm, three ways to build its links. Joints are taken as rigid. Calculated, not built.]) <tab:repair>

#figure(image("figures/closed_links.png", width: 62%), caption: [The redesigned links: straight plates (orange), tubes (green). STEP files: `research/closed-link`.]) <fig:closed>

*Three lessons.* First, *remove the mistake before you add material:* straight plates are six times stiffer and lighter. Second, the closed tube is needed for loads from the side. Third, *look at the joint:* at full motor torque, eight screws alone would let the tube slip. Eight steel pins beside the screws were therefore added to each tube.

= Materials <sec:mat>

== The short list
#lv("B", "E")

#figure(table(columns: (1.5fr, auto, auto, auto, 1.7fr, 1.7fr), align: (left, right, right, right, left, left), H([Material], [$E$, GPa], [g/cm³], [Yield, MPa], [Use it for], [Do not use it for]),
  [Aluminium 6061-T6 #c("asm")], [68.9], [2.70], [276], [plates, tubes, housings: the standard choice], [sharp bends; threads that are opened often],
  [Aluminium 7075-T6 #c("al7")], [71.7], [2.81], [503], [small, highly loaded parts], [parts that only need stiffness: no gain],
  [Structural steel #c("granta")], [205], [7.85], [about 235], [shafts, pins, gears (as hardened steel), base], [large links],
  [Carbon tube, wrapped #c("cf")], [90], [1.60], [–], [long straight links], [threads, clamps, complex shapes],
  [PLA, printed #c("pla")], [2.3], [1.24], [51 (17)], [first models, covers, jigs], [parts next to motors; lasting loads],
  end), caption: [Five materials that cover most small arms: stiffness $E$, density, yield strength. Typical values, not guaranteed ones. PLA: 51 MPa along the layers, 17 MPa between them. Steel strength: grade S235. For a design, use the minimum values of your supplier.]) <tab:mat>

*Three things beginners do not expect.*

- *A stronger alloy is not stiffer.* 7075 is almost twice as strong as 6061, but only 4 % stiffer. In a link that is limited by bending, it saves nothing (@tab:tube).
- *Printed plastic is weak between layers.* The data sheet gives 51 MPa along the layers, but only 17 MPa between them #c("pla"). Turn the part in the printer so that the main pull runs along the layers.
- *PLA becomes soft at 55 °C* #c("pla"). A motor housing can become warmer than this. Lasting load makes plastic creep even when it is cool.

== Choosing with numbers
#lv("E")

How much tube is needed, if the upper arm alone may let the tool drop by 0.10 mm?

#figure(table(columns: (1.5fr, auto, auto, auto, auto, 1.5fr), align: (left, right, right, right, right, left), H([Material], [Wall at Ø 50], [Mass], [Wall at Ø 70], [Mass], [Remark]),
  [Aluminium 6061-T6], [1.5 mm], [155 g], [0.51 → 1.0 mm], [146 g], [good and cheap],
  [Aluminium 7075-T6], [1.4 mm], [154 g], [0.49 → 1.0 mm], [152 g], [no gain over 6061],
  [Structural steel], [0.48 → 0.8 mm], [243 g], [0.17 → 0.8 mm], [341 g], [wall too thin to make: too heavy],
  [Carbon tube], [1.1 mm], [69 g], [0.39 → 1.0 mm], [87 g], [half the mass; end pieces come on top],
  [PLA, printed], [not possible], [–], [not possible], [–], [even a solid bar is too soft],
  end), caption: [Upper arm of the example, 0.25 m long. "0.51 → 1.0" means: 0.51 mm would be enough, but 1.0 mm is the thinnest practical wall (assumed). Calculated.]) <tab:tube>

*The lesson:* a material can only be judged together with a shape and a smallest wall. Steel is as stiff per kilogram as aluminium ($E\/rho$ = 26 for both), but its wall would be too thin to handle.

== The material index
#lv("A")

For a wanted stiffness at the lowest mass, compare one number per material. Which number depends on what is free to change:

#figure(table(columns: (1.7fr, auto, auto, auto, auto, auto), align: (left, right, right, right, right, right), H([What may change], [Index], [6061], [Steel], [Carbon], [PLA]),
  [wall of a tube with fixed diameter; tie rod], [$E\/rho$], [25.5], [26.1], [56], [1.9],
  [size of a solid bar, all sides], [$E^(1\/2)\/rho$], [3.07], [1.82], [5.9], [1.22],
  [thickness of a plate], [$E^(1\/3)\/rho$], [1.52], [0.75], [2.8], [1.07],
  end), caption: [Material indices (GPa and g/cm³); larger is better. The indices are those of Ashby's method #c("granta").]) <tab:index>

*Where it comes from.* A tube of fixed diameter needs $I = k\/E$, and its mass is proportional to $rho I$. The mass is therefore proportional to $rho\/E$. For a plate of free thickness $h$, stiffness is proportional to $E h^3$, so that $h prop E^(-1\/3)$ and the mass is proportional to $rho \/ E^(1\/3)$. In the last row, printed plastic beats steel: this is why thick, light ribs work in covers and housings.

*Carbon values vary widely.* One supplier gives 90 GPa for its wrapped tubes #c("cf") and only 28 to 40 GPa for its small pultruded sections #c("pult"). Never copy "carbon = 230 GPa" from a fibre data sheet: that is the fibre, not the part.

= Manufacture <sec:make>

== Which process?
#lv("B", "E")

#figure(table(columns: (1.1fr, 1.2fr, 1.7fr, 1.5fr), H([Process], [Quantity], [Good for], [Limits]),
  [3D printing, plastic], [1 to about 50], [first models, covers, cable guides, jigs], [soft, weak between layers, creeps],
  [Laser cut and bent sheet], [1 to thousands], [brackets, frames, covers], [constant thickness; bends need room],
  [CNC milling and turning], [1 to hundreds], [bearing seats, flanges, precise parts], [price follows machine time and number of set-ups],
  [Tube with glued or clamped ends], [1 to hundreds], [long links], [the joint must be designed and tested],
  [Casting, then machining], [hundreds and more], [housings with ribs and cable channels], [expensive tool; long wait; walls not thin],
  [Metal printing], [1 to tens], [shapes that cannot be milled], [price; rough surface; seats must be machined],
  end), caption: [Processes for arm parts. Quantities are rules of thumb.]) <tab:process>

#hand[when does a tool pay?][A milled housing costs 40 per piece. A cast one costs 8 per piece plus 5,000 for the tool. The tool pays from $5000 \/ (40 - 8) = 156$ pieces. The prices are invented to show the method. Ask for real quotations early: they change designs.]

== Rules that prevent most rejected parts
#lv("B", "E")

#figure(image("figures/details.svg", width: 92%), caption: [Six details that go wrong often.]) <fig:details>

#table(columns: (auto, 1fr), H([Process], [Rules]),
  [Milling], [Inside corners: radius at least one third of the pocket's depth #c("hubs"). This is a rule about _cost_ and not a limit: a quarter to two fifths of the corners in two published arms are sharper (@sec:case). Walls: 0.8 mm or more in metal, 1.5 mm in plastic #c("hubs"). Holes: standard drill sizes, best no deeper than 4 diameters #c("hubs"). Put all precise surfaces in *one* set-up: bearing seats that are cut in one clamping are in line with each other.],
  [Bent sheet], [Bend radius: 6061-T6 needs about 6 times the thickness, or it cracks #c("bend", "fab"). Use 5052 for bent parts: a radius of about one thickness is enough #c("fab"). Holes: 4 thicknesses away from the bend is a safe value #c("hole")#";" other guides allow less.],
  [Plastic printing], [Pull along the layers. More outer walls help more than more filling, because bending loads the outside. Holes come out small: drill them. *Print a small gauge first* and try the real motor or bearing in it: parts that do not fit are a repeated complaint in the SO-101 reports read for @sec:case. Threads: brass inserts melted into the part. An M3 insert usually needs a hole of 4.0 mm #c("insert") and at least 1.6 mm of wall around it #c("insert2").],
  [Carbon tube], [Glue into a sleeve or clamp over a wide area; never put a screw through a thin wall without an insert. *Insulate carbon from aluminium,* or the aluminium corrodes #c("glue"): a closed layer of glue or glass fibre does it. Do not breathe the dust; use a mask and suction when cutting.],
  [Surface], [Hard anodizing grows about half outwards #c("anod2"): a layer of 50 µm makes a bore 50 µm smaller in diameter. State on the drawing whether sizes apply before or after the coating. Mask threads #c("anod") and bearing seats.],
  end)

*Covers, fillers and handles.* Decide for each one: does it carry load or not? A filler between two plates does. In reBot, the drop of the links changes from 2 to 8 mm, depending on how firmly the printed box holds the plates (@sec:link). Such a part needs the material, the screws and the check of a structural part. A cover that carries nothing must come off without opening a joint, must leave room for the cables, and must not enclose a warm motor. A handle carries the whole arm when somebody lifts it.

== What a drawing must say
#lv("E")

A CAD file does not say what is important. Give the workshop one sheet with: material and temper; general tolerance, for example ISO 2768-m (this allows ±0.3 mm between 30 and 120 mm #c("iso2768")); tolerances for the few surfaces that matter; threads with depth; surface treatment and masked areas; number of pieces; and "break all edges".

#recipe[*Cost check before ordering.* How many set-ups? How many tolerances are tighter than general? Is there a radius that needs a special tool? Can two parts become one, or can left and right be the same part? Each "yes, it can" saves money on every arm.]

= Joints: bearings, seats, screws, cables <sec:joint>

== Bearings carry tilt
#lv("E")

The load on a robot joint is mostly a *tilting moment*, not a simple push.

#figure(image("figures/joints.svg", width: 90%), caption: [Three ways to hold a joint.]) <fig:joints>

Two bearings with the distance $s$ take a moment $M$ with the forces $F = M\/s$. Doubling the distance halves the force, and the life of a ball bearing grows with the third power #c("nsk"):

$ L_10 = (C\/F)^3 "million turns" $

#figure(table(columns: (auto, auto, auto, auto), align: right, H([Distance $s$], [Force on each bearing], [Life $L_10$], [Tilt per 1 µm of play]),
  [10 mm], [2000 N], [11 million turns], [100 µrad], [20 mm], [1000 N], [91 million], [50 µrad], [30 mm], [667 N], [308 million], [33 µrad], [50 mm], [400 N], [1424 million], [20 µrad], end),
  caption: [Pair of ball bearings under a moment of 20 N m. Load rating $C$ = 4,500 N, an example value: take yours from the catalogue. Calculated.]) <tab:bearing>

At ten turns per minute, even 11 million turns last 19,000 hours. *Life is rarely the problem in a slow arm. Tilt and play are.* A joint that swings back and forth over a small angle is a special case: the grease is not spread, and the simple formula is too optimistic.

*Rules.*
- The ring that turns relative to the load needs a tight fit; the other may be loose #c("ntn"). Common pairs are k6 on the shaft and H7 in the housing (rule of thumb; follow the catalogue).
- Tapered roller bearings work only in pairs, one against the other. Their free movement is set with a nut or a shim during assembly: near zero or slightly pressed together is best, too much pressure heats and destroys them #c("taper"). Write the setting, for example as turning torque, on the drawing.
- One bearing is fixed along the axis, the other may slide. Otherwise heat jams the joint.
- A crossed roller bearing takes tilt in one short unit. It is only as good as its seats: they must be flat, and the screws are tightened crosswise with a torque wrench #c("sch").
- A thrust bearing only pushes. If a tilting moment lifts one side, something else must pull: a second bearing or the motor. In reBot's base this pull can reach about 900 N at rest (calculated), and no permitted value from the motor maker was found.
- Never let the small bearing inside a motor carry the arm unless its maker states a permitted moment.

== Screws clamp, they do not carry sideways
#lv("E")

A screw presses two parts together. *Friction* between the parts carries the load. With the tightening torque $T$, thread pitch $P$, thread diameter $d_2$, mean head diameter $D_k$ and friction $mu$:

$ F_V = T / (0.16 P + 0.58 d_2 mu + 0.5 D_k mu), quad quad tau_"flange" = n mu_"face" F_V r $

#hand[flange of the shoulder][Six screws M4, class 8.8, on a radius of 20 mm. The table value for the torque is 2.64 N m at friction 0.10 #c("beck"). The preload is $F_V = 2640 \/ (0.111 + 0.205 + 0.288) = 4370$ N. With a friction of 0.15 between the faces (assumed), the flange holds $6 dot 0.15 dot 4370 dot 0.020 = 79$ N m. The motor gives 27 N m at most. The reserve is 2.9. If the threads are dry and rough ($mu$ = 0.20), the same wrench setting gives only 2410 N, and the reserve falls to 1.6.]

*Friction decides, and it is uncertain.* Table values are upper limits without a safety factor #c("boss").

*Rules.*
- Screw into aluminium: 2 diameters deep; into steel: 1 diameter #c("nord"). Thin plates often do not allow this. Then use a smaller screw torque and more screws, or a steel insert or nut, and test one thread until it fails.
- Threads in aluminium that are opened often: steel wire inserts.
- Locking: medium-strength liquid, such as Loctite 243, on clean threads. It sets in about 10 minutes and reaches full strength after 24 hours #c("loc"). Do not move the arm on the first day. Keep the liquid away from printed plastics: some of them crack.
- Two dowel pins set the position, screws set the force. One pin sits in a round hole, the other in a slot (@fig:details).
- *End stops:* a joint needs a mechanical stop outside its programmed range. It must take the peak torque of the motor: at a radius of 30 mm, 36 N m press with 1,200 N. The cable must reach further than the stop.
- *Check every joint on the way of the torque, not only the motor face.* In reBot, the motor faces have pins. The next joint, four M3 screws from the elbow bracket to the forearm plate, has none. By calculation it slides before the motor reaches its peak torque.
- *Ask which side carries.* If one side of a joint turns in a free bearing, that side's screws do almost nothing. The screws on the motor side need the full reserve.
- *Put pins where the parts slide.* A plate on the side of a bent tube slides most near its edges and hardly at all on the centre line. In our closed links, pins on the centre line carry almost nothing, and pins near the edges carry everything (calculated).
- An arm has 170 to 200 screws (measured on reBot and OpenArm). *Use as few sizes as you can.* Two diameters are possible in a complete arm: reBot does it. One length each is not realistic: reBot needs seven different screws, OpenArm eleven.

== Glued joints
#lv("E", "A")

Glue is strong in shear and weak in peel. Make the overlap long, the gap even (0.2 mm is a usual value) and the surfaces rough and clean. Centre the tube with three small bumps or glass beads in the glue. Pull one sample to failure *with the same preparation* before you trust the joint: most bad joints fail at a badly prepared surface.

== Cables are a mechanical part
#lv("B", "E")

Broken cables stop more home-built arms than broken links (experience of builders, not measured here).

- Lead cables through the middle of the joint, or in a free loop beside it. Hold them on both sides, never at the turning point.
- Minimum bend radius: 7.5 times the cable diameter is a common catalogue value for moving cables; types differ #c("cable").
- Wrist joints *twist* the cable. Use a type rated for torsion, commonly given as ±180° per metre #c("cable"). Cables that are not made for twist fail early, even if they are sold for robots #c("igus").
- *Connectors:* the current of _all_ motors behind it flows through the first plug. Choose plugs with a latch or a clip: users of OpenArm report plugs that come loose, and reBot's maker warns that a dragging harness wears the plug. The plug must fit through every hole of its path. Cover open plugs that carry power.
- *Wire size:* the voltage lost in a copper cable is $U = 0.0175 dot 2 L I \/ A$ (length $L$ in m, area $A$ in mm², current $I$ in A). For 1.4 m, 0.82 mm² and 10 A this is 0.6 V.
- Separate motor power from sensor signals. Plan connectors so that one motor can be changed without opening the whole arm.

= Around the arm: gripper, power, electronics, sensors <sec:around>
#lv("B", "E")

About 40 % of the lines in the parts lists of @sec:bom belong neither to links nor to joints. They are often chosen last. Three of them belong to the beginning: the gripper is a load, the power supply limits the payload, and the emergency stop decides what happens when something goes wrong.

== Gripper
#lv("B", "E")

Two fingers hold a part by friction. Each finger must press with

$ F >= (m (g + a) S) / (2 mu) $

$m$ is the mass, $a$ the acceleration, $mu$ the friction between finger and part, and $S$ a reserve. A large maker recommends $S = 4$, which leads to *10 times the weight for $mu$ = 0.2 and 20 times for $mu$ = 0.1* #c("smc").

#hand[finger force][A part of 1 kg, $mu$ = 0.2, reserve 4: $F = 1 dot 9.81 dot 4 \/ (2 dot 0.2) = 98$ N per finger. Rubber pads with $mu$ = 0.5 would need 39 N by the formula. The same maker advises to stay at 10 times the weight even then.]

Check also: opening width, lever arm of the finger (long fingers tilt the slide), mass, what happens without power or air, and the *upper* limit of the force. A motor with a small pinion can crush a finger. Limit its current.

*Air grippers* are light and strong. They need a valve near the arm, tubes with loops like cables, and a compressor. Without air they may open.

== Power
#lv("E")

A motor that holds a weight does no mechanical work, but it turns current into heat:

$ P = 3 I^2 R_"phase" = 1.5 I^2 R_"line" $

($I$ effective current of one phase; $R_"line"$ measured between two motor wires). Add this up over all motors for the hardest pose, and add the mechanical power $tau dot omega$ while moving.

#recipe[*Choose the supply in this order.*
+ Voltage: that of the motors. A higher voltage means less current in the cables.
+ Power: hardest holding pose, or fastest lift, whichever is larger; plus 30 % (rule of thumb).
+ First plug and first cable: the full current, without a time limit.
+ *Braking:* an arm that moves down feeds power back. Many supplies cannot take it, and the voltage rises until they switch off. A battery or a brake resistor takes it up #c("regen").
+ A fuse behind the supply, sized for the cable. Touch protection on all mains terminals. *Buy the mains part as a finished, closed unit.* Do not wire mains yourself unless you are trained for it.
]

== Boards and computer
#lv("E")

These parts are chosen, not designed. Check for each driver: voltage and lasting current with *your* cooling; protection against too high voltage; what it does if the connection to the computer breaks (it should stop by itself after a short time). Check for the bus: number of motors, messages per second, one address for each motor, end resistors. Keep one spare board. Write down the firmware version.

*Cooling.* A fan or a thin layer of thermal paste to a metal part is cheap. Do not cover a driver or motor with plastic without calculating where its heat goes.

== Reference switches and emergency stop
#lv("B", "E")

- An arm must know its angles after switching on. A sensor behind the gear that measures the full turn needs no search. All others need a *reference switch* or a hard stop for each joint. Approach it slowly and always from the same side.
- *The emergency stop opens a contact* (normally closed), so that a broken wire also stops the arm. It cuts the motor power, not only the program.
- *Without brakes, the emergency stop lets the arm fall.* Plan it: soft stop, spring, brake, or a driver that shorts the motor windings so that the arm sinks slowly. Test it with load.
- A power button is not an emergency stop.

== Camera
#lv("E")

A camera at the wrist is a load at the worst place: add its mass and its cable to @tab:torque. Its mount must be as stiff as the gripper, or the picture moves against the tool. After every change of the mount, its position must be measured again. This book does not cover image processing.

== Fixing the base
#lv("B")

The base must take the largest torque of the shoulder, moving, with load. For clamps or screws at the distance $b$ from the tilting edge: $F = S dot M \/ b$.

#hand[clamps][The example arm loads the shoulder with 16.7 N m; the weight of base and arm is left out, which is on the safe side. With $b$ = 0.12 m and a reserve of 2, the clamps must hold $2 dot 16.7 \/ 0.12 = 278$ N. A printed base plate gives way under lasting pressure: put a metal strip under the clamp.]

== The parts list
#lv("B", "E")

A list is good if a stranger can build the arm from it alone. Each line needs: number in the CAD model, name, exact type, *quantity for one arm*, spare pieces listed separately, material, source, price with date. Count the pieces in the CAD model by program and compare. In two published lists that were checked this way, some parts were missing and some quantities differed (@sec:bom). Then add up the quantities in all steps of the building guide: this second sum finds other errors (@sec:faze).

= Assembly <sec:asm>

== Design for assembly
#lv("E")

Before you release the drawings, take the arm apart on the screen, one part at a time. For each step ask: can the part come out? Can the wrench reach the screw? Can the part be put in the wrong way round? If yes, make it asymmetric. Can I test this joint before I add the next one?

*Build each joint as a unit* that is complete and tested on the bench. Industrial makers do the same: the manual of the ABB IRB 1200 exchanges the drive of axis 2 as one unit of gearbox, motor, adapter and seal #c("irb").

== The order of work
#lv("B", "E")

#figure(table(columns: (auto, 1.5fr, 1.7fr), H([], [Step], [Check before going on]),
  [1], [Sort and count all parts. Clean off chips and oil.], [bearing seats and shafts measured and written down],
  [2], [Trial fit without glue or locking liquid.], [everything goes together by hand, except press fits],
  [3], [Test every motor alone: direction, sensor, temperature.], [label each motor with its joint number and address],
  [4], [Press in the bearings. *Push only on the ring that has the tight fit.*], [turns smoothly, no notches],
  [5], [Build the shoulder unit. Tighten screws in a cross pattern, in three rounds: 30, 70, 100 %.], [torque needed to turn it by hand; play at a lever of 0.2 m],
  [6], [Run the joint unloaded for 30 minutes.], [noise, temperature, friction in both directions],
  [7], [Repeat for each joint.], [same values as the first unit? If not, find out why],
  [8], [Bolt the base to a stiff table. Mount the shoulder.], [axis upright: dial gauge on a turning arm],
  [9], [Add the upper arm, then the elbow, then the forearm and wrist.], [after each part: moves freely over the full range],
  [10], [Fit the cables with loops.], [move each joint from stop to stop by hand and watch the cables],
  [11], [Replace trial screws one by one, with locking liquid and torque wrench. Mark each finished screw with paint.], [no screw without a mark; wait 24 hours],
  [12], [Set the zero angles with a jig or pins.], [the drawn pose and the real pose agree],
  [13], [First run: low torque limit, low speed, no load.], [stop switch tested first],
  [14], [Retighten check after 10 hours of work.], [no mark has moved],
  end), caption: [Order of assembly. The times and percentages are common practice.]) <tab:order>

#recipe[*Tools for a first arm.* Torque wrench for 1 to 10 N m · hex keys with sound edges · caliper · dial gauge with stand · small press or vice with soft jaws · scale · thermometer for surfaces · locking liquid · paint marker · notebook. *Write down every measured value.* The notebook is what tells you later why arm 2 is worse than arm 1.]

== Fault finder
#lv("B", "E")

#table(columns: (1.1fr, 1.4fr, 1.5fr), H([You notice], [Likely causes], [Do this]),
  [Tool sags under load], [soft gear, loose screws, soft link], [measure joint by joint with a dial gauge; start at the shoulder],
  [Tool shakes after a stop], [low natural frequency; control too stiff], [tap the arm and measure the frequency; lower gains; stiffen the weakest joint],
  [Clicks when the direction changes], [play in gear or key; loose bearing], [hold the motor, move the link by hand],
  [Joint turns hard at one angle], [bearing seats not in line; screws pulled the housing out of shape], [loosen screws; if it gets better, the seat is not flat],
  [Motor gets hot while standing still], [holding torque too close to rated torque], [rest in a folded pose; spring; next larger motor],
  [Screws come loose], [too little preload; soft layer such as plastic under the head], [washers, metal sleeves, torque wrench, locking],
  [Sensor jumps], [signal beside motor cable; broken wire], [move the arm while you watch the signal],
  end)

= Tolerances: where precision is really lost <sec:tol>

== One question for each tolerance
#lv("E")

*How far does the tool move if this size is wrong?* An angle error is multiplied by the distance to the tool. A length error is not.

#hand[angle against length][The shoulder is wrong by 0.1°, which is 1.75 mrad. At 0.5 m, the tool is off by $1.75 dot 0.5 = 0.87$ mm. A link that is 0.1 mm too long moves the tool by only 0.1 mm.]

#figure(image("figures/tolerances.svg", width: 88%), caption: [Tool error of the example arm from each cause alone. 20,000 random arms, all limits as given, one pose. Calculated.]) <fig:tol>

*What follows from @fig:tol.*
- *The zero angles are the largest cause.* They cost little to correct: measure them after assembly.
- *Bearing seats that are not parallel* come next. Spend money here: ±0.05 mm over 50 mm is already an angle of 1 mrad.
- *Lengths* matter less. General tolerances with a calibration are often enough.
- *The sensor* (14 bit) is not the limit. A better one would not help.
- *Play is missing in the figure,* and it can be larger than everything in it. Half a degree of play in one joint moves a tool at 0.5 m by 4.4 mm. In low-cost arms it can dominate (@sec:case). A repeatability that was measured from one side only does not show it.

The causes do not simply add up: together they give 1.4 mm, not the sum of 2.7 mm, because errors partly cancel. For parts that *must* fit in every case, use the plain sum all the same.

== Heat
#lv("E", "A")

Aluminium grows by about 23 µm per metre and degree. The two links of 0.42 m together grow by $0.42 dot 23 dot 20 = 0.19$ mm if they become 20 °C warmer. If only one side of a link is warm, it bends, which is worse. Warm the arm up before you calibrate it.

= Testing the finished arm <sec:test>
#lv("B", "E")

#figure(table(columns: (1.1fr, 2fr, 1.6fr), H([Test], [How], [Example arm: expected]),
  [Stiffness], [clamp the base; hang weights on the tool; read a dial gauge], [1.7 mm drop with 1.3 kg, stretched (@sec:budget)],
  [Play], [push and pull the tool with 5 N; read the difference. Also drive to one point from both sides], [below 0.5 mm (goal)],
  [Repeatability], [go to one point 30 times from the same side; the standard ISO 9283 uses 30 cycles #c("iso9283")], [below 0.2 mm (goal)],
  [Accuracy], [go to 20 known points; compare], [below 2 mm before, 0.3 mm after calibration (goal)],
  [Lasting load], [real work cycle for 4 hours; log motor temperatures], [below the maker's limit, and no longer rising],
  [Natural frequency], [tap the arm; record with a phone or an acceleration sensor], [about 12 Hz at the shoulder (@sec:vib)],
  [Stop], [cut the power at low speed over a soft stop], [write down how far the tool falls],
  end), caption: [Seven tests. Expected values follow from the calculation with assumed joint stiffness.]) <tab:tests>

*Write the expected value down before you measure.* If the result differs by more than a factor of two, do not adjust the calculation until it fits. Find the cause. This habit separates engineering from trying, and it is the first step towards research.

= Advanced: stiffness and vibration <sec:adv>

== The stiffness budget <sec:budget>
#lv("A")

Every part between table and tool is a spring. Under a force $F$, joint $i$ with stiffness $k_i$ and lever arm $r_i$ lets the tool drop by $F r_i^2 \/ k_i$. Bending of the links is added:

$ delta = F sum_i r_i^2 / k_i + sum_j delta_"link,j", quad quad C(q) = J(q) K^(-1) J(q)^top + C_"links" (q) $

The second formula is the general form: $J$ is the Jacobian, $K$ the diagonal matrix of joint stiffness, and $C$ the compliance at the tool. It depends on the pose.

#grid(columns: (1.15fr, 1fr), gutter: 10pt, align: horizon,
  [#figure(image("figures/budget.svg"), caption: [Drop of the stretched example arm under 1.3 kg, 1.69 mm in total. Joint stiffness of 3,000, 2,000 and 800 N m/rad is *assumed*. Bearings, screws and base are left out.]) <fig:budget>],
  [#figure(image("figures/map.svg"), caption: [Drop per 10 N at each place. Elbow up, joint springs only. A hanging weight is held several times more stiffly near the base than at full stretch.]) <fig:map>])

*The result is uncomfortable:* 92 % of the drop comes from the drives and only 8 % from the tubes. A perfect link would hardly help this arm. The best measure is a stiffer shoulder drive. In an arm with soft links, such as the plates of @sec:link, the share of the links is larger. *So calculate the budget first, and improve the largest item.*

== Vibration <sec:vib>
#lv("A")

A joint is a motor inertia $J_m$ (rotor inertia times the square of the gear ratio) and an arm inertia $J_l$, connected by a spring $k$. This is the elastic-joint model #c("spong"):

$ omega_"anti" = sqrt(k\/J_l), quad quad omega_"res" = sqrt(k (1\/J_l + 1\/J_m)) $

#figure(image("figures/resonance.svg", width: 78%), caption: [Shoulder of the example arm: $J_m$ = 0.032, $J_l$ = 0.549 kg m², $k$ = 3,000 N m/rad. Damping of 2 % is assumed.]) <fig:res>

*Practical meaning.* The sensor sits at the motor. At 12 Hz, the arm swings while the motor stands almost still, so that the controller hardly sees the movement. Keep the bandwidth of the position control well below this frequency; one third is a common rule. Doubling $k$ raises the frequency only by the factor 1.4. Halving the moving inertia does the same, and saves torque too.

== Fatigue
#lv("A")

Aluminium has no true endurance limit: a small load repeated often enough can still break it. For 6061-T6, 97 MPa is given for 500 million load changes on polished samples #c("asm"). A real part has holes, corners and scratches. With a factor of 3 for these (assumed), about 32 MPa remain. The example tube carries 6 MPa. *The tube is safe; look at the ends:* small radii, threads and welds. A weld in 6061-T6 loses a large part of the strength given by the heat treatment.

== Finite elements without self-deception
#lv("A")

+ *Calculate a simple bar first* and compare with the formula. In this project, bending agreed within 1 % and twist within 4 %.
+ *Halve the element size.* If the result changes by more than a few percent, the mesh is too coarse. At a sharp inside corner the stress never settles: it has no true value there.
+ *Question the clamping.* Ideal clamping makes a model too stiff. Real screws and bearings give way.
+ *Bracket what you do not know.* Is the spacer between two plates stiff or soft? Calculate both limits, as in @sec:link (2 and 8 mm).
+ *Measure one part.* One weight and one dial gauge are worth more than a finer mesh.

= Doctoral level: from a design question to research <sec:phd>
#lv("P")

A good arm is not yet research. Research produces *knowledge that others can test and use for other arms*. This chapter shows three typical problems on the example arm, then the open questions, then a way to work.

== Design as an optimization problem

Let $x$ be the design (motors, ratios, diameters, walls, materials), $p$ the uncertain values (joint stiffness, friction, tolerances) and $cal(T)$ the set of tasks:

$ min_x space (m(x), "cost"(x)) quad "subject to" quad Pr_p [ delta(x, p, t) <= delta_max space forall t in cal(T) ] >= 1 - epsilon, quad tau_"rms" (x, t) <= tau_"rated" (x) $

Some variables are whole numbers (motors from a catalogue), some are continuous. The goals conflict, so the answer is a *front* and not a point.

#figure(image("figures/pareto.svg", width: 80%), caption: [Lightest tubes for each stiffness of the example arm. About 39,000 designs per material were calculated. Orange points: see text.]) <fig:pareto>

*An optimum is fragile.* The whole drop of the tool is limited to 1.90 mm. With exact values, the lightest aluminium tubes weigh 133 g. But the joint stiffness is known only to about ±10 %, and wall and modulus to ±3 % (standard deviations, assumed). With these errors, *45 % of the arms built to the optimum miss the limit.* Tubes of 189 g reduce this to 5 %. The 55 g are the price of not knowing. Knowing the joint stiffness better might be cheaper than any lighter material: *this is a design result that no single optimum shows.*

*Traps.* The optimizer exploits every error of the model. It will find the step in the plate that your beam formula does not see. Therefore: check the best designs with a better model, keep some tasks hidden from the search, and report the designs that failed.

== What can be known from measurements?

After assembly, the true angles, lengths and joint springs are unknown. They can be found by calibration: measure the tool at many poses and fit the values. The question is *which values the measurements can show at all*.

#figure(table(columns: (2.2fr, auto, auto, auto, auto), align: (left, right, right, right, right), H([Method (simulated arm)], [Poses], [Values wanted / found], [Mean error, mm], [Largest, mm]),
  [no calibration], [–], [–], [2.19], [2.85],
  [angles and lengths, measured without load], [40], [8 / 8], [0.72], [1.37],
  [the same, measured with load], [40], [8 / 8], [0.12], [0.35],
  [angles, lengths and joint springs, without load], [40], [*11 / 8*], [0.73], [1.37],
  [angles, lengths and joint springs, half with load], [10], [11 / 11], [0.06], [0.13],
  [angles, lengths and joint springs, half with load], [40], [11 / 11], [0.03], [0.06],
  end), caption: [Error on 200 new poses with a load of 1.3 kg. Measuring noise 0.05 mm on each axis; median of 10 repetitions. The arm's own weight is left out.]) <tab:calib>

*Read row four carefully.* Without load, the springs do not move the tool, so that no number of poses can show them. The program still returns values, without a warning. The rank of the matrix (8 instead of 11) reveals it. In a real arm, its own weight gives some information, but it does not replace a known load. The zero angle of the last joint is missing from the list for the same reason: it turns the tool about its own axis, and a position alone never shows it.

*The simulation flatters.* The model that fits the data is the model that made them. Real arms have play, friction and heat. Published calibrations of industrial arms report remaining mean errors of about 0.3 mm, for example 0.33 mm after 0.98 mm on an ABB IRB 1600 #c("nub").

*A second trap:* stiffness measured at the joint contains a part of the link's stiffness #c("jub"), and many methods assume rigid links #c("dumas"). For a light arm with soft links this assumption can fail.

== Structure optimization

Topology optimization removes material that carries little load. Studies on robot links report large savings, for example 10 % less mass than a conventional method when the whole arm is optimized instead of single parts #c("sha"). Newer work includes the screw connections #c("screwtop"). Three questions to ask of any such result: Compared with which starting part? A bad start makes a large saving. Does the budget (@sec:budget) show that links matter at all? Was the optimized part built and measured?

== Open questions

#figure(table(columns: (1.5fr, 1.6fr, 1.5fr), H([Question], [Why it is open], [First test that could refute an idea]),
  [How much do links, bearings, screws and gears each contribute to the softness of _light, low-cost_ arms?], [published work found here treats mainly heavy industrial arms, often with rigid links], [dial gauges at every interface of one arm; the parts must add up to the whole],
  [Which knowledge is worth buying: a better motor test, or a heavier link?], [optimization and measuring are usually planned apart], [design two arms, one by each strategy, at the same cost],
  [Can printed or glued links keep their stiffness for years next to warm motors?], [short tests are common, long ones rare], [creep test at 40, 50 and 60 °C for 1,000 hours],
  [Can one design serve assembly, repair and stiffness?], [repair is rarely a goal in optimization], [time ten people exchanging one joint],
  [Which design rules carry over from one arm to another?], [most studies treat one arm], [predict a second arm *before* it is measured],
  end), caption: [Questions suitable for a thesis. "Open" means: not answered in the sources read for this book. *A full literature search is the first task of anyone who takes one up.*]) <tab:open>

== How to work

+ *One claim that can fail.* "Arm A drops less than arm B by at least 30 % with 2 kg" can fail. "Our arm performs well" cannot.
+ *Write the prediction down first,* with its uncertainty and a date.
+ *Compare fairly.* Same mass, same cost, same motors, same tuning effort. State what the comparison arm could have done better.
+ *Remove one thing at a time.* If three changes were made together, nobody knows which one worked.
+ *Count arms, not repetitions.* Thirty measurements on one arm describe that arm. Three arms describe the design a little.
+ *Record everything:* program, version, input, raw data, failed runs. In this project, `docs` and `research/experiments` show one way.
+ *Report the result that hurts.* In this project, a beam formula had underestimated the deflection of an arm by a factor of about 5. The error was found by opening the maker's CAD file. The first correction was wrong too, because it connected the printed box at the wrong screws. Both errors are stated in the main report.

*From cookbook to thesis:* a possible path is one measured arm (first paper: where does the softness come from?), one method (second paper: designing with uncertain values), and one transfer (third paper: prediction for a second arm). Each step is useful even if the next one fails.

= Case study: five open arms against this book <sec:case>
#lv("E", "A")

*The question.* Are the rules of this book true for arms that exist? Four open arms were used as a test: *reBot B601* (two versions, RS and DM), *OpenArm 2.0*, *PAROL6* and *SO-101*. None of them was designed with this book. Their models and design files were measured by a program, and makers' statements and builders' reports were read. *No arm was measured in reality.* A fifth arm, *Faze4*, was examined later, as a test of the finished workflow (@sec:faze).

== Torque and payload

For each arm, 22,000 poses were calculated with the published model. The question was: which load do the motors hold in the worst pose, first with rated torque (without a time limit), then with peak torque (for seconds)?

#figure(image("figures/open_arms.svg", width: 96%), caption: [Load that the motors hold in the worst pose, and the payload stated by maker or shop. reBot-RS: the maker also reports short tests with 5 kg, without a distance. SO-101: one model, two servo versions; the shop states no condition. Calculated.]) <fig:open>

*What it shows.*

- *At rated torque, no arm holds its stated payload in the worst pose.* Both reBots cannot even hold their own weight there: the shoulder of the RS needs 15.3 N m stretched out, and its motor is rated 11 N m.
- *At peak torque, most statements are plausible.* reBot, PAROL6 (lower value) and the 12 V SO-101 lie at 60 to 97 % of the calculated limit. OpenArm states 4.1 kg _for one minute_; calculated are 4.0 kg. Only OpenArm states a time.
- *Three values lie above the calculated peak:* 6 kg for OpenArm (for a few seconds; about 50 % above), 1 kg for PAROL6 at full reach, and 0.5 kg for the SO-101 with 7.4 V. A better pose, a shorter distance or a motor stronger than its data sheet can explain them.

This does not mean that the makers are wrong. Rated torque depends on cooling, and an arm rarely stands in its worst pose. It means that *a payload is a statement about time*. The test that decides is simple: hold the load for one hour and record the motor temperature.

#figure(table(columns: (1.5fr, auto, auto, auto, auto, auto), align: (left, right, right, right, right, right), H([Shoulder, stretched out], [Load], [From load], [From arm], [Total / load], [Quick estimate]),
  [reBot B601-RS], [2.5 kg], [18.8 N m], [15.3 N m], [1.8], [+11 %],
  [reBot B601-DM, no gripper], [1.5 kg], [11.4 N m], [12.4 N m], [2.1], [+1 %],
  [OpenArm 2.0], [4.1 kg], [24.4 N m], [10.5 N m], [1.4], [−2 %],
  [PAROL6], [0.5 kg], [2.0 N m], [5.9 N m], [3.9], [0 %],
  [SO-101], [0.5 kg], [2.0 N m], [0.9 N m], [1.4], [−5 %],
  end), caption: [Torque at full reach. Quick estimate: each part's mass is placed halfway between two joints, as one would do on paper. The column shows its error for the arm's own weight.]) <tab:open-torque>

*The paper method works:* it misses the full model by 11 % at most. *The word "doubles" was too simple:* the factor runs from 1.4 to 3.9. It is largest for the arm with the smallest payload.

== Play

Two sources can be compared for the SO-101. The servo seller states up to 0.5° of play #c("servo")#";" one user measured about 1° #c("soplay"). Put into the model, 1° in every joint moves the tool by 3.4 mm from its middle place in a typical pose, and by 7.3 mm in the worst twentieth. A second report evaluated published recordings of 280 arms #c("sorep"). For the median arm it gives a radius of 3.6 mm if the tool always comes from the same side, and *9.2 mm if it comes from any side*. That report was written by a company's AI program and was not checked here. Both point the same way: *play is probably the largest error of this arm.* The earlier version of this book did not name play in @sec:tol. That was a gap, and it is now closed.

For the PAROL6, 20 and 15 arc minutes in its gearboxes alone allow 0.7 mm in a typical pose. The project states a repeatability of 0.1 mm #c("parol"). Both can be true: gravity presses the gears to one side, and a test from one side does not show the gap.

== Power and heat

The files of the reBot-RS allow one more test. Its motors' current and resistance are published, and its list contains a 600 W supply.

#figure(table(columns: (1.2fr, auto, auto, auto, auto), align: (left, right, right, right, right), H([Holding still], [Heat, median], [Heat, largest], [Hottest motor], [Current at 48 V]),
  [no load, 70 % of the reach], [50 W], [79 W], [67 W], [1.7 A],
  [2.5 kg, 70 % of the reach], [333 W], [429 W], [319 W], [9.0 A],
  [2.5 kg, stretched out], [753 W], [754 W], [496 W], [15.7 A],
  end), caption: [Heat in the copper of all six joint motors of the reBot B601-RS. Largest values over the poses, winding at 20 °C, without electronics. For comparison: one RS06 at rated torque makes 35 W, on the maker's cooling plate. Calculated.]) <tab:heat>

*The power supply agrees with the maker's advice.* At 70 % of the reach, 2.5 kg need up to 430 W, and the 600 W supply is enough. Stretched out, the arm would need about 750 W, more than the supply gives and slightly more than the 15 A for which one seller rates this type of plug #c("xt30"). *But the heat does not agree with lasting work:* the shoulder motor can make up to nine times the heat of its rated point. It can hold the payload for a short time only. For how long, only a test can show.

== The parts lists, line by line <sec:bom>

The second question of this case study: *does the workflow of @sec:recipe cover everything that a real arm consists of?* Every line of the four published parts lists was assigned to a step: 238 lines (reBot 80, OpenArm 79, PAROL6 62, SO-101 17).

#let RUN = "../experiments/20261224-115317_bom-coverage/raw/elements.csv"
#let mark(v) = if v == "yes" { text(fill: rgb("#1f7a48"), weight: "bold")[covered] } else if v == "partly" { text(fill: rgb("#b8651b"), weight: "bold")[partly] } else { text(fill: rgb("#b03a2e"), weight: "bold")[missing] }
#figure(table(columns: (2.1fr, auto, auto, auto, auto, auto, auto, auto, auto), align: (left, right, right, right, right, center, left, left, left),
  H([Element], [reBot], [Open-\ Arm], [PAROL6], [SO-101], [Step], [Chapter], [Before], [Now]),
  ..csv(RUN).slice(1).map(q => (q.at(0), ..range(3, 7).map(i => if q.at(i) == "0" [–] else [#q.at(i)]), q.at(1), ref(label("sec:" + q.at(2)), supplement: none), mark(q.at(7)), mark(q.at(8)))).flatten(),
  end), caption: [Coverage of the parts lists by the design workflow. Numbers are lines of the list, not pieces. "Before": version 3 of this book; "Now": version 4. "Covered": the book gives a formula, a rule or a check. "Partly": it only says what to look at.]) <tab:cover>

*Before, 122 of 238 lines were covered (51 %), 37 partly, and 79 (33 %) not at all.* The book treated an arm as links and joints. Gripper, power supply, drivers, stepper motors, couplers, cooling and cameras were missing. @sec:around, new rules in @sec:need and @sec:joint, and a new step in @sec:recipe close these gaps. *Now 207 lines (87 %) are covered and 31 partly.* What is only partly covered is bought and not designed: boards, cameras, air parts, computer connections. "Covered" means that the book says something that can be checked. It does not mean that this is enough for every arm.

*Two checks of real parts with the new rules.*
- *Gripper of the PAROL6 (MHZ2-16D).* A seller states 34 N per finger at 5 bar, for a closely related type #c("mhz"). By the maker's rule of 10 to 20 times the weight, this holds *0.17 to 0.35 kg*, not the 0.5 to 1 kg that the arm is said to carry. A better grip shape can hold more.
- *Gripper of the reBot.* Its motor presses with about 310 N per finger at rated torque and 870 N at peak torque (one pinion, two racks). That is enough for 2.5 kg, and *enough to injure a hand.* A current limit is necessary.

*Are the lists right?* They were compared with the assembly files, piece by piece.

#figure(table(columns: (auto, 1fr), H([Arm], [Differences between list and assembly file]),
  [reBot-RS], [three metal parts of the assembly are not in the list under their file name (`2-M7-ROTOR`, `2-RSM1-STATOR-2`, `2-SPACE-M4-STATOR`); four other quantities differ, for example the cover disc: list 3, assembly 8. `2-RSM1-ROTOR-1` stands in the list twice, and `2-Motor_Back_Spacer` is listed but not in the assembly (perhaps a new name). Bearing 6803: list 3, assembly 2. Screws include spares ("80+"); three screw types of the list are not in the assembly],
  [OpenArm 2.0], [four M4 × 6 screws too few (16 for 20); locating pins 4 for 8; other screws have spares],
  [PAROL6, SO-101], [no assembly file with countable screws was compared],
  end), caption: [List against design file. The lists and files can belong to different versions. The makers were not asked.]) <tab:list>

*What the lists leave out* tells as much. The OpenArm list names no power supply, no motor cables, no board and no emergency stop. The SO-101 list has no screws, and a user asked for them #c("soscrew"). Only the PAROL6 list contains an emergency stop. No list names a brake for the joints. The reBot list demands glue on the screws in its text but does not list it. *Do not order from a list alone:* go through the assembly step by step first.

== A fifth arm as a test: Faze4 <sec:faze>

The gaps above were found _and_ closed with the same four arms. This proves little. *A fairer test needs an arm that was not used for writing the book.* Version 4 was therefore left unchanged and compared with Faze4: six joints, printed, stepper motors, and *five cycloidal gearboxes that the builder prints and assembles* #c("faze"). The licence is an open hardware licence (CERN-OHL-S-2.0). Print files, parts list, an 80-page guide, circuit plans, programs and a robot model are free to download. The editable files of all parts are offered in the maker's shop; only the discs are in the project. The price there could not be read. Two limits of this test: only the gear discs of this arm had been looked at before, and the author of the book again judged what counts as covered.

#figure(table(columns: (2.3fr, auto, auto, auto, auto, auto, auto), align: (left, right, right, center, left, left, left),
  H([Element], [Lines], [Pieces], [Step], [Chapter], [Version 4], [Now]),
  ..csv("../experiments/20261224-120543_bom-faze4/raw/elements.csv").slice(1).map(q => (q.at(0), q.at(3), q.at(4), q.at(1), ref(label("sec:" + q.at(2)), supplement: none), mark(q.at(5)), mark(q.at(6)))).flatten(),
  end), caption: [Coverage of the parts list of Faze4: 105 lines, 963 pieces.]) <tab:faze>

*Result: 78 of 105 lines (74 %) were covered, 17 partly, 10 not at all.* All ten missing lines belong to one subject: a gearbox that one builds oneself. Counted in pieces, this was a large hole: 408 of 963 pieces are rollers, small bearings and spacers of these gearboxes. The book knew only gearboxes that one buys. @sec:cyclo closes the gap; now 102 lines (97 %) are covered. *All other elements found their place without a change to the workflow.*

*What the new check of list against guide found.* The quantities in all steps of the guide were added up. 25 of 32 types of screws, nuts and bearings agree exactly.
- *Bearing 3 × 10 × 4: the list has 40, the guide uses 64.* A builder who orders the list lacks 24.
- Bearing 3 × 8 × 4: the list has 200, the guide uses 206, and 4 more if a belt must be tightened.
- One nut and one set screw M3 are missing, because the gearbox of joint 2 was changed later.
- The trigger for the limit switch of joint 2 is used in the guide and exists as a print file, but not in the list.
- Four screws M3 × 20 are too few in the guide, not in the list (a printing mistake: 1 instead of 5).

*What the list leaves out:* motor drivers, control board, power supplies, wires, emergency stop and fuse. The electronics guide describes some of them, without a list of quantities. No text of the project that was read names an emergency stop, a brake or a payload.

*Torque.* The robot model weighs *9.1 kg, but the project states 14 to 15 kg.* A simulation with this model asks the shoulder for 12.6 N m; scaled to 14.5 kg it is about 20 N m. *Weigh the arm before you trust its model.* With the motor currents of the guide and half of the holding torque kept in reserve, joint 2 can lift about *1 kg* at the flange (2.2 kg with the light model). Losses in the gearbox are not included and make it less.

*Gearbox of joint 2.* It has 27 lobes and would need 28 pins, but only every second pin is built: 14. This doubles the force on each, from 157 to 327 N at full holding torque. Three bearings for each pin carry two discs, so that one disc has 1.5 bearings, or 268 N. At the motor current of the guide, the force is about 221 N. That is enough, but with little reserve. The rating is valid for steel rollers at rest; the wear of the printed lobes cannot be calculated here.

*A rule confirmed by accident.* The builder reports that motor wires beside switch wires caused false signals, and separated them electrically on the board #c("fazeel"). @sec:joint asks for this separation.

== The rules, one by one <sec:score>

#let ok = text(fill: rgb("#1f7a48"), weight: "bold")[holds]
#let fix = text(fill: rgb("#b8651b"), weight: "bold")[corrected]
#let open = text(fill: rgb("#666"), weight: "bold")[unclear]
#show figure.where(kind: table): set block(breakable: true)
#figure(table(columns: (1.5fr, auto, 2.7fr), H([Rule of this book], [Result], [Evidence]),
  [Mass at the wrist costs most], ok, [wrist and gripper cause 60 to 70 % of the own weight's torque, in all arms],
  [Torque estimate with point masses], ok, [error −5 to +11 %],
  [Links bend, they do not break], ok, [printed upper arms of PAROL6 and SO-101: below 1.4 MPa, against 17 MPa between layers; drop 0.1 to 0.9 mm (solid PLA assumed; a sparse print bends more)],
  [Bent 5052 sheet: radius of about one thickness], ok, [OpenArm: 0.75 to 1.0 thickness at all 20 bends. Its alloy was not found in the files],
  [Holes no deeper than 4 diameters], ok, [exceptions: 6 of 432 holes in reBot, 15 of 358 in OpenArm; deepest 6.6 diameters],
  [An arm without brakes falls], ok, [reported by a reBot user #c("rebrake")],
  [A thrust bearing only pushes; plan the load path], ok, [reBot's maker confirms a deliberate gap of 0.1 mm, so that the bearing carries and not the motor #c("regap")],
  [Lock the screws of the joints], ok, [reBot's maker: screws may loosen in long use and cost precision; locking is required #c("rebom"). OpenArm's maker says that it is not needed for its arm #c("oaloc")],
  [Separate motor power from sensor signals], ok, [Faze4: motor wires caused false signals in switch wires #c("fazeel")],
  [Own weight "about doubles" the torque], fix, [factor 1.4 to 3.9],
  [Main causes of tool error], fix, [play was missing],
  [Corner radius ≥ 1/3 of the depth], fix, [sharper: 26 of 104 corners in reBot, 42 of 105 in OpenArm, down to 1/25. It is a rule about cost],
  [Two screw sizes, one length each], fix, [reBot: 2 diameters, 7 screws. OpenArm: 4 diameters, 11 screws],
  [Printed parts: fit], fix, [three separate reports of parts that do not go together; a gauge comes first now],
  [Threads in aluminium 2 diameters deep], open, [shallower: 34 of 50 M3 threads in reBot, 12 of 59 in OpenArm. reBot's maker warns that a power screwdriver easily strips threads #c("rebom"). No report of a torn thread was found],
  [Peak torque ≥ 1.3 × moving torque], open, [with 8 rad/s², every arm would get a much smaller payload. No maker states an acceleration],
  [Never let the motor's bearing carry], open, [reBot (joints 5, 6) and OpenArm (joints 1 to 3) do it. OpenArm uses a motor version with a crossed roller bearing there. No permitted moment was found],
  [Cables fail before links], open, [three cable reports, none of a broken link; reBot's maker warns of a worn motor plug #c("rebom"). But only 13 selected reports were read closely],
  [Drives cause most of the drop (8 % / 92 %)], open, [true for the example only. In reBot the links probably cause more than half. Real joint stiffness is unknown for all four arms],
  [M3 inserts: hole 4.0 mm, wall 1.6 mm], open, [smaller: in Faze4 the holes measure about 3.7 mm with a wall of about 1.1 mm. No report about their strength was found],
  end), caption: [Twenty rules against the open arms. "Holds" means: the arms do not contradict the rule. It does not mean that the rule is proven.]) <tab:score>

*Nine rules hold, five were corrected, six stay open.* The rules about statics did well. The rules about _limits_ of manufacture were too strict, because they came from price guides. The gaps lie where only a real arm can answer: heat, play, joint stiffness and years of use.

#recipe[*Do this with any open arm before you copy it.*
+ Compare the mass of its model with the stated or weighed mass.
+ Load its model. Calculate the shoulder torque, stretched out, with and without the load.
+ Compare with rated torque *and* peak torque. Write down how long the load may be held.
+ Multiply the play of each joint by its distance to the tool.
+ Follow the torque from motor to motor through every screw joint.
+ Read the problem reports. Look for the same problem from different people.
+ Count its CAD parts and the steps of its building guide against its parts list, and list what is missing before you order.
]

*How the test was limited.* Only the author of the rules carried it out, and the rules were known before. "Unclear" is therefore given whenever the evidence allows two readings. Holes of 2.4 to 2.62 mm were counted as M3 threads. For OpenArm, the load was placed at the stated reach of 606 mm. The seller's report on endurance tests of the reBot could not be read by our program and is not used.

= Exercises <sec:exer>

#table(columns: (auto, 1fr), H([Level], [Question]),
  [#lv("B")], [*1.* Which torque does a load of 2 kg need at 0.40 m? \ *2.* A wrist motor of 0.5 kg moves from 0.42 m to the elbow at 0.25 m. How much torque does the shoulder save? \ *3.* May a PLA bracket hold a motor that reaches 65 °C?],
  [#lv("E")], [*4.* Four screws M5, class 8.8, at 5.2 N m, friction 0.10, sit on a radius of 25 mm. Which torque does the flange hold with $mu$ = 0.15 between the faces? ($P$ = 0.8, $d_2$ = 4.48, $D_k$ = 7.0 mm) \ *5.* The distance of two ball bearings is doubled. What happens to their life? \ *6.* Why does 7075 not make the upper arm lighter?],
  [#lv("A")], [*7.* The shoulder stiffness of the example is doubled to 6,000 N m/rad. What is the new antiresonance? \ *8.* By how much does the total drop of 1.69 mm fall? \ *9.* When is a carbon tube a waste of money?],
  [#lv("P")], [*10.* An optimizer returns a design exactly at the limit of deflection. What do you check first? \ *11.* A calibration returns 11 values, and the matrix has rank 8. What may you report? \ *12.* Write one claim about your own arm that a dial gauge could refute.],
  end)

*Answers.* *1.* $2 dot 9.81 dot 0.40 = 7.8$ N m. *2.* $0.5 dot 9.81 dot 0.17 = 0.83$ N m. *3.* No: PLA softens at 55 °C. *4.* $F_V = 5200 \/ (0.127 + 0.260 + 0.350) = 7060$ N; $4 dot 0.15 dot 7060 dot 0.025 = 106$ N m. *5.* The force is halved, the life grows eightfold. *6.* Bending is governed by $E\/rho$, which is the same for both. *7.* $sqrt(6000 \/ 0.549) \/ 2 pi = 16.6$ Hz. *8.* By half of the shoulder's part: 0.53 mm, to 1.16 mm. *9.* When the drives cause most of the drop, as in the example. *10.* How often it fails if the uncertain values vary, and whether a better model confirms it. *11.* Only combinations of values that the data determine; or measure again with a load. *12.* It must name the arm, the load, the pose, the number and the limit.

= Checklists <sec:check>

#grid(columns: (1fr, 1fr), gutter: 12pt,
  recipe[*Before ordering parts*
  - ☐ torque table with own weight
  - ☐ rated *and* peak torque checked
  - ☐ payload written with distance *and* time
  - ☐ stiffness budget: largest item known
  - ☐ closed links, or plates connected
  - ☐ every bearing pair: distance and fits
  - ☐ screws: depth, torque, access
  - ☐ cable path drawn, bend radius checked
  - ☐ gripper: 10 to 20 times the weight
  - ☐ power for the hardest holding pose
  - ☐ first plug carries the full current
  - ☐ parts list counted against CAD model and guide
  - ☐ general tolerance, few tight ones
  - ☐ coating: masks and sizes
  - ☐ licence of copied open designs read],
  recipe[*Before the first run*
  - ☐ stop switch tested, with load
  - ☐ reference switches tested by hand
  - ☐ base bolted down
  - ☐ soft stop below the arm
  - ☐ all screws marked
  - ☐ cables free over the full range
  - ☐ torque and speed limits low
  - ☐ joint limits set in the program
  - ☐ zero angles set
  - ☐ expected values written down
  - ☐ nobody within reach])

= Limits and reproduction <sec:repro>

*Limits.* The example arm is calculated and not built. Joint stiffness, friction between faces, tolerances, reserve factors and the prices in the tool example are assumed. Typical material values are not guaranteed. The numbers of @sec:link on the reBot are calculated from its design files and not measured. Rules of thumb are starting values. This book does not replace the standards, the makers' catalogues, or a safety assessment. Several sources were read only as a summary or in part; none of the standards ISO 281, ISO 9283, ISO 10218 or VDI 2230 was read in full.

*Reproduction.* All calculated numbers: run `20261224-080657_study-cookbook` in `research/experiments`, program `tools/study_cookbook.py`. Drawings: `tools/cookbook_drawings.py`. Measured design files: run `20261224-065707_study-cad`. Case study (@sec:case): run `20261224-110118_study-open-arms`, programs `tools/study_open_arms.py` and `tools/open_arms_figure.py`, reports in `research/requirements/open_arm_reports.csv`; an earlier run (`20261224-105844`) is kept, but contains four errors that were then corrected. Parts lists (@sec:bom): run `20261224-115317_bom-coverage`, program `tools/bom_coverage.py`; every single line with its step is in the file `raw/lines.csv` of that run. Faze4 (@sec:faze): run `20261224-120543_bom-faze4`, program `tools/bom_faze4.py`; the earlier run `20261224-120351` has the same numbers for coverage, but sorted eight printed housings as covers. Links of the reBot (@tab:repair): run `20261224-090623_study-links`, program `tools/study_links.py`.

*Licences of the pictures.* @fig:plate, @fig:closed and the reBot section in @fig:sections were drawn from the files of Seeed Studio (CERN-OHL-W-2.0). The other contours are our measurements of published files.

#heading(numbering: none)[Sources]
All were opened or found by search on 24 December 2026.
#[#set text(size: 8.6pt); #set par(justify: false)
#set enum(numbering: "[1]", spacing: .5em)
#for (k, v) in S { enum.item(link(v.at(1), v.at(0))) }]
