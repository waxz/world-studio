// Build: typst compile --root . main.typ cad_lessons.pdf
#set document(title: "What Published CAD Files Teach about the Design of a Robot Arm")
#set page(paper: "a4", margin: (x: 2.3cm, y: 1.6cm), numbering: "1", number-align: center)
#set text(font: "New Computer Modern", size: 10.5pt, lang: "en")
#set par(justify: true, leading: 0.65em, spacing: 1em)
#set heading(numbering: "1.1")
#show heading.where(level: 1): it => { v(.8em); text(size: 14.5pt, it); v(0.3em) }
#show heading.where(level: 2): it => { v(0.4em); text(size: 11.8pt, it); v(0.1em) }
#show link: set text(fill: rgb("#1a4f8b"))
#show figure.caption: set text(size: 9pt)
#show figure.where(kind: table): set figure.caption(position: top)
#show figure.where(kind: table): set block(breakable: false)
#set table.cell(breakable: false)
#set table(stroke: none, inset: (x: 4pt, y: 4pt), align: left)
#show table: set text(size: 8.6pt)
#show table: set par(justify: false)
#show regex(" %"): "\u{00A0}%"
#let ex = counter("ex")
#let hand(title, body) = block(stroke: (left: 1.2pt + rgb("#777")), inset: (left: 10pt, y: 3pt, right: 2pt), width: 100%)[#ex.step() *Worked example #context ex.display()* (#title). \ #body]
#let good = rgb("#DDF0E8")
#let mid = rgb("#FFF3D6")
#align(center)[#set par(justify: false)
  #text(size: 16pt, weight: "bold")[What Published CAD Files Teach \ about the Design of a Robot Arm]
  #v(.3em)
  #text(size: 11.5pt)[A study of the 3D files of FANUC, ABB, KUKA and open-source arms]
  #v(.1em)
  Version 1, 24 December 2026]

*Summary.* The 3D files that robot makers publish were searched, downloaded where this is free, and measured. (1) ABB offers STEP files to everybody. FANUC offers surface meshes under an open licence, but no public STEP file was found. KUKA lists STEP files, but a free account is needed. (2) _The files of ABB and FANUC show only the outer shape._ They are filled bodies without gears, bearings or walls. Open projects publish the inside. (3) The own mass of six closed arms is 1.3 to 1.7 kg for each litre of outer volume, which gives a quick first estimate of mass. (4) In the reBot arm, motors are 46 % of the mass and metal parts 35 %. (5) The link plates of reBot have a sideways step of 15 mm. Without the spacer between them, this step makes the pair 9 times softer than straight strips. @sec:rules turns the results into ten design rules.

= Which files exist and who may use them <sec:files>

@tab:files lists the sources. All were opened on 24 December 2026. Addresses, versions, file sizes and checksums are in `research/requirements/cad_sources.csv`.

#figure(table(columns: (auto, 1fr, 1fr, auto), table.hline(),
  table.header([*Arm*], [*Files*], [*What they show*], [*Access and licence*]), table.hline(stroke: .5pt),
  [ABB IRB 1200, GoFa], [#link("https://library.abb.com/r?cid=9AAC407609")[STEP], one body for each moving link], [outer shape, mounting holes], [free; ABB copyright],
  [FANUC CRX, LR Mate], [#link("https://github.com/FANUC-CORPORATION/fanuc_description")[DAE and STL meshes]#";" no public STEP found], [outer shape], [free; Apache-2.0],
  [KUKA KR 6 R900-2], [#link("https://my.kuka.com/s/product/kr-6-r9002/01t58000004l6sKAAQ?language=en_US&tab=Downloads")[STEP, Parasolid, NX, SolidWorks]], [not opened], [free account needed],
  [KUKA KR 6 R900 sixx], [#link("https://github.com/ros-industrial/kuka_experimental")[DAE and STL meshes], made by ROS-Industrial], [outer shape], [free; BSD, Apache-2.0],
  [reBot B601], [#link("https://github.com/Seeed-Projects/reBot-DevArm")[STEP]: assembly and all parts], [inside and outside], [free; CERN-OHL-W-2.0],
  [OpenArm 2.0], [#link("https://github.com/enactic/openarm_hardware/releases/tag/2.0.0")[STEP]: assembly, part list], [inside; motors simplified], [free; CERN-OHL-S-2.0],
  [SO-101], [#link("https://github.com/TheRobotStudio/SO-ARM100")[STEP]: assembly and parts], [inside and outside], [free; Apache-2.0],
  [PAROL6], [#link("https://github.com/PCrnjak/PAROL6-Desktop-robot-arm")[STL] of printed parts], [printed parts only], [free; CERN-OHL-S-2.0],
  [Faze4], [#link("https://github.com/PCrnjak/Faze4-Robotic-arm")[STL], and STEP of three gear discs], [incl. printed gearboxes], [free; MIT],
  table.hline()), caption: [Sources of 3D files.]) <tab:files>

*What the licences ask.* ABB publishes its files for planning robot cells and states no open licence, so that copying the shapes into a product is not covered. The terms of KUKA were not read. CERN-OHL-S asks that a design made from the files is published under the same licence when it is passed on. CERN-OHL-W asks this for the changed parts themselves, but not for the machine around them. Apache-2.0 and MIT ask mainly that the notices are kept. _Learning a principle and drawing new parts is free in all cases._ This is a reading by engineers and not legal advice.

= What the closed arms show: volume, mass and shape <sec:closed>

*Method.* The volume inside the outer skin was measured for every link and for the base. A point counts as inside if lines from it meet the skin in at least five of six directions. On the 14 exact ABB bodies the largest error is 2.8 %.

#figure(image("figures/density.svg", width: 84%), caption: [Own mass divided by outer volume. Mass: data sheets. KUKA is missing, because no mass for the older "sixx" version was at hand.]) <fig:density>

The six values lie between 1.28 and 1.72 kg/L (@fig:density). Solid aluminium has 2.7 kg/L. An arm is therefore a shell with motors, gears and air inside. Industrial and collaborative arms do not form separate groups in this measure.

#hand[mass of an arm that exists only as a sketch][A sketch has an outer volume of 12 L. The mass to be expected is $12 dot 1.28 = 15$ kg to $12 dot 1.72 = 21$ kg. If a design target of 8 kg is set, either the volume must fall to about 5 to 6 L, or the arm must be built differently from all six arms measured here.]

#figure(image("figures/sections.svg", width: 100%), caption: [Middle section of the upper arm, all at the same scale: up is the lifting direction, across is the axis of the second joint. Closed arms: outline of the outer skin; the wall inside is not published. reBot: true metal section of the two plates.]) <fig:sections>

@fig:sections shows three shapes. The FANUC CRX-5iA and the UR5e are round tubes of 97 and 85 mm. A round tube is equally stiff in all directions, has no edges that press on a person, and carries twist well. GoFa is a half-moon that is deep in the lifting direction (132 mm) and thin along the joint axis (61 mm), so that its metal stands where the weight of the payload bends the arm. The three industrial arms are boxes. They measure only 98 to 105 mm in the lifting direction, but 137 to 227 mm along the joint axis. _Their greatest width thus does not serve the lifting of loads._ A likely reason is space for motors, gears and cables beside the joints. The files do not prove this. The box also changes along the arm: 65 % of the way along, the LR Mate is only 51 mm wide instead of 227 mm.

*What a repair manual adds.* The files hide the inside, but the public #link("https://library.abb.com/r?q=%22Product%20manual%22%20%22IRB%201200%22")[product manual of the IRB 1200] (946 pages) describes it. Base, lower arm and upper arm are aluminium, the gears are steel and cast iron (p. 904). The drive of axis 2 is exchanged as one unit: gearbox, motor, adapter and O-ring (p. 672). Axes 4 and 5 are driven through toothed belts (p. 143), so that these motors need not sit at the joint. Locking liquid for screws is named on more than 180 lines.

= What the open arms show: parts and mass <sec:open>

#figure(grid(columns: (1fr, 1fr, .4fr), gutter: 6pt, align: horizon, image("figures/rebot_full.png"), image("figures/rebot_metal.png"), image("figures/openarm.png")),
  caption: [Left: reBot B601-RS complete. Centre: without the printed parts (green). Right: one arm of OpenArm 2.0 without covers. Black: motors; orange: reBot link plates; gold: bearings. Pictures made from the CAD of Seeed Studio (CERN-OHL-W-2.0) and Enactic (CERN-OHL-S-2.0).]) <fig:open>

#figure(table(columns: (1fr, auto, auto), align: (left, right, right), table.hline(),
  table.header([], [*reBot B601-RS*], [*OpenArm 2.0, one arm*]), table.hline(stroke: .5pt),
  [Own mass, data sheet], [6.7 kg], [5.5 kg],
  [Motors with gears (with gripper)], [3.10 kg, 46 %], [3.80 kg, 69 %],
  [Metal parts, if all are aluminium], [2.33 kg, 35 %], [0.65 kg, 12 % #footnote[Joint parts J1 to J7 only; the metal of the gripper is not included.]],
  [Rest: plastic, screws, cables, bearings], [1.27 kg, 19 %], [1.05 kg, 19 %],
  [Screws and nuts], [173], [about 200 #footnote[Half of the screws of the whole two-arm model, stand included.]],
  table.hline()), caption: [Mass from exact CAD volumes and motor data sheets. The rest is a difference and not a measurement.]) <tab:mass>

The two arms use their metal very differently (@fig:open, @tab:mass). In OpenArm the motors stand in line, and _the motor housings are part of the structure_. Brackets of bent sheet, 1.5 to 2 mm thick, join one motor to the next. In reBot the motors hang between two machined plates, with cups and discs around them. It needs 3.6 times as much metal. The reach is also larger (0.754 m against 0.606 m), so that not all of the difference is a matter of style.

*Bearings.* In both arms a small bearing opposite the motor supports the second side of a joint. A joint held on both sides loads the motor's own bearing much less. reBot also has a flat thrust bearing of 78 mm outer diameter under the first joint. PAROL6 uses nine tapered roller bearings and one needle thrust bearing for its joints. The likely purpose is that the shafts of its bought gearboxes do not carry the arm.

#figure(image("figures/walls.svg", width: 84%), caption: [Wall thickness at 4,000 points of each part. Printed parts are drawn as full bodies; the slicer fills them with a lattice, so that their real wall is thinner.]) <fig:walls>

*Walls.* Three ways of making parts give three ranges (@fig:walls): sheet 1.5 to 2 mm, machined plates and cups 3 to 6 mm, printed parts 9 to 28 mm. Plastic is 20 to 30 times softer than aluminium. Printed parts therefore become blocks and not shells.

#figure(image("figures/cycloid.png", width: 56%), caption: [Cycloid discs of Faze4 (MIT licence), a gear that can be printed. Counted from the outline: 11, 15 and 27 lobes, which is also the gear ratio in the file name. The disc moves off centre by 1.2 to 1.5 mm.]) <fig:cyc>

= A closer look: two plates or one tube? <sec:plates>

reBot's upper arm consists of two plates, 3 mm thick and 40 mm wide, with 236 mm between the joints. In the middle both plates step inwards by 15 mm. A hollow printed box (ABS, 30 % filled) lies between them (@fig:plate). Four screws on each side hold it near its ends. The plates were calculated with finite elements: one joint is held, the other is loaded.

#figure(image("figures/rebot_plate.png", width: 50%), caption: [The two plates of the upper arm (orange) and the printed box between them (green).]) <fig:plate>

#figure(table(columns: (1fr, auto, auto, auto, auto), align: (left, right, right, right, right), table.hline(),
  table.header([*Design (aluminium)*], [*Mass*], [*Lifting direction*], [*Along joint axis*], [*Twist*]),
  [], [g], [mm per 100 N], [mm per 100 N], [mrad per 10 N m], table.hline(stroke: .5pt),
  [reBot plates, no spacer], [176], [1.21], [5.31], [30.5],
  [reBot plates, perfectly stiff spacer], [176], [0.78], [0.80], [1.6],
  [Two straight strips, no spacer], [195], [0.14], [3.31], [2.5],
  [Closed tube 67 #sym.times 65.5 mm, wall 0.83 mm], [176], [0.040], [0.039], [0.32],
  [Same tube, wall 2 mm], [417], [0.017], [0.017], [0.14],
  table.hline()), caption: [Movement of the elbow end. A small number means a stiff arm. The stiff spacer is an ideal case: it ties the middles of both plates together at three screws. The real printed box is held near its ends.]) <tab:stiff>

*The step is the weak point.* A straight strip resists a force in its own plane well. At the sloped part of the step, the same bending moment partly turns into twisting of a thin strip, and a thin strip resists twist badly. The pair becomes $1.21 \/ 0.14 = 9$ times softer in the lifting direction. A stiff spacer stops the twist of the arm (30.5 to 1.6 mrad), but recovers only a factor of 1.6 in the lifting direction.

*The tube is far better, but hard to build.* With the same mass it is 19 times stiffer than the best case of the plates. Its wall would be only 0.83 mm thick, which dents easily and cannot hold screws. The motors must also fit inside or at the ends. Plates are cheap, and motors slide in from the side. This is a likely reason why low-cost arms use them.

#hand[does it matter?][A payload of 3 kg presses with 29 N. The upper arm of reBot then bends at the elbow by about $0.29 dot 0.87 = 0.25$ mm with its printed box and $0.29 dot 1.15 = 0.34$ mm without it (later calculation, run `20261224-090623_study-links`). This is more than the stated repeatability of 0.1 mm. A steady bend repeats itself and can be corrected by calculation, so that it does not harm repeatability directly. It does matter for absolute accuracy, and for vibration.]

*Limits of the calculation.* The grip at the joints is ideal, and motors, screws and covers are left out. The method was tested on a plain bar: bending agrees with theory within 1 %, twist within 4 %. A finer mesh changes the plate results by about 1 %. No real arm was measured.

= Ten design rules <sec:rules>

The rules follow from the measurements above. Rules marked with (\*) are engineering judgement supported by the files, and not a measured result.

+ *Start from volume.* Estimate the mass as 1.3 to 1.7 kg per litre of outer volume, and check it early.
+ *Let the motor housing carry load.* OpenArm needs 0.65 kg of joint metal, reBot 2.33 kg. (\*)
+ *Prefer a closed section.* At the same mass a tube is about 19 times stiffer than reBot's plates.
+ *Choose the section by its load.* Deep in the lifting direction, as in GoFa, if gravity dominates; round, as in UR5e and CRX, if loads come from all sides or people touch the arm. (\*)
+ *Keep plates straight.* If a step is unavoidable, tie the plates to each other at the step.
+ *If two plates are used, close them into a box* with metal cross pieces instead of 15 to 30 % filled plastic. (\*)
+ *Support both sides of every heavily loaded joint* with a bearing opposite the motor. (\*)
+ *Move motors towards the base* where a belt can do the work, as in the wrist of the IRB 1200. (\*)
+ *Build each drive as one unit* that can be exchanged with its seal. (\*)
+ *Count the screws.* An arm has 170 to 200. Each needs locking liquid or another lock, and a known torque. (\*)

*First use in this project.* The upper arm of reBot is a good test object for the co-design study. Two changes are cheap to try: straight plates with a wider spacing, and a metal box in place of the printed one. *Both were calculated later* (run `20261224-090623_study-links`): with 2 kg at the stretched tool, both links together let the tool drop about 6.1 mm today, 0.96 mm with straight plates alone, and 0.59 mm with an aluminium tube between them. The files are in `research/closed-link`. A load test with a weight and a dial gauge can check it.

*What the files cannot answer.* Wall thickness, gear type and bearing size of the closed arms are not in the files. A cut-open or worn-out arm, or the spare-part lists, would be needed.

#v(.6em)
#text(size: 9pt)[*Reproduction.* Data: run `20261224-065707_study-cad` in `research/experiments/`. Programs: `tools/cad_parts.py` (reads STEP), `tools/study_cad.py` (measures, calculates, draws). Downloaded files stay on the local computer in `research/papers/cad_files/` and are not part of the repository.]
