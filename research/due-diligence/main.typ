// Build: typst compile --root . main.typ due_diligence.pdf
#set document(title: "Industrial, Collaborative and Open Robot Arms: A Due Diligence Report")
#set page(paper: "a4", margin: (x: 2.3cm, y: 2.3cm), numbering: "1", number-align: center)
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
#let g(x) = box(text(size: 7.4pt, weight: "bold", fill: rgb("#555"))[\[#x\]])
#let ex = counter("ex")
#let hand(title, body) = block(stroke: (left: 1.2pt + rgb("#777")), inset: (left: 10pt, y: 3pt, right: 2pt), width: 100%)[#ex.step() *Worked example #context ex.display()* (#title). \ #body]
#let good = rgb("#DDF0E8")
#let mid = rgb("#FFF3D6")
#let bad = rgb("#F8DDD3")
#let y(b) = table.cell(fill: good)[\+ #b]
#let m(b) = table.cell(fill: mid)[○ #b]
#let n(b) = table.cell(fill: bad)[– #b]
#let u(b) = table.cell(fill: rgb("#EEEEEE"))[? #b]

#align(center)[#set par(justify: false)
  #text(size: 16pt, weight: "bold")[Industrial, Collaborative and Open Robot Arms: \ A Due Diligence Report]
  #v(.3em)
  #text(size: 11.5pt)[Development, strengths and limitations of FANUC, ABB and KUKA arms compared with open-source arms under real working conditions]
  #v(.1em)
  Version 1, 24 December 2026]

*Summary.* This report compares three kinds of small robot arms with one set of questions and one scale of evidence. (1) _Industrial arms_ remain the best documented and the fastest. The price is a safeguard, a high mass and a closed system. Industrial robots also fail: for painting robots in a car plant, the mean time between failures was about 5,000 to 21,000 hours, well below the 60,000 to 80,000 hours that a paper names as recommended values. In a related study by the same authors, every robot was nevertheless available for more than 99 % of the time. (2) _Collaborative arms_ arose from industrial arms by adding contact sensing, certified safety software and lower speed. They do not remove the safety work; they change it. (3) _Open arms_ cost the least, are light, and can be examined, changed and repaired by their users. For none of the five open arms examined were stopping data, a certified safety function, a protection class or a record of shift work found. They are therefore suitable today for research, teaching and data collection, and for production only after tests by the user. No class is best in general. @tab:choice states which class fits which situation, and @tab:checks lists what a buyer should demand in writing.

= Scope and rules of a fair comparison <sec:rules>

*Question.* What can each class of arm be relied on to do in real work, how well is this known, and what is not known?

*Object.* Small arms with a payload of about 0.5 to 7 kg. The industrial and collaborative classes are represented by one pair of products each from FANUC, ABB and KUKA. Universal Robots is added, because it sold the first commercially successful collaborative arm, and the Fairino FR5 as an example of a low-cost collaborative arm. The open class is represented by the reBot B601, OpenArm, PAROL6, AR4 and SO-101. Large industrial robots are outside the scope; conclusions about them must not be drawn from this report.

*Rules.* The following rules were applied to all classes alike.

+ Every class is asked the same questions (@tab:conditions), and for each class both strengths and limitations are stated.
+ Every important statement carries a grade: #g("A") independent study, peer-reviewed measurement or official statistics; #g("B") technical document, legal text, licence, price list or formal notice of a company, or an organization's account of its own history; #g("C") press release, advertising, reseller, press, preprint review, survey by an interested party, or a test or estimate by the developers; #g("D") a report by a single user; #g("N") searched for and not found.
+ "Not found" does not mean "does not exist". It means that a buyer would have to ask.
+ A statement by a manufacturer is treated in the same way, whether the manufacturer is a large company or an open project.

*Known sources of bias.* Three are important for the reader. First, the authors work with the reBot arm and therefore have an interest in open arms. Secondly, _the faults of open arms are visible because their projects keep public lists of faults_, whereas FANUC, ABB and KUKA handle faults between customer and service. A larger number of visible faults is therefore no evidence of lower quality. Thirdly, the evidence for industrial arms covers decades, that for the reBot about one year.

= From the industrial to the collaborative arm <sec:evolution>

#figure(placement: auto, image("figures/timeline.svg", width: 100%),
  caption: [Milestones. For open arms, the year in which the public repository was created is shown. Sources: text of @sec:evolution.]) <fig:time>

== Phase 1: the machine behind the fence (1961 to about 2000)

The first robot in industry, the hydraulic Unimate, began work at General Motors in 1961 @famulus #g("C"). Around 1973 the form appeared that is still used today: a jointed arm with electric motors. KUKA presented the six-axis FAMULUS in 1973 @famulus #g("C") @kukahist #g("B"). ASEA, today ABB, showed the IRB 6 in public in October 1973 and took the first order at the end of that year @abbirb6 #g("B"). (The dates of the companies are their own accounts; each of them claims a "first" for itself.)

The technical concept is a small, fast motor with a high gear ratio, about 100:1, in a stiff and heavy structure. It provides precision and permits continuous holding of a load with little heat. It also produces the central disadvantage: the arm does not feel contact, and the rotating motor acts at the joint with the square of the gear ratio, so that a person who is struck meets a large effective mass. The solution was to separate people and robots by a fence.

== Phase 2: the arm that senses contact (1995 to 2015)

Different companies solved the problem of contact in different ways.

- *KUKA: torque sensors in every joint.* The approach came from public research. The German Aerospace Center (DLR) completed its first light arm in 1995 and licensed the third generation to KUKA in 2004; the LBR iiwa followed in 2013 @dlrlwr #g("B"). The predecessor LBR 4 had assembled more than 500,000 axle gearboxes at Mercedes-Benz by December 2012 @dlrlwr #g("B").
- *Universal Robots: low price and simple use.* The first UR5 was sold in December 2008 and was operated without a fence @urhist #g("B"). This company created the market that the established manufacturers entered later.
- *ABB: small, light and padded.* The two-armed YuMi followed in April 2015 @yumi #g("C"), and the single arm GoFa, with a torque sensor in each joint, in February 2021 @gofa2021 #g("C").
- *FANUC: contact stop for an existing kind of robot.* The CR-35iA of 2015 carries 35 kg, stops on contact and has a soft green cover @cr35 #g("C"). The lighter CRX series came later.

== Phase 3: from the "collaborative robot" to the collaborative application (since 2016)

The technical specification ISO/TS 15066 gave limits for contact in 2016. The revised ISO 10218 of 2025 includes its content, adds requirements for cybersecurity @iso2025 #g("C") and no longer uses the term "collaborative robot": only an _application_, after verification, can be collaborative @hamrikova2026 #g("A"). An arm with contact sensing and a sharp tool is not a safe application. This correction applies to the advertising of every manufacturer, and equally to the frequent opinion that a light open arm is safe because it is light.

== What the change gained and what it cost

#figure(placement: auto, image("figures/changes.svg", width: 100%),
  caption: [From the industrial to the collaborative product of the same manufacturer. Pairs: LR Mate 200iD and CRX-5iA @lrmatemanual @crxmanual; IRB 1200-5/0.9 and GoFa 5 @irb1200 @gofasheet; KR 6 R900-2 and LBR iisy 6 R1300 @kr6 @iisy6. Open arms from left to right in the middle panel: OpenArm @openarm (load held for one minute), SO-101 (no load condition given), reBot (load valid at 70 % of the reach) @rebot, AR4 @ar4, PAROL6 @parol6. No repeatability was found for OpenArm and SO-101. All values are statements by makers or resellers. The controller is not included in the mass.]) <fig:changes>

@fig:changes compares three pairs of products. The pairs were chosen as neighbours in size, but they are not identical (the KUKA pair has rated payloads of 3 and 6 kg), and they are examples rather than a statistical sample.

- *Reach increased* in all three pairs, by 5 to 44 %.
- *Mass did not always decrease.* ABB halved the own mass per kilogram of rated payload, and for KUKA it fell from 18.3 to 7.7 kg (from 8.2 to 6.7 kg if the maximum payloads are used). For FANUC it increased from 3.6 to 5.0 kg.
- *Precision decreased for FANUC and KUKA*, from 0.01 to 0.03 mm and from 0.02 to 0.05 mm. For ABB the maker states 0.02 mm for the GoFa, which is slightly better than the IRB 1200; a reseller states 0.05 mm. "Cobots are imprecise" is therefore not a fair general statement.
- *Speed decreased clearly near people.* The CRX-5iA is limited to 1 m/s while its contact stop is active; with a separate area sensor, 2 m/s are possible, but then without the contact stop @crxmanual #g("B").

#hand[what the lower speed costs][
  KUKA states 150 cycles per minute for the KR 6 R900-2, 0.40 s for a path of 25 mm up, 305 mm across and 25 mm down and the way back, with 1 kg @kr6 #g("B"). The path is $2 dot (25 + 305 + 25) = 710$ mm. At a constant 1 m/s, without time for acceleration or gripping, the same path takes at least $0.71$ s, or 1.8 times as long. At 0.25 m/s it takes at least $2.84$ s, or 7 times as long.

  _Fair reading:_ with one cycle per second, 0.25 m/s is impossible, and at 1 m/s only 0.29 s remain for acceleration and gripping. With an area sensor and 2 m/s the lower limit is 0.36 s, so that the disadvantage becomes much smaller. In the loading of a machine tool that cuts for 60 s, the difference of 0.3 to 2.4 s is almost irrelevant.
]

= Strengths and limitations of each class <sec:classes>

== Industrial arms: FANUC LR Mate, ABB IRB 1200, KUKA KR AGILUS

*Strengths.* Repeatability of 0.01 to 0.025 mm @lrmatemanual @irb1200 @kr6 #g("B"), short cycle times, and versions for harsh environments: the LR Mate has IP67 and the KR 6 R900-2 has IP65/IP67 #g("B"). (The IRB 1200 has IP40 in its standard version and IP67 as an option @irb1200 #g("B"). IP67 does not mean resistance to every liquid: the LR Mate manual excludes, among others, chlorine-based cutting fluids @lrmatemanual.) Maintenance is specified: for the LR Mate, new grease after 4 years or 15,360 hours. Stopping time and angle are published @lrmatemanual #g("B").

*Limitations.* At full speed and payload the base joint of the LR Mate turns another 82° within 0.35 s after a power-off stop @lrmatemanual #g("B"). A fence or a sensor is therefore required. The ratings must be read carefully as well: the KR 6 R900-2 is designed for a _rated_ payload of 3 kg, and 6.7 kg is the maximum under favourable conditions @kr6 #g("B"). The controller is closed. A long product history is no protection against security faults: researchers took over an ABB controller remotely in 2017 and reported this to the maker @quarta2017 #g("A"). (A comparable study of open arms was not found; nothing follows from this in their favour.)

*Reliability: recommended values and field data.* The available data are few and concern painting and other robots in car plants.

#hand[what the field data mean][
  An analysis of seven years of maintenance data gives a probability of 15 to 62 % that a painting robot runs for 10,000 hours without failure @paint2015 #g("A"). With a constant failure rate, as assumed in the paper, $R = e^(-t\/"MTBF")$, so that
  $ "MTBF" = (-10000 "h")/(ln 0.15) = 5300 "h" quad "to" quad (-10000 "h")/(ln 0.62) = 20900 "h". $
  A related paper states 5,280 h for the worst robot of a line and mentions 60,000 h (FANUC) and 80,000 h (ABB) as recommended values @arpn2017 #g("A")#";" a document of the makers with these values was not found. In continuous operation (8,760 h per year), 5,300 h means one failure in about seven months.

  _Fair reading:_ in the same research the _lowest_ availability of a robot was 99.41 % @majid2015 #g("A"). If both values applied to one robot, a failure would cause about $5280 dot 0.0059 \/ 0.9941 = 31$ h of downtime, which is neither negligible nor dramatic. A high availability thus does not require rare failures; it requires service and spare parts. All three papers have the same authors, and painting is a severe use. The result must not be transferred directly to other plants.
]

An older study of about 200 robots attributes nearly half of the failures to position errors and a quarter to the drives @starr1999 #g("A").

== Collaborative arms: FANUC CRX, ABB GoFa, KUKA LBR iisy, UR5e

*Strengths.* Certified safety functions: contact stop of the CRX-5iA @crxmanual, 17 configurable functions of the UR5e @ur5esheet, category 3 and performance level d for the LBR iisy @iisy6 (all #g("B")). Stopping data are published for the CRX and the UR5e @ur5emanual #g("B"). A predecessor, the LBR 4, worked for years in series production, although in fully automated assembly and not together with people (@sec:evolution). Independent shift data for the four products named above were not found #g("N"). Low-cost suppliers have reduced the price considerably: the Fairino FR5 carries 5 kg, costs from 4,900 EUR @fr5price #g("C") and also has published stopping data @fairinomanual #g("B").

*Limitations.*
- _Speed._ If a part of the body can be clamped, only 0.13 m/s would be permitted for the UR10e and 0.16 m/s for the KUKA iiwa over the whole workspace @contactlimits #g("A"). This is the hardest case and does not apply to every application.
- _Safety remains work._ In a European survey with 203 participants, 53 % of those with experience in risk assessment consider present safety technology for fenceless robots inadequate. Interviewed experts attribute over 20 % of the engineering effort in large companies to safety @ipa2025 #g("C"). (The survey also covers mobile and humanoid robots, and the institute develops safety tools.)
- _Mass and price._ The models for 5 kg weigh 20 to 28 kg, the LBR iisy 6 46 kg. Established products of 3 to 12.5 kg payload cost about 18,000 to 38,000 EUR in the shops read, the UR7e 30,619 EUR @ur7eprice #g("C").
- _Heat and unwanted stops exist here too._ The CRX manual warns that some motion programs may overheat the robot @crxmanual #g("B"). One user reported many more protective stops after the change to a newer UR model @urforum #g("D").
- _Maker claims._ "8 years zero maintenance" for the CRX is based on accelerated tests by the maker @crxclaim #g("C")#";" no test report was found #g("N").

== Open arms: reBot, OpenArm, PAROL6, AR4, SO-101

"Open" is used here for arms whose essential design files or software are published. The degree differs, and so do the technologies: reBot and OpenArm use strong motors with mostly low gear ratios, PAROL6 and AR4 stepper motors, and SO-101 hobby servos. These must not be judged as one product.

*Strengths.*
- _Price._ The assembled reBot B601-RS costs 1,799 USD @rebot #g("B").
- _Mass._ The reBot weighs 6.7 kg for 2.5 kg of payload (at 70 % of the reach) or 2.7 kg per kilogram. OpenArm (1.3) and SO-101 (1.4) are lower still, but with a load for one minute only and without a stated load condition. This is not a property of all open arms: the PAROL6 needs 11 kg per kilogram.
- _Freedom to examine, change and repair._ Since May 2026 the reBot hardware has been licensed under CERN-OHL-W and the software under Apache 2.0, which permits commercial use @rebot #g("B"). Faults are treated in public: a broken cable in joint 2 of the OpenArm led to a published design change @openarm309 #g("B"). No equivalent possibility exists for a user of the closed arms.
- _Independent experience exists._ The South African research organization CSIR built an AR3, the predecessor of the AR4, for its learning factory and judged it satisfactory for teaching and possible for a small production line @csir #g("A").

*Limitations.*
- _Precision._ The same CSIR paper measured a repeatability of 0.22 to 2.33 mm depending on the axis, where 0.2 mm is specified, and reports play in the joints, slipping pulleys and an extremely hot motor in joint 4 @csir #g("A"). (Printed parts were at first not made according to the manual.) For the SO-101 servo, a user measured about 1° of play where at most 0.5° is specified @so134 #g("D").
- _Continuous load._ The 4.1 kg of the OpenArm are held for one minute @openarm #g("B"). The Berkeley Blue, a research arm with low gear ratios, can hold 2 kg at full reach for about 2 minutes, followed by 7 minutes of rest, according to an estimate by its developers @gealy2019 #g("C").
- _Power failure._ A user reports that the reBot B601-DM drops when power is lost @rebot91 #g("D"). To be fair, this is not limited to open arms: the closed and more expensive Kinova Gen3 has no brakes either and sinks slowly @gen3 #g("B").
- _Quality of single units._ On one new reBot B601-RS, joint 2 did not work; a replacement was offered @rebot90 #g("D").
- _Missing evidence._ No stopping data, certified safety function, protection class, or report of full shifts in a factory was found for any of the five arms #g("N").

= Comparison under real working conditions <sec:conditions>

#figure(
  table(columns: (1.05fr, 1.25fr, 1.25fr, 1.15fr, 1.4fr), stroke: .5pt + white,
    table.header([*Condition*], [*Industrial*], [*Collaborative, established*], [*Collaborative, low-cost (FR5)*], [*Open*]),
    [Fast, exact series work], y[0.01 to 0.025 mm; 150 cycles/min], m[0.02 to 0.05 mm; slower near people], m[0.02 mm (reseller)], n[0.1 to 0.2 mm for three arms; a self-built AR3 was up to 12 times worse than specified],
    [People nearby], n[fence or sensor needed], y[certified functions; risk assessment still needed], m[stopping data published; certificate to be requested], n[no certified function or stopping data found],
    [Shift work with load], y[decades of use, failures documented; rated load can be below the maximum], m[LBR 4 in series production; no independent shift data; heat warning (CRX)], u[no independent data found], n[load valid for a minute or part of the reach; no shift record found],
    [Dust, coolant, water], y[IP65 to IP67 (IRB 1200: option); check the liquid], m[IP54 (UR5e, iisy 6), IP67 (CRX)], m[IP54; IP65 option], n[no class found],
    [Room temperature], m[0 to 45 °C stated (KR 6)], m[0 to 45 or 50 °C stated], m[0 to 45 °C (reseller)], m[−20 to 50 °C stated (reBot only)],
    [Failure and repair], m[failures every 5,000 to 21,000 h, yet 99 % available (painting robots)], u[no independent field data found], u[no data found], m[cheap parts and own repair; frequency unknown],
    [Power failure], y[brakes (LR Mate)], y[brakes (UR5e)], u[not checked], n[reBot DM drops],
    [New or changing tasks], n[trained staff needed], y[hand guiding, simple programming], y[as established class], m[flexible for programmers; hard for others],
    [Learning and motor-level control], n[closed controller], m[partly, by special interfaces], m[partly], y[full access],
    [Purchase price], m[17,500 USD (estimate)], n[about 18,000 to 38,000 EUR], y[from 4,900 EUR], y[122 to 1,888 USD (6,500 USD for two OpenArms)],
    [Security of supply], m[long service; ownership changes], m[one maker closed; models withdrawn], u[not examined], m[files remain; support by few people],
    [Proof for authorities], y[documents from the maker], y[documents from the maker], m[to be requested], n[the user must produce it],
  ),
  caption: [The same twelve questions for all classes. + favourable, ○ mixed, – unfavourable, ? no sufficient evidence. No independent test of the stated temperature ranges was found for any class. All precision values except the AR3 are stated by makers or resellers. The signs are assessments by the authors on the basis of @sec:classes and the register of evidence; they must not be added up, because the conditions have a different weight in every application.]) <tab:conditions>

== Price and the cost of standing still

The purchase price is only one part of the cost. Safety work, gripper, integration and standing still are added. For these no comparable published figures for all classes were found #g("N"). The following calculation therefore uses an assumption, which the reader should replace.

#hand[how long the price advantage lasts][
  Assume that one hour of stopped production costs 100 USD. The reBot costs 1,799 USD, the FR5 $4900 dot 1.0678 = 5232$ USD, the LR Mate about 17,500 USD (estimate) and the UR7e $30619 dot 1.0678 = 32695$ USD. The price advantage of the reBot is used up after

  - $(5232 - 1799) \/ 100 = 34$ hours of additional stops compared with the FR5,
  - $157$ hours compared with the LR Mate, and
  - $309$ hours compared with the UR7e.

  _Fair reading in both directions:_ in production, 34 hours are about four shifts, so that the real competitor of a light open arm is the low-cost cobot and not the FANUC. In a laboratory, a stop costs little and the open arm keeps its advantage.
]

== Safety, accidents and responsibility

*Accidents.* A study according to the US statistics of fatal injuries found 41 deaths related to robots from 1992 to 2017; 83 % involved stationary robots, many during maintenance @layne2023 #g("A"). A second study found 77 severe accidents from 2015 to 2022 @sanders2024 #g("A"), and in 369 Korean accidents 43 % occurred during maintenance @korea2021 #g("A"). These studies do not separate the classes. _No rate per robot can be calculated, so it cannot be concluded that one class is safer._ What follows for all classes is that maintenance is a main danger, and open arms are opened by their users particularly often.

*Distance to people.* From published stopping data, the main report calculates the distance that must be kept from a person who walks towards the arm (method of @marvel2017): 2.3 m for the LR Mate and 0.9 to 1.3 m for the UR5e, both at full speed. For the open arms the calculation is impossible, since the data are missing. This does not prove that they are dangerous; it means that safety cannot be demonstrated.

*Responsibility.* Under the EU Machinery Directive, a person who builds a machine _for own use_ is also a manufacturer and must assess it before use; machines built for research and for temporary use in laboratories are excluded @directive #g("B"). Regulation (EU) 2023/1230 replaces the directive from 20 January 2027 @regulation #g("B"). Its full text could not be opened and must be checked. In practice, a university laboratory may be able to use an open arm under the exclusion, whereas a factory that builds the same arm takes over duties that FANUC, ABB or KUKA would otherwise perform in part. An integrator has duties for the complete cell in every case.

*A possible opportunity for light arms.* The 2025 standard introduces a class I for robots with a moving mass of up to 10 kg, a force of up to 50 N and a speed of up to 250 mm/s, with a lower required safety level @iso2025 #g("C"). The reBot, with 6.7 kg, is below the mass limit. Whether force and speed can be limited reliably has not been shown.

== Dependence on the supplier

All classes carry a risk, but of a different kind.

- *ABB* signed the sale of its robot division to SoftBank in October 2025 @abbsale #g("B"). In November 2026 China prohibited the Chinese part, and the sale had not been closed @abbchina #g("C"). Changes to service were not announced.
- *KUKA* has belonged completely to the Chinese Midea group since November 2022 @squeeze #g("B").
- *Collaborative arms:* Rethink Robotics, a pioneer with Baxter and Sawyer, closed in 2018 @rethink #g("C"). ABB's SWIFTI, introduced in 2021, is being phased out @swifti #g("B").
- *Open arms:* the reBot repository is 13 months old and depends mainly on one company. If support ends, the files remain usable. This is a real advantage, but motors are bought parts, and a file does not replace a spare motor.

= Decision guide <sec:choice>

#figure(
  table(columns: (1.35fr, 1.2fr, 2.2fr),
    table.header(table.hline(), [*Situation*], [*Preferred class*], [*Reason, and when the choice changes*], table.hline(stroke: .5pt)),
    [Large series, short cycle, one product], [industrial], [speed and precision; a fence is acceptable. Changes if the space for a fence is missing],
    [Coolant, dust or washing], [industrial, or a cobot with IP67], [protection class in writing. No open arm examined qualifies],
    [Small series beside people, little own expertise], [collaborative, established], [certified functions and service. Changes if the task is fast],
    [The same with a small budget], [collaborative, low-cost], [published stopping data (FR5) for about 5,000 EUR. Request certificate and terms for spare parts first],
    [Research in control, force and learning], [open with low gear ratio], [full access and low price. A closed arm is better if results must be compared with a well-known platform],
    [Teaching mechanics and programming], [open, stepper or servo], [price, repair, insight. A small cobot is better for training in factory practice],
    [Collecting demonstrations for robot learning], [open], [several arms for the price of one. Check heat and play over a full day],
    [Production with an open arm], [only as a pilot], [permissible to try behind a safeguard, with tests 1 to 6 of @tab:checks, own spare parts, and own responsibility],
    table.hline()),
  caption: [Choice by situation. Assessment by the authors from @tab:conditions.]) <tab:choice>

#figure(
  table(columns: (.25fr, 1.9fr, 1.2fr, 1.2fr),
    table.header(table.hline(), [], [*Demand in writing, or measure*], [*Known for*], [*Open for*], table.hline(stroke: .5pt)),
    [1], [payload with position, duration, room temperature and gripper mass], [partly for all], [reBot (duration)],
    [2], [stopping time and distance at the speed and load of the task], [LR Mate, CRX, UR5e, FR5], [KUKA sheets read; all open arms],
    [3], [behaviour at power failure: brake or drop], [LR Mate, UR5e, reBot DM], [other arms],
    [4], [certificate for the safety functions, with standard and level], [CRX, UR5e, iisy], [FR5; all open arms],
    [5], [repeatability when warm, after several hours under load], [no arm], [all arms],
    [6], [number of hours tested, and failures], [no arm; the CRX claim has no published report], [all arms],
    [7], [price and delivery time of a joint, and years of supply], [not checked], [all arms],
    [8], [owner of the company, contract if the owner changes], [ABB, KUKA], [other makers],
    [9], [licence for commercial use and for changes], [reBot], [each other open arm],
    table.hline()),
  caption: [Checks before a purchase. Points 5 to 7 are open for _every_ class. "Known" refers to the documents read.]) <tab:checks>

= Verdict and limits <sec:verdict>

*Verdict.* The industrial arm has not been replaced by the collaborative arm; the collaborative arm opened a second field of use, in which nearness to people and simple setup are more important than speed. The open arm opens a third field, in which access and price are most important. It is not a cheaper industrial arm. Conversely, a well-known name does not replace evidence. No manufacturer, of closed or of open arms, publishes proof for everything it states, and independent field data on failures were found for industrial arms only.

*Which evidence would change this verdict?* For open arms: published stopping data, a payload valid for a shift, and 1,000 or more hours with a list of failures. For collaborative arms: independent field data. For industrial arms: newer and broader data from more than one group of authors.

*Limits.*
- An independent check of the draft found 15 points, among them an unfair comparison of the KUKA payloads and unequal grading; all were corrected. The check was made by a second AI reader and not by a human expert.
- The report is based on documents. No arm was tested for it, and no company was asked for comment.
- The three pairs of products are examples. Prices come from resellers or estimates, and it was not always stated whether a controller is included.
- Five papers were read as abstracts only: @paint2015, @majid2015, @starr1999, @layne2023 and @sanders2024. For YuMi, only an extract of the press release was read. The texts of ISO 10218 and of Regulation 2023/1230 were not read.
- This is no legal or safety approval. Each installation requires its own risk assessment.

*Seen but not used.* The following statements appeared in search results, but the original could not be opened: that companies with cobots have _more_ accidents (Korean study, 2025); a gearbox life of 20,000 to 40,000 hours in ABB manuals; a cobot cell that needed a fence for full speed; and a cobot share of about 11 % of installations in 2025. They are listed so that they can be checked, and no conclusion is based on them.

#[#set text(size: 8.8pt); #set par(spacing: 0.7em, justify: false)
#bibliography("refs.bib", style: "ieee", title: "References")]

#pagebreak()
#heading(numbering: none)[Appendix: Register of evidence]
All statements with class, direction and grade. The full list with links and notes is in `research/requirements/diligence_evidence.csv`; the calculations are in run `20261224-061754_study-diligence`, repeated by `tools/study_diligence.py`.
#let E = csv("evidence.csv").slice(1)
#[#show table: set text(size: 7.6pt)
#table(columns: (auto, auto, auto, auto, auto, 1fr), inset: (x: 3pt, y: 2.6pt),
  table.header(table.hline(), [*No.*], [*Class*], [*Direction*], [*Topic*], [*Grade*], [*Statement*], table.hline(stroke: .5pt)),
  ..E.map(r => (r.at(0), r.at(1), r.at(2), r.at(3), r.at(4), if r.at(6) == "" { r.at(5) } else { link(r.at(6).split(" ; ").at(0), r.at(5)) })).flatten(),
  table.hline())]
