#import "lib.typ": *
= Introduction <sec:why>

== Background and motivation

The mechanical design of a robot arm is commonly described by payload, reach and cost. These quantities are meaningful only in relation to the work that the arm is intended to perform. An arm that is optimized for an unsuitable task has little practical value. This report therefore begins with the application and derives the requirements for motors, transmissions and links from it.

Three application areas are considered.

*Warehouses.* In order picking, a worker moves along shelves, removes items and places them into a carton. In a clothing distribution centre in the United States, one pick took about 45 s, including walking @batt2018. For the reverse operation, the filling of shelves, a company reports a rate of 243 items per hour at one site of a large online retailer, which corresponds to one item every 15 s @hudson2025. Shelf heights range from 11 to 169 cm above the floor, and the range between 60 and 120 cm is ergonomically preferable for human workers @lavender2021.

*Factories.* Factory work is characterized by short, repeated operations. A German study of 25 applications of lightweight robots reports that half of the handled parts had a mass of 0.25 kg or less and that a typical cycle took 20 s @bauer2016. Of the 21 application data sheets, nine specify three shifts per day, two specify "two to three", six specify two, and four specify one or "one to two".

*Workshops.* In machine tending, a worker loads a blank into a machine, waits for the end of the process, and removes and inspects the part. Batches are small: in a survey of 183 machine shops in the United States, 63 % described their work as "low volume, high mix" @mms2011. Robots are used here mainly to extend the operating time without personnel, for example by 2 to 4 hours each evening @mmspartial.

== Adoption of robots and reported barriers

In 2025, 603,307 industrial robots were installed worldwide, an increase of 11 % over the previous year @ifr2026. *Collaborative robots* (cobots), which are designed for operation close to people, accounted for about 66,000 units, or 11 % @ifrcobot2026. In North America their share of orders was 19.6 % @a3orders2025. The two shares refer to different quantities, installations and orders, and are not directly comparable.

Adoption depends strongly on company size. In the European Union, 4.6 % of small enterprises used at least one robot in 2022, compared with 25.8 % of large enterprises @eurostatrobots. The share of small enterprises did not increase between 2018 and 2022. @tab:voices summarizes published surveys on the reasons.

#figure(
  table(
    columns: (1.7fr, 1.5fr, 2.8fr),
    table.header(table.hline(), [*Respondents*], [*Subject*], [*Result*], table.hline(stroke: .5pt)),
    [US firms without robots, official survey @acemoglu2022], [reasons for non-adoption], [50 % state that robots are not applicable to their work; 7 % state that robots are too expensive],
    [81 German manufacturers @kopp2020, more than half of the answers from large firms], [success factors (scale 1 to 5)], [safety 4.83, reliability 4.81, purchase cost 3.60],
    [135 companies in the UK @makeuk2023], [barriers], [skills 48 %, integration 41 %, cost 38 %],
    [users in the UK, survey by a suppliers' association @automateuk2024], [barriers], [cost 72.6 %],
    [3 Swedish small-batch manufacturers @lofving2018], [requirements], [reprogramming within a couple of minutes; mobility; operation without fences],
    [203 experts in Europe @ipasafety2025], [safety], [safety work can exceed 20 % of the engineering effort; 53 % consider present safety technology insufficient],
    table.hline(),
  ),
  caption: [Published surveys on the adoption of robots. The surveys differ in population and question, and therefore in the barrier that is ranked first. The two UK results are known from press reports only.],
) <tab:voices>

Two further observations limit the benefit that can be expected from an improved _arm_:

- *The arm accounts for only about one third of the system cost* according to the German study @bauer2016. A guide published in the United States estimates integration at about three times the price of the cobot, although cases with much lower cost are also reported @nistsme. A less expensive arm that requires more integration effort therefore offers no advantage.
- *Many production stops are not caused by the arm.* In one robotic welding plant, 50 of 460 faults logged over three years were classified as "robot stuck" @welding2025; water, clamps and sensors accounted for most of the remainder. These data refer to large industrial robots and not to cobots.

Labour shortage is an additional driver. At the end of 2024 it limited production for 18 % of industrial employers in the European Union @council2025. This indicates a demand for automation, but it does not demonstrate that a low-cost arm is the appropriate solution.

== Problem statement and scope

The surveys identify safety, reliability, ease of changeover and long unattended operation as the main needs of users. Mechanical design can influence only a part of these. Four properties are examined in this report: the payload, the duration for which a load can be handled without overheating, the distance travelled after a stop signal, and the sensitivity to external contact. Programming, end effectors and safety certification are outside the scope, although they may have a greater influence on adoption.

The central problem is stated as follows: _which combination of motors, gear ratios, transmissions, springs, link dimensions and mounting geometry allows a lightweight, low-cost arm to fulfil documented requirements of real handling work, and how can this be verified?_

== Research questions and structure of the report

The report is organized as a sequence of stages (@fig:chain). Each stage answers one question, documents the evidence, and provides the input of the following stage:

#[#set enum(numbering: n => [*RQ#n*])
+ Which masses, distances, forces and cycle times characterize the work? (@sec:needs)
+ Which existing arms satisfy these requirements according to their published data, which requirements remain uncovered, and why is further research needed although many types of arm exist? (@sec:robots, in particular @sec:cases, @sec:classes, @sec:cad and @sec:need)
+ Which task and which arm are suitable as a case study, and which limits must be satisfied? (@sec:case)
+ How do the task requirements translate into requirements for each joint? (@sec:problem)
+ Which design solutions are known, and which questions remain open? (@sec:related)
+ Which design changes, alone and in combination, satisfy the requirements? (@sec:method and @sec:results)
+ What is new, and which measurements could refute the result? (@sec:claim and @sec:plan)
]

#figure(
  image("../figures/v7_chain.svg", width: 100%),
  caption: [Structure of the investigation. Each stage provides the input of the next. The dashed line denotes the feedback from measurements, which is planned but not yet carried out.],
) <fig:chain>

Each chapter opens with its research question and input, and closes with its finding, the evidence, and the output to the next stage. Worked examples illustrate the equations with the values of one arm pose. All principal statements are listed with their evidence in @sec:register.

#endbox[Repetitive handling of light objects is common, and robots are rarely used by small enterprises. Cost is one of several barriers; reliability and safety are named at least as often.][Official statistics and surveys, listed with address, sample size and limitations in `research/requirements/market.md`. Market forecasts of robot manufacturers are not used.][The work must be described by measurable quantities: mass, distance, force and time.]
