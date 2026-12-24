#import "lib.typ": *
= Why this matters: real work and its robots <sec:why>

#startbox[Is there work in factories, warehouses and workshops for a light, low-cost robot arm, and what keeps firms from using one?][Nothing. This is the start of the chain.]

This report is about the design of robot arms. But it does not start with motors. It starts with work, because an arm that is well designed for the wrong job has no value.

#figure(
  image("../figures/v6_chain.svg", width: 100%),
  caption: [The chain of this report. Every step answers one question and hands a result to the next step. The dashed line is the work that is still to be done.],
) <fig:chain>

== What the work looks like

*In a warehouse* a person walks along shelves, takes an item, puts it into a carton, and goes to the next. In one clothing centre in the USA one pick took about 45 s, walking included @batt2018. At one site of a large web shop, people who _fill_ shelves placed 243 items per hour, one every 15 s; this is the company's own number @hudson2025. Shelves reach from 11 to 169 cm above the floor; between 60 and 120 cm is best for people @lavender2021.

*In a factory* a worker repeats one short job. German researchers studied 25 uses of light robots in 2016. Half of the carried parts weighed 0.25 kg or less, a typical cycle took 20 s. Of 21 data sheets, nine name three shifts a day, two "two to three", six two, and only four one or "one to two" @bauer2016.

*In a workshop* a person loads a blank into a machine, waits, takes out the part and checks it. Then the job changes. In a survey of 183 US machine shops, 63 % called their work "low volume, high mix" @mms2011. A robot is used there mainly to run some hours without a person, for example 2 to 4 hours each evening @mmspartial.

== Who uses robots, and who does not

In 2025, 603,307 industrial robots were installed worldwide, 11 % more than the year before @ifr2026. *Cobots*, robots made to work close to people, were about 66,000 of them, or 11 % @ifrcobot2026. In North America their share of the orders was higher, 19.6 % @a3orders2025. The two shares count different things and must not be mixed.

The use depends strongly on the size of the firm. In the European Union 4.6 % of the small firms used any robot in 2022, but 25.8 % of the large ones @eurostatrobots. The share of small firms did not grow between 2018 and 2022.

#figure(
  table(
    columns: (1.7fr, 1.5fr, 2.8fr),
    table.header(table.hline(), [*Who was asked*], [*About what*], [*Result*], table.hline(stroke: .5pt)),
    [US firms without robots, official survey @acemoglu2022], [why no robot], [50 % say that robots do not apply to their work; 7 % say "too expensive"],
    [81 German manufacturers @kopp2020, more than half of the answers from large firms], [what decides success (1 to 5)], [safety 4.83, reliability 4.81, purchase cost only 3.60],
    [135 companies in the UK @makeuk2023], [barriers], [skills 48 %, integration 41 %, cost 38 %],
    [users in the UK, asked by a suppliers' body @automateuk2024], [barriers], [cost 72.6 %],
    [3 Swedish small-batch firms @lofving2018], [needs], [new program in a couple of minutes; movable; no fences],
    [203 experts in Europe @ipasafety2025], [safety], [safety work can pass 20 % of the engineering effort; 53 % find today's safety technology not enough],
    table.hline(),
  ),
  caption: [What firms say. The surveys disagree about the first barrier, because they asked different people different things. The two UK results are known from press reports.],
) <tab:voices>

Two more facts limit what a better _arm_ can do:

- *The arm is only about one third of the bill.* This is the result of the German study @bauer2016. A US guide says that integration costs about three times the price of the cobot; it also reports cases with much lower cost @nistsme. A cheap arm that needs more work around it saves nothing.
- *Many stops do not come from the arm.* In one plant with robot welding, only 50 of 460 faults logged over three years were "robot stuck" @welding2025. These were large robots, not cobots. Water, clamps and sensors made up most of the rest.

There is a social reason, too. At the end of 2024 missing staff limited production for 18 % of the industrial employers in the EU @council2025. This shows a need for help. It does not prove that a low-cost arm is the right help.

== What this means for our research

The clients ask for safety, reliability, easy change of jobs, and long hours without a person. Mechanical design can serve only some of this: how much the arm carries, how long it can work before it is too hot, how far it travels after a stop signal, and how it feels a touch. These four are the subject of this report. Programming, grippers and safety paperwork are not, although they may decide more.

#endbox[There is much repeated work with light objects, and small firms seldom use robots. Price is one barrier among several; reliability and safety are named at least as often.][Official statistics and surveys, listed with address, size and weakness in `research/requirements/market.md`. Forecasts of robot makers are not used.][Which numbers describe this work: mass, distance, force, time?]
