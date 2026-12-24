#import "lib.typ": *
= What real work asks for, in numbers <sec:needs>

#startbox[How heavy, how far, how hard, how fast and how long is real work?][The kinds of work of @sec:why.]

We collected `work_data.csv`: one line for each number, with the source, the sample, the kind of evidence (measured, survey, standard, vendor statement) and an identity such as W01 (warehouse), F01 (factory), J01 (workshop) or S07 (single force test). In this report we give this identity, so that every number can be found.

== How heavy are the objects?

#figure(
  image("../figures/v6_items.svg", width: 72%),
  caption: [Mass of 112,632 items sold in a web shop in Brazil @olist2018. Sellers declare the mass themselves, and it may contain the package. (W01 to W03)],
) <fig:items>
// src: tools/study_figures.py items(); research/papers/requirements/olist_*.csv

Most loose objects are light, but the tail is long (@fig:items). Half of the items weigh about 0.7 kg or less, 78 % up to 2 kg, and 88 % up to 5 kg. In the German factories 17 of 19 robot-carried parts weighed 1 kg or less (F01). Grocery cases are another world: half of them weigh more than 6.7 kg @kagerer2023 (W06).

== The requirement table

#figure(
  table(
    columns: (1.35fr, 1.15fr, 1.35fr, 1.15fr, 1.4fr),
    table.header(table.hline(), [*Work*], [*Object*], [*Force, direction*], [*Time for one*], [*Other needs*], table.hline(stroke: .5pt)),
    [Pick items to a carton], [≤ 2 kg: 78 %; ≤ 5 kg: 88 % (W01–W03)], [weight only; down and forward], [45 s with walking (W21); 15 s for filling shelves (W16, one site)], [shelf 11–169 cm (W26); about 30 °C (W34)],
    [Move small parts, tester to tray], [0.01–1 kg: 17 of 19 (F01)], [weight only; mostly down], [6 / 20 / 90 s: shortest, middle, longest (F02)], [2 to 3 shifts (F03); person near (F09)],
    [Lift parts from a line to a pallet], [2.5–3.5 kg at one cell (F15)], [weight only; down], [600–700 lifts a day (F16)], [quality check in between],
    [Load a small lathe], [0.5 kg at one cell (F01)], [forward into the chuck], [change in 30 s (J09); 32 s a part (J16, vendor)], [spindle 0.96–1.07 m high (J01); waterproof (J11)],
    [Push in a clip or plug], [≤ 0.5 kg (F01)], [clip 70 N (F13); all directions], [6–90 s (F02)], [start error 0.5–2 mm (S11)],
    [Sand a surface], [no data found for the tool], [48 N by people without practice (S07); 2.5–15 N in robot studies (S08, S09)], [tool speed 0.016 m/s (S07)], [dust],
    [Stack grocery cases], [half above 6.7 kg (W06)], [weight only; down], [no single value], [pallet corner up to 1.44 m away],
    table.hline(),
  ),
  caption: [Requirements of seven kinds of work. Sources: @olist2018 @hudson2025 @batt2018 @lavender2021 @warehouseheat2026 @bauer2016 @oshalift @mmspartial @urtrcka @takamaz @zare2016 @kernbach2026 @eiband2025 @sanding2021 @nguyensanding @kagerer2023. Eleven more detailed task cards are in `requirements.md`.],
) <tab:needs>

Three lessons follow.

+ *A push is not a payload.* It is tempting to turn 48 N into "4.9 kg" and to ask for a 5 kg arm. This is wrong. When the tool presses down, the weight of the arm helps. When it presses forward, other joints work than in lifting. A short push may be possible for a light arm, while the same push for hours is not (@sec:border).
+ *Time differs by a factor of ten and more*, from 6 s for one part to a machine that needs a new blank after many minutes. An arm that must hurry gets hot; an arm that waits does not (@sec:problem).
+ *The gripper counts.* It is in the hand all day, also without an object. We found no measured masses of grippers. We assume 1 kg and also show other values.

== What we could not find <sec:holes>

These holes matter as much as the numbers. A guess that looks like a number would break the chain.

#figure(
  table(
    columns: (2.4fr, 2.6fr),
    table.header(table.hline(), [*Missing*], [*What we do about it*], table.hline(stroke: .5pt)),
    [reach needed at real stations (one truck line only)], [assume 0.30 to 0.65 m, mark it, measure it (@sec:field)],
    [directions in which the tool points], [assume down, 45° and forward in equal parts; show results for each],
    [mass of grippers, sanders, screwdrivers], [assume 1 kg; show 0.5 and 1.5 kg for the robots, and lighter grippers for our arm],
    [distribution of part mass in small machine shops], [use single cases only as border cases],
    [hours per year of real cobots, and what breaks], [no statement about life],
    [protection against water and dust needed for each task], [no statement],
    table.hline(),
  ),
  caption: [Open holes in the requirement data.],
) <tab:holes>

The data also lean to one side. The item masses come from one shop in Brazil. The 48 N for sanding come from 21 people with a mean age of 26 years, who rated their own experience as low; they are not professional sanders. The factory data come mainly from large German firms of 2016. We have almost no task data from China, where more robots are installed than in all other countries together. We did not open the paid standards; contact limits are taken from papers that repeat them @contactlimits2023.

#endbox[One large and simple group exists: objects up to 2 kg, every 6 to 20 s, for two to three shifts. Small parts are mostly handled with the tool pointing down. Other work needs 3.5 to 12 kg, or pushes of 48 to 70 N.][`research/requirements/work_data.csv`, one source for each number (corrections: end of `requirements.md`); item masses can be counted again from the raw file with `tools/study_figures.py`.][The needs in kg (with gripper) and m, to compare with robots on sale.]
