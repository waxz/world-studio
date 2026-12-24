# Review 3: report version 4

Reviewer: supervisor. 23 December 2026. Read: the whole PDF (40 pages), the sources in `v4/` (except `_protocol.typ`, read in the PDF only), `work_data.csv`, `robots.csv`, `robots.md`, `market.md`, part of `requirements.md`, the job files and the core programs.

## Rating: MAJOR revision

The structure is right and should stay. The title now covers the research, except "peak and rated torque" and "wall thickness". The arithmetic is very clean: more than 100 values recomputed, one wrong count (N6, in the csv only). The text is honest about "calculated only".

The rating is major for one reason: **the chain breaks between Chapter 2 (requirement) and Chapter 4 (case)**. The outer tasks that carry the main claim contain no task with the tool pointing down. Three requirement values also do not say what the report says they say. The repairs need text work, a few source corrections and one repeated calculation. No new method is needed.

---

## MUST

### M1. The main claim contains no tool-down task (p. 9, 10, 20-24, abstract)

**Evidence** (tasks of run `154149`, `raw/outer.csv`, matched with `job_tasks()`):

| Direction | Outer tasks drawn | Outer tasks reached |
|---|---|---|
| forward | 309 | 214 |
| 45° down | 285 | 82 |
| **down** | **278** | **0** |

- "3 kg in all of the outer tasks that the arm reaches" is therefore a statement about forward and 45° only.
- In my sample of 1,000 tasks the farthest tool-down task that is reached lies at 0.50 m. The outer zone starts at 0.55 m.
- Table 2 (p. 5) says small parts are handled "mostly down". Table 6 lists "down, 45°, forward". So the main case misses the direction that the requirement calls the usual one.
- Over all distances only 9.8 % of the tool-down tasks are reached (run `153433`). Figure 4 shows this curve, but the text gives only "40 %" and "mainly when the tool must point down".
- R6 in Table 16 is "≥ 40 % of the tasks, 40 %: pass". The limit is the arm's own result. This requirement cannot fail.

**Change**
1. Give the table above in 4.2, and name the directions in the abstract, in the claim (9.3) and in the conclusion.
2. Report load, heat and stop for each direction. For "down", use the zone that is reached (up to 0.50 m).
3. Make R6 a real requirement, for example "90 % of the tool-down places between 0.30 and 0.50 m", and let the arm fail it if it fails.
4. Say plainly that no motor, spring or gear in this study repairs this. It is a question of wrist length, link length and mounting.

### M2. The report recommends a base 0.2 m higher and then calculates everything without it (p. 9, 22)

The report says this helps "more than any motor". The claim and all tables still use the base at 0. The next step does not use the answer of the step before.

**Evidence: this is cheap to repair.** I repeated the core with 1,000 tasks (screening quality, 100 cycles):

| | Reached | Outer tasks: forward / 45° / down | As sold: p10 load, 3 kg | Set A: p10 load, 3 kg | Set A at 15 s, no cool pose |
|---|---|---|---|---|---|
| Base 0 | 41.7 % | 75 / 34 / 0 | 2.36 kg, 7 % | 3.54 kg, 100 % | 27 % |
| Base +0.2 m | 53.3 % | 79 / 71 / 0 | 2.19 kg, 7 % | 3.55 kg, 100 % | 54 % |

The load result of set A survives. The outer zone still has no tool-down task.

**Change:** make +0.2 m the main case, or give a reason for 0. Repeat Table 14, the draws and the margins there.

### M3. "97 % of the draws" follows from the chosen range (p. 21, 23)

The draws use peak torque 0.9 to 1.1 and rated torque 0.8 to 1.1. The claim falls at 0.89 and at 0.80 (Table 17). The errors stop where the claim would begin to fail.

**Evidence** (parts 1 and 2 only, 1,000 draws of motor values, one factor for each motor type):

| Peak from | Rated from | Part 1 holds | Part 2 holds | Both |
|---|---|---|---|---|
| 0.9 | 0.8 (report) | 100 % | 98 % | 98 % |
| 0.8 | 0.7 | 71 % | 77 % | 54 % |
| 0.8 | 0.6 | 70 % | 60 % | 42 % |
| 0.7 | 0.6 | 51 % | 55 % | 27 % |

The report itself writes that nobody has measured the rated torque in the real housing, and that it can be worse than on the maker's test plate. A lower limit of 0.8 has no source.

**Change:** remove "97 %" as support for the claim (p. 21, 23), or show this table beside it. Keep Table 17. It is the honest result and the best part of Chapter 9.

### M4. Pushing is converted into kilograms, and Chapter 8 contradicts this (p. 5-8, 22)

- Chapters 2 and 3 turn 48 N into 5.9 kg and 70 N into 8.1 kg. They conclude "a sanding arm needs the strength of a 5 kg arm", and no arm below 10,000 passes.
- Table 15 says that the reBot, rated 2.5 kg, gives 48 N for a short time in 100 % of the reached tasks. Table 16 gives 101 N.
- When the tool presses down, the weight of the arm helps. The report says so itself on p. 22.

The clip and sanding rows of Table 4 and their stars in Figure 3 are therefore not valid as an exclusion.

**Change:** remove these two rows from the payload comparison, or mark them "cannot be judged from the payload". Correct lesson 1 on p. 5. "Perhaps blank, 2" (p. 8) then rests on 6 kg loads only.

### M5. Three requirement values do not say what the report says

| Place | Report | Source |
|---|---|---|
| Abstract, p. 5, 9, 22, F15 | "a lathe part can weigh 3.5 kg"; row "Load a small lathe" | The EU-OSHA case describes a cobot that takes parts of 2.5-3.5 kg from a production line, holds them for quality control and puts them on a **pallet**. The words lathe, CNC and turning do not occur in the text. `requirements.md`, card 1, has a value for a real lathe cell: **0.5 kg** (F01). |
| p. 5 and 22, W19 | "80 N to press into full bins" | The Stow paper gives 80 N twice: as the downward force of a SCARA arm that **turns an item on a conveyor**, and as a **clamp force** of the gripper. I found no 80 N for pressing into a bin. |
| Abstract, p. 3, 5, 6, 27, F03 | "two shifts a day were usual" | My count over the 21 data sheets: **three shifts 9**, two shifts 6, one shift 2, ranges 4 (1-2 or 2-3). Three is the most frequent value and the median lies between two and three. The csv line itself says "estimated from sheets". |

**Change**
1. Case 2: keep it as "a 3.5 kg part, lifting cell", or find a source for lathe parts. With the 0.5 kg part and the 1 kg gripper the reBot is not excluded by load, and "a 5 kg cobot is the right tool here" (p. 21) no longer follows.
2. Remove the 80 N, or name what it is.
3. Write "two to three shifts". The heat calculation does not change, because it assumes endless work.

### M6. Set A mixes 24 V and 48 V, so "−$24" is not yet a price (p. 20, 23, abstract)

- The reBot RS has a 48 V supply (maker's page, checked today). RS06 and RS00 are rated at 48 V.
- The price of $175 belongs to the **24 V** DM-J4340P. The 48 V entry in the library has **no price**.
- With the 24 V motor a voltage converter is needed. It has no price, mass or loss in the calculation. It must also accept the energy that comes back when the arm brakes.
- The word "voltage" does not appear in the description of set A. "48 V version" appears once, as an answer to a risk (p. 26).

**Change:** state the variant, get a price for the 48 V type, or add a converter. Until then write "about the same motor price, one price open". R5 becomes "open", not "pass".

### M7. Part 3 of the claim cannot really fail (p. 21, 23)

- The limit is 462 mm. This is the way of an arm that cannot hold 3 kg and slides. With 2 kg the same arm stops in 144 mm (Table 25, and run `154149`).
- Set A needs 162 mm in the calculation. It could be almost three times worse and still pass.
- Joint 4 is slow. In my 1,000 tasks 27 % of the start states at 1 m/s are above its rated speed, and **5 % are above 5.4 rad/s**, the no-load speed at 24 V. The motor cannot make these starts. The model still gives full braking torque there.

In fairness: for the work cycles the motor is fast enough. All 200 cycles stay within the rated speed, and 90 % of them use at most 60 % of it.

**Change:** compare the stop with **2 kg**, where both arms can hold the load, and use only starts that both arms can make. My run data give 144 mm as sold and 108 mm for set A before this filter. Or remove part 3 from the claim and report it as a result.

### M8. Part 2 of the claim gives set A credit for the cool pose (p. 23)

At 15 s the arm as sold reaches 86 % with the cool pose. Over ten other samples it reaches 78-91 %, and in 33 % of the draws it passes the same 90 % limit. Without the cool pose set A reaches 36 %. A hardware claim must test hardware.

**Change:** state the limit as a difference to the unchanged arm that uses the same cool pose. Or test at 6 s with set B, where the hardware makes the difference (6 % against 91 %).

### M9. The market gap needs a narrower sentence (abstract, p. 7-8)

- "Stopping data exist for 6 of 69 arms" is a result of the pages that were read. The Doosan manual, which `robots.csv` cites for two arms, has a section "Stop distance and stop time" with sub-pages for the A0509(S) and A0912(S). The table marks the A0509 as "not in the pages read". So at least one arm is missing. (I saw the section and its sub-pages, not the values.)
- I looked for stopping data of the Fairino FR5 (4,900 EUR), the arm that would destroy gap 1. I found none. `robots.csv` says that its maker catalogue could not be opened. Gap 1 therefore depends on a document that nobody has read.
- 24 of the 69 arms have no price.
- In the class "items up to 2 kg" two arms below 5,000 already pass (Fairino FR5, BIG YAM). The abstract does not say this. A client would buy one of them.

**Change:** "In the pages we read, 6 of 69 …". Open the stop chapters of Doosan, and ask Fairino for the manual before the gap is used as motivation. Add one sentence: why improve the reBot if a 5 kg arm costs 4,900? Good answers exist (mass 6.7 against 22 kg, open design, touch), but the report must give them with evidence.

---

## Is the claim worth testing?

Yes, after M1, M3, M7 and M8. Table 17 is a good idea: one motor for $239 can refute the claim. Section 9.5 fixes the decision before the test, which is right.

The limits were set after the results were known (100 % and 100 % against limits of 90 %). The report admits this for the sets (p. 20, 27), but not for the limits. Add one sentence in 9.3.

## Technique: what I checked

| Item | Verdict |
|---|---|
| Heat with random items, E[u²] = a² + 2abE[m] + b²E[m²] | Correct for items that are independent of the cycle. |
| What the heat rule leaves out | Iron and friction losses at speed, standstill (one phase carries the current), a warmer hall (30 °C, W34), the heating time. Name them in 5.4 in one sentence each. |
| J^T F for pushing | Correct. Vibration and sideways friction are missing. Say so. |
| Spring | Friction is taken off the torque and added to heat and touch. Correct. "+0.07 kg" is moving mass only. Give also the mass at the base. |
| Speed in the work cycles | Sufficient, see M7. |
| Peak share of 85 % | Fixed in all draws. Vary it once, because the peak torque is the most critical value. |

## Literature (Chapter 6)

The tables are fair and mostly well limited: "(a)" marks abstracts and "open" is not sold as proof.
- **Checked and correct:** RoboBuilder (0 of 15, then 66 %). Lee and Yoo (−73 % with the friction removed, −21 % at the motor). Kumar et al. (belt ratios with limits at the motors).
- **Weak point:** many central works are known only from the abstract, among them Park and Asada, which the report calls the closest work. A thesis must read this paper in full before 9.2 stands.

---

## NICE

- **N1 (p. 9 against p. 5).** Shelves are 11-169 cm high (W26), but the case covers a height range of 0.70 m. Say which part of the shelf the case serves.
- **N2 (p. 3, 5).** W16 (243 per hour) is **stowing** at one Amazon site, told by the company. The table puts it under "Pick items to a carton". Label it.
- **N3 (p. 5).** S07: 21 people with an average age of 26, who rated their own experience at 2.33 on average. The csv says "most subjects not professional". Add this to the 48 N.
- **N4 (p. 4).** The 50 of 460 faults come from robotic welding, counted over three years. Write "welding, three years", so that nobody reads it as a cobot number.
- **N5 (p. 8).** The maker gives a reach of 754.7 mm with the gripper and **587.5 mm without it**. The report uses 0.75 m and adds a second gripper of 1 kg. State the definition. `robots.csv` lists it as unknown.
- **N6.** `work_data.csv` counts 112,624 items, Figure 2 counts 112,632. My recount gives 112,632. The csv is wrong.
- **N7 (Table 15).** The lathe rows give the hottest motor for all stations mixed (set B at 60 s: 95 %), and the text gives the share of stations (67 %). A reader sees "95 %, so it passes". Use one measure.
- **N8 (Table 16).** Set A fails R4 (touch), and still becomes the main claim. Say in one sentence that touch is given up on purpose.
- **N9 (Table 17).** Give the gripper margin too. With 1.5 kg set A still carries a 2 kg item in 97 % of my outer tasks, with 2 kg in 50 %. This supports the 1.5 kg rule on p. 26.
- **N10.** Add "peak and rated torque" and "wall thickness" to the title or subtitle. The requester named them.

---

## Layman test

| Place | Problem | Better sentence |
|---|---|---|
| Abstract, (3) | "outer tasks", "stations" and "rated torque" come without explanation; about 25 numbers | "The arm must lift a 2 kg item far from its base. As sold it can do this in 7 of 100 places, after the change in all of the places it reaches." Keep at most ten numbers. |
| p. 9, "90 % of the tasks" | A percentile, not explained | "We sort all places from weak to strong. Nine of ten places are at least as strong as this number." |
| p. 11, Eq. 1 | Six symbols in one line | Before the equation: "Motor torque = speeding up the arm + holding its weight + the load or the push at the tool." |
| p. 11, Eq. 2, matrix G | A technician stops here | "If the elbow motor sits on the shoulder and drives a belt, two motors share the work differently. A small table, G, says who carries what." |
| p. 12, Eq. 4-5 | E[…] | Add a hand example with three items: "0.2, 0.5 and 1.8 kg: the average is 0.83 kg, but the heat is that of 1.08 kg." |
| p. 13, Eq. 6 | The controller equation | "The motor pulls back like a spring and brakes like a damper, but never harder than its limit." Move the equation to the appendix. |
| p. 13, Eq. 7 | The optimization formula adds nothing | Delete it. Table 8 says the same in words. |
| p. 20, "station" | Defined on p. 16, first used in the abstract | "A station is one robot that repeats the same move all day." |
| p. 21, "draws" | Unclear | "We repeated the calculation 60 times, each time with other possible motor errors." |
| p. 18, Fig. 6 | Hardest moments that "do not add up" confuse | Show one task, with parts that add up. |

The "By hand" boxes in Chapter 5 are good. I recomputed them and they are correct. Chapter 8 should have one too: follow one item and one station through set A.

## Length and layout

- 27 pages of text and 13 of references and appendix are acceptable. Appendix D repeats version 3 with other rules and gives other values for the same arm (2.31 against 2.36 kg). Cut it to half a page and a link.
- The same facts about set A stand in the abstract, 8.3, 8.4, 8.6, 9.3 and 11.2. Shorten 11.2.
- p. 24 and p. 10: large empty areas. p. 40 holds five lines.
- p. 7, Table 4: the narrow column "39 / 37 / 32" breaks over two lines. Make it wider.
- p. 14-15: Table 9 breaks across the page after "Lengths, walls". Keep it together or repeat a short caption.
- p. 20, Figure 8: the titles touch the top of the plots, and some numbers above the bars run together ("100100").

---

## What I verified

**Sources behind requirement and robot values** (local copies unless "web"):

| Source | Result |
|---|---|
| Bauer/IAO 2016: cycle, mass, cost | Median 20 s, range 6-90 s, n = 21: correct. 12 kg maximum and "one third of the cost": correct. Shifts: **wrong** (M5). |
| Hudson, Stow | 243/h, one site, March 2025: correct. 80 N: **over-read** (M5). |
| Batt and Gallino | 45.0 s for medium experience, 41.3 and 53.3 s for high and low: correct |
| Lavender 2021 | 10.8 to 168.9 cm, best 60-120 cm, 17 women: correct |
| EU-OSHA lifting case | 2.5-3.5 kg correct, use for a lathe: **wrong** (M5) |
| Zare, SCANIA | 70 N to insert clips: correct |
| Eiband | 47.6 N, 0.016 m/s, 21 people, 84 recordings: correct |
| Sanding study with UR3 | 2.5 and 5 N: correct |
| Welding maintenance | 50 of 460, the sum was recomputed: correct |
| Warehouse temperature | 29.5 and 30.9 °C: correct, one employer |
| Kopp 2020 | n = 81, safety 4.83, 57 % from large companies: correct |
| Acemoglu | 2 % of firms, 8.7 % of manufacturers, 15.7 % of workers: correct |
| IFR 2026; EU Council 2025 | 603,307 (+11 %); 18 %, 26.8 %, 26 %: correct |
| Taesi 2023 | 91 of 176 arms, 195 models in all: correct |
| Modern Machine Shop | 63 % low volume; exchange within 30 s: correct |
| NIST 100-41 | "around 3 times the price": correct; the same line reports cases with much lower cost, add this |
| CNC Trčka | 84 blanks in 45 min = 32 s: correct, vendor story |
| Löfving 2018 | "a couple of minutes", heavy means more than 10 kg: correct |
| Fraunhofer IPA | 203 experts: correct |
| reBot RS page (web) | 2.5 kg, 754.7 mm, 6.7 kg, 48 V: correct |
| Lee and Yoo; RoboBuilder; ARMADA (web) | correct |
| RAIPAL, Kinova Gen3 (web) | The RAIPAL abstract does not contain the 25 minutes, and the Kinova sheet was not readable for me. **Not confirmed by me.** |

Bias labels: the Brazilian shop, the German firms, the vendor values and the survey readers are labelled well in Chapter 2 and in `market.md`. Missing are the labels in M5, N2, N3 and N4.

**Numbers recomputed from raw data, without a difference:**
- Item list: n, median 0.7 kg, 78 % and 88 %, mean 0.64 kg and root mean square 0.82 kg.
- Table 4: all eight tasks at 1 kg gripper (37, 31, 15, 26, 6, 7, 15, 1 arms) and the arms below 5,000; 61 of 69 arms with both values; 45 with a price; 6 with stopping data.
- Table 14: all ten arms with price, load, share, stop, stations and push. Stations of the arm as sold, set A and set B recounted from `stations.csv`.
- Table 15: the lathe rows. Section 8.5: 67 % of the stations.
- Draws: load and stop ranges, and the shares 0, 100 and 97 %.
- Table 17: all breaking points.
- Other samples of cycles: 10-22, 78-91, 8-17 and 78-88 %.
- Reach: 42 % and 53 %, by my own search.
- Section 5: all hand calculations.

**Not verified:** the MuJoCo and Isaac comparisons were read, not repeated. The sanding values were compared with the run log only. My tables in M2, M3 and M7 use 1,000 tasks and are for orientation, not for quotation.
