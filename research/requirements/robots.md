# Existing robot arms: what is known, and what is not

This file explains `robots.csv` (69 arms, one row each). All pages were read on 2026-12-23.
The table is meant for one later step: to test which real work tasks each arm can do.

## 1. How the data were collected

- We looked for the maker's datasheet or manual first, then the maker's web page, then a shop. The column `source_kind` says which one was used.
- Every row has the addresses of the pages read (`source_urls`). Some maker sheets were only reachable as a copy on a dealer's site. This is said in `source_kind`.
- An empty cell means: not found in the pages we read. It does not mean the arm lacks the feature. The end of `notes` lists the unknown columns of the row.
- No value was filled from memory. The one calculated value in the table (OpenArm, shoulder torque) is marked DERIVED.
- When sources disagree, the maker's newest document is in the cell and the other value is in `notes` after the word CONFLICT.
- Some sites refused automated reading (for example Elephant Robotics shop, AgileX, Annin Robotics, Source Robotics, RobotShop). We did not work around this. Those arms rely on other sources or are incomplete.
- Datasheets are kept in `research/papers/robot_datasheets/`.

## 2. Definitions

**Rated payload.** The mass the maker says the arm can carry in normal work. Makers do not use one common test. Four meanings appear in the table:

| Meaning | Example |
|---|---|
| Over the whole workspace | UR10e: 12.5 kg everywhere, but the controller may slow the arm if the load sits far from the flange (forum answer [F1]) |
| Only if the load's centre of gravity is near the flange | UR5e manual 9.1, Doosan manual, KUKA iisy 3 |
| Only in part of the reach | ViperX 300 S: 750 g up to 50 % extension; reBot B601-DM: 1.5 kg at 70 % of reach |
| Only for a limited time | OpenArm 2.0: 4.1 kg "nominal" is held for one minute |

So two arms that both say "3 kg" may not be equal. Read `payload_condition` before any comparison.

**Peak payload.** A higher load under a special condition: short time (OpenArm 6 kg for 3 s of motion and 1 s of holding), small offset (KUKA iisy 3: 3.34 kg at 0 mm), or not explained at all (Galaxea A1). It must not be used to decide if an arm can work a shift.

**The gripper counts.** A 1.5 kg gripper on a 3 kg arm leaves 1.5 kg for the part. OpenArm says its numbers include the end effector, reBot B601-DM says its number excludes it. Most makers do not say.

**Reach.** Distance from the base axis to a point on the arm. Makers choose different points:
- wrist centre ("point P"): Yaskawa HC10DTP 1200 mm, GoFa 5 950 mm;
- flange: GoFa 5 1050 mm, FANUC CRX;
- gripper tip: ARX X5, I2RT YAM.

The same GoFa 5 is therefore 950 or 1050 mm. For HC10DTP the three published numbers run from 1200 to 1380 mm. `reach_definition` is filled for only 20 of 69 arms. For the others, allow about 100 mm of doubt (our judgement, from the GoFa case).

**Repeatability.** How closely the arm comes back to the same point. It is not accuracy, which is how close it gets to a commanded point. JAKA and Elite use the word "accuracy" for a number that looks like repeatability.

**Tool speed.** Some makers print the maximum, some the "typical" speed. Example: UR7e 4 m/s (maker, maximum) and 1 m/s (shop, typical). Near people the allowed speed is much lower than both (section 4).

## 3. How each group is used

"Vendor" means the seller of the robot tells the story. Such cases show that a use exists. They do not prove how well it works.

**Industrial collaborative arms (18 rows).** Used for handling parts, machine loading, assembly, and now welding. Universal Robots says over 70 % of cobot applications fall into the first three categories of its list (vendor [V1]). Advisers who help small US manufacturers name these barriers: a cell may not adapt to enough jobs, the change between two batches takes time, re-programming vision takes time, programming languages and connectors do not fit together, and it is hard to find a technical person to keep it running (NIST, independent [N1]; the answers come from a small group of advisers, not from a survey of factories). A research paper with one small company reports, from earlier studies, that small firms mostly use cobots as a cheaper version of a normal robot and not for work together with people [N2].

**Low-cost commercial cobots (17 rows).** Same jobs with a lower price and less published data. UFACTORY shows cases of packing kits in a warehouse (20,000 boxes, "99.5 %"), bin picking for "under $10k", and loading a laser machine (all vendor [V2]). The smallest arms (Magician E6, myCobot 280) are mainly teaching tools; this is our reading of their payload and marketing.

**Small classic industrial arms (4 rows).** Fast and exact arms for small parts. The LR Mate has 11 m/s and 0.01 mm. They need a fence or another safety measure. They are in the table to show what a factory gives up when it chooses a cobot.

**Research arms and quasi-direct-drive arms (16 rows).** "Quasi-direct-drive" (QDD) means a strong motor with a low gear ratio. Such an arm is easy to push by hand and feels contact, but it must use current all the time to hold a load. These arms are mainly used for remote control by a person and for recording examples to train robots. ALOHA used ViperX arms [P1]. The DROID data set was recorded with Franka arms [P2], which use joint torque sensors and are not QDD. We found no independent report of a QDD arm working full shifts in a factory. Seeed itself recommends own tests before continuous production use of the reBot B601-RS [M1].

**Open-source arms (9 rows).** For learning, hobby and laboratories. Parts cost runs from about 120 to 4,000 USD. The cost excludes work time, safety parts and support.

**Humanoid arms (5 rows).** Only the arm is listed. The maker warns that the maximum load "varies greatly" with the arm posture, so the kilogram values are weak for planning.

## 4. Known limits and complaints

| Limit | What was found | Source type |
|---|---|---|
| Speed near people | For one hard case (a body part clamped), the safety rule ISO/TS 15066 would allow only 0.13 m/s (UR10e) and 0.16 m/s (KUKA iiwa) over the whole workspace. | Independent measurement [P3] |
| Unwanted stops | A user moved a job from UR10 (older) to UR10e and got many more protective stops with the same tool. | One user [F2] |
| Heat, QDD arm | Berkeley Blue holds 2 kg at full extension for about 2 minutes, then needs about 7 minutes of rest. | Authors' estimate from thermal tests [P4] |
| Heat, conventional arm | Franka: the surface can be too hot to touch above 30 C room temperature; one hand-guiding mode is then not permitted. | Maker's manual [M2] |
| Heat can be solved | RAIPAL carried 5 kg per arm for 25 minutes through its worst poses. | Authors' own test [P5] |
| Weak motors | ALOHA cannot lift heavy objects or open a sealed bottle, because the low-cost motors lack torque. | Authors [P1] |
| Position error | ARMADA (QDD) 2.63 mm and Blue about 4 mm, against 0.02-0.1 mm for most cobots. The Unitree Z1 page warns that its low gear ratio can give position error and shaking. | Papers [P4][P6], maker [M3] |
| Broken gears | SO-101: gears stripped and three servos burned out. Another user burned several servos before adding software limits. | Users [F3] |
| Arm falls without power | Galaxea A1 "may drop suddenly". Kinova Gen3 has no brake and sinks slowly. | Maker's manuals [M4][M5] |
| Rating may be too careful | A paper calculates from the motor torque limits that a 3 kg Franka-type arm could still reach most of its area with 8 kg. It does not show that heat, wear or brakes allow this. | Paper, mainly calculation [P7] |

## 5. What makers usually do not publish, and why it matters

| Column | Filled (of 69) | Why it matters |
|---|---|---|
| Stopping time or distance | 13 | Needed to place the robot at a safe distance from people. Found for UR (2), Franka, Rainbow, Epson, Mecademic, Doosan (2), Fairino (2; from 4,900 EUR) and, corrected on 24 December 2026, FANUC (3: LR Mate 200iD, CRX-5iA, CRX-10iA/L). Not found for any quasi-direct-drive or hobby arm in the pages we read. |
| Brakes | 12 | Without a brake the arm and its load can fall at power loss. |
| Noise | 15 | People work beside the arm. |
| Peak payload with condition | 17 | Without time and pose the number cannot be used. |
| Reach definition | 20 | Up to about 180 mm difference for one arm. |
| Force sensing | 23 | Decides if contact tasks are possible. |
| Drive type | 25 | Decides touch, backlash and heat. |
| Temperature range | 30 | Workshops and warehouses may be hot or cold. |
| Protection class (IP) | 33 | Dust, coolant, washing. Missing for nearly all research and open arms. |
| Payload condition | 33 | See section 2. |

**Continuous payload** is not a column, because almost nobody gives it. Only Kinova Gen3 (2 kg, full range, continuous), Galaxea A1X (3 kg at 0.6 m, from a reseller) and RAIPAL (5 kg, 25 minutes) say something about it. For a shift of eight hours this is the number that counts, so it is the most important gap in public data.

A real stopping table looks like this (Rainbow RB5-850E, maximum reach and speed, largest of three tests): base 151 mm in 0.30 s, shoulder 220 mm in 0.32 s, elbow 169 mm in 0.31 s [M6].

## 6. Price and payload pattern

Prices mix list, shop, article and parts cost, with two currencies, so only the large steps are safe:
- Known-brand cobots, 3-12.5 kg: 18,000-38,000 EUR in the shops read. The FANUC CRX prices are 43,000-57,000 USD, but from one reseller.
- Low-cost cobots, 5 kg: about 4,900-14,600 EUR.
- Research arms, 1.5-4 kg: about 1,600-5,000 USD or EUR per arm. Kinova and Franka are far above (15,600-28,750 EUR).
- Open arms, mostly up to 2.5 kg: about 120-4,000 USD of parts.
- Corrected: the Fairino FR5 (from 4,900 EUR) publishes stopping distances, so "no arm below 5,000 does" was wrong. In the pages we read, no quasi-direct-drive arm publishes both a continuous payload at full reach and a stopping distance. This is about published data. It does not prove that no such arm exists.

## 7. Conflicts between sources

| Arm | Conflict |
|---|---|
| ABB GoFa 5 | repeatability 0.02 (maker) or 0.05 mm (shop) |
| Doosan M0609 | repeatability 0.03 (manual) or 0.05 mm (shop) |
| FANUC CRX-10iA/L | mass 39 or 40 kg, repeatability 0.04 or 0.05 mm, price 50,723 or 56,932 USD from the same reseller |
| Kassow KR810 | mass 24 or 26 kg, repeatability 0.03 or 0.1 mm |
| AUBO i5 | reach 886.5 or 924 mm, repeatability 0.02 or 0.05 mm, speed 2.8 or 4 m/s |
| Dobot CR5A, CR10A | speed 4 and 5 m/s (maker) or 2 m/s (shop) |
| Kinova Gen3 | price from 28,750 or from 35,430 EUR |
| Trossen WidowX AI | reach 769 or 700 mm, both from the maker |
| I2RT YAM | reach 807, 780 or 750 mm |
| Galaxea A1X | one page says 5 kg / 600 mm and 10 kg / 800 mm |
| OpenArm | peak 6.0 (maker) or 4.5 kg (paper), perhaps two versions |
| reBot B601-DM | 1,599 or 1,499 USD |

### Second-source check of important rows

| Arm | Second source | Result |
|---|---|---|
| UR3e, UR7e, UR12e | shop | main values agree, only the speed definition differs |
| Franka Research 3 | two shops | agree |
| Yaskawa HC10DTP | shop | agree, except reach definition |
| KUKA iisy 3 | shop | agree |
| Rainbow RB5-850E | shop | agree |
| ABB GoFa 5, Doosan M0609 | shop | agree, except repeatability |
| Dobot CR5A | shop | agree, except speed |
| Fairino FR5 | two shops | agree; the maker's sheet was not opened |
| AgileX PiPER | two shops | agree; the maker's page was not opened |
| ViperX 300 S | ALOHA paper | agree |
| reBot B601-DM | press article | agree, except price |
| OpenArm 2.0 | paper | does not agree |
| reBot B601-RS | only a second page of the same maker | **not independently checked** |

A shop often copies the maker's sheet. Agreement shows that the number was copied correctly. It does not show that the arm was tested.

## 8. Least reliable rows

- **mycobot_pro630**: one robot list only.
- **arx_x5**: one reseller; no price.
- **koch**: no payload, reach or repeatability published.
- **galaxea_a1x**: resellers that contradict themselves.
- **agilex_nero**, **fairino_fr3**: one reseller only.
- **i2rt_yam**, **i2rt_bigyam**: payload from a reseller only.
- **igus_rebel**, **mycobot_280**: price from a blog that says it checked in July 2026.
- **so101**: payload is a shop value without a condition.
- **fanuc_crx5ia**, **fanuc_lrmate200id**: price is an article's estimate.
- **berkeley_blue**, **thor**, **armada**: reach missing. For Thor, 625 mm is the height.
- **unitree_*** rows: "about" values. The G1 price is for the whole robot.

Left out: Denso Cobotta (sources gave 0.5 kg and 4 kg, and we could not settle it).

## Sources for the text

- [F1] https://forum.universal-robots.com/t/payload-vs-reach/14466
- [F2] https://forum.universal-robots.com/t/protective-stops-much-more-common-on-e-series-than-cb-series/20175
- [F3] https://groups.google.com/g/hbrobotics/c/wMPp7it97i4
- [V1] https://www.universal-robots.com/blog/top-five-industrial-applications-of-cobots/
- [V2] https://www.ufactory.cc/case-studies/
- [N1] https://nvlpubs.nist.gov/nistpubs/ams/NIST.AMS.100-41.pdf
- [N2] https://arxiv.org/html/2401.05587v1
- [P1] ALOHA, https://arxiv.org/pdf/2304.13705
- [P2] DROID, https://arxiv.org/pdf/2403.12945
- [P3] Contact force study, https://arxiv.org/pdf/2009.01036v2
- [P4] Berkeley Blue, https://arxiv.org/pdf/1904.03815
- [P5] RAIPAL, https://arxiv.org/pdf/2611.04334
- [P6] ARMADA, https://arxiv.org/pdf/2502.16908
- [P7] Super-nominal payload, https://arxiv.org/abs/2409.18939
- [M1] https://www.seeedstudio.com/reBot-Arm-B601-RS-Assembled-Kit-with-Gripper-p-6865.html
- [M2] https://www.franka.de/hubfs/Product%20Manual%20Franka%20Research%203_R02210_1.5_EN-1.pdf
- [M3] https://www.unitree.com/z1
- [M4] https://userguide-galaxea.github.io/Product_User_Guide/Guide/A1/Hardware_Guide
- [M5] https://www.kinovarobotics.com/uploads/User-Guide-Gen3-R07.pdf
- [M6] https://rainbowrobotics.github.io/rb_cobot_docs/manual/appendix/stopping_time_distance
