# What real work asks from a small robot arm

Collected December 2026. Ids such as W01 point to rows in `work_data.csv`, where source, place and reliability are given. **"Derived"** marks our own calculation. **"No data found"** means we looked and have no source we could read.

## The short answer

- **Most loose objects are light, but the tail is long.** Half of the items sold in one large web shop weigh 0.7 kg or less, 88 % weigh 5 kg or less (W01, W03). Parts in German cobot stations: half weigh 0.25 kg or less (F01).
- **Grocery cases are another world:** half weigh more than 6.7 kg (W06). An arm for 2-3 kg cannot do this work.
- **Force, not weight, can be the hard limit.** Hand sanding needs about 48 N (S07), pushing in a clip 70 N (F13).
- **Speed needs differ by a factor of ten or more:** from 6 s per part (F02) to one short job per 56 min machine cycle (J05).
- **Small shops need quick change more than speed.** They ask for new programs in minutes (J27).

## 1. A typical day in each sector

**Warehouse.** A picker walks along shelves, reads a list, takes an item and puts it in a carton or bin. Then the next item. At one US clothing centre a pick takes about 45 s including walking (W21). People who fill shelves at an Amazon site place about 243 items per hour, one every 15 s (W16, derived; one site, the company's own number, and this is filling shelves, not picking). Shelves reach from ankle to above head height (W26). Two of three order fillers stand almost all day (W35). At the packing table one order takes about 96 s (W23). The hall can be hot: about 30 degC on shift at one site (W34).

**Factory.** A line worker repeats one short job. In truck assembly the cycle is 11 min and holds many lifts, screws and clips (F14). Lifted parts weigh 2-15 kg and are held 40-90 cm from the body (F10, F11). Where cobots took over a station, the job is mostly one small part every 20 s for two or three shifts (F01, F02, F03). The robot stands beside people, but seldom works on the same part with them (F09).

**Workshop.** A machine operator sets up a job, loads a blank, closes the door, waits, takes out the part, cleans it and checks it. Then the job changes. In a survey of US shops 63 % call their work low volume and high mix (J23). Set-up took hours in that survey (J22) and under one hour in a shop that worked on it (J25). Shops use a robot mainly to run some hours without a person, for example 2-4 h each evening (J07). There is coolant, chips and noise (J11, J37).

## 2. Task cards

"People nearby" uses the contact limits for hands of 140 N and face of 65 N (S14, S15). A research report calls many of these limits provisional (S16).

### Card 1. Load a small CNC lathe

| Need | Value | Evidence |
|---|---|---|
| Object mass | 0.5 kg in one German lathe cell; sheet-metal and wood shops want more than 10 kg | F01, J28 |
| Reach | 1000 mm between two lathes; 500 mm when mounted on the lathe | J12, J36 |
| Height | spindle at 960-1065 mm, 270 mm behind the machine front | J01, J02 |
| Tool direction | horizontal into the chuck, down at the tray (follows from the geometry) | J01, J02 |
| Cycle | part exchange within 30 s; machine cycle from about 32 s to 56 min | J09, J16, J05 |
| Duty | 2-4 h unattended per night, up to 22 h/day | J07, J15 |
| Force | push against the chuck stop: no data found | - |
| Accuracy | 0.1 mm repeatability is the common guide value | J21 |
| People nearby | yes, but not during the night run | J07 |
| Environment | coolant and chips; arm must be waterproof; noise every day | J11, J37 |
| Budget | US$40,000-80,000 for the whole project | J17, J18, J19 |

### Card 2. Serve a milling machine with short jobs

| Need | Value | Evidence |
|---|---|---|
| Object mass | no data found for blanks | - |
| Reach | no data found; users report elbow collisions with the door top when the arm is mounted high | J11 (same article) |
| Height | no data found | - |
| Tool direction | down into a vise, often with a flip between two operations | J13 (same story) |
| Cycle | exchange within 30 s; opening the door by robot adds 10-15 s | J09 |
| Duty | 22 h/day claimed at one firm | J15 |
| Force | no data found | - |
| Accuracy | 0.1 mm guide value | J21 |
| Batch and change | 15-500 pieces, change 10-15 min; another shop starts at 300 pieces | J13, J14, J10 |
| People nearby | yes in the day shift | J08 |
| Environment | coolant, chips | J11 |
| Budget | US$55,000 for one mill cell | J19 |

### Card 3. Feed a press brake or press with sheet metal

| Need | Value | Evidence |
|---|---|---|
| Object mass | more than 10 kg wanted | J28 |
| Reach | sheets up to 1200 x 1800 mm; one user was limited by robot reach | J28, J31 (same thesis) |
| Height | from low pallet to machine table; numbers: no data found | - |
| Tool direction | flat and tilted; needs a second grip for exact placing | J30 (same thesis) |
| Cycle | about 20 s by hand | J33 |
| Duty | robot runs 59 min, then a full pallet must be changed | J31 |
| Force | no data found | - |
| Accuracy | no data found (fixtures described as tight) | J27 (same paper) |
| People nearby | yes, walkway beside the robot; no fences wanted | J31, J26 |
| Environment | greasy or bent sheets break the suction grip | J31 (same thesis) |
| Budget | no data found | - |

**This card is outside an arm with 0.5-1 m reach and a few kilograms payload.** We keep it because Swedish small shops named it first.

### Card 4. Pick items from a shelf or bin into a carton

| Need | Value | Evidence |
|---|---|---|
| Object mass | half up to 0.7 kg, 78 % up to 2 kg, 88 % up to 5 kg | W01, W02, W03 |
| Object size | smallest side 4-25 cm, longest 16-55 cm (middle 80 %) | W05, W04 |
| Reach | shelf depth 1.52 m at one site (both sides together or one: not stated) | W12 (same source) |
| Height | 11-169 cm; best zone 60-120 cm | W26, W27 |
| Tool direction | down into bins, horizontal into shelves | W12, W26 |
| Cycle | 41-53 s with walking; 15 s for filling shelves at one site | W21, W16 |
| Duty | more than 20 h/day at a large operator | W18 |
| Force | no data found for pressing an item into a full bin | - |
| Accuracy | no data found as a position value; damage must stay near 0.2 % | W20 |
| People nearby | yes, at arm's length for many; share for order fillers in the O*NET page | W35 (same source) |
| Environment | about 30 degC at one site; 17 % work in very hot or cold air daily | W34, W36 |
| Budget | no data found | - |

### Card 5. Pack an order at a table

| Need | Value | Evidence |
|---|---|---|
| Object mass | as card 4; boxed shoes 1.2-2.6 kg | W01, W11 |
| Reach | no data found | - |
| Height | bench 915-935 mm suits most people | E06 |
| Tool direction | down into the box; folding needs many directions | W23 (same source) |
| Cycle | 70-96 s per order; other site 37-52 orders per hour | W23, W24 |
| Duty | one shift or more; no exact data found | - |
| Force | no data found for folding and taping | - |
| Accuracy | "extremely important" for half of the packers; no value in mm | W38 |
| People nearby | yes | W35, F24 |
| Environment | 57 % meet dust or dirt every day | W37 |
| Budget | no data found | - |

### Card 6. Stack cartons on a pallet

| Need | Value | Evidence |
|---|---|---|
| Object mass | half above 6.7 kg, one in ten above 10.5 kg; vendor range 1-35 kg | W06, W32 |
| Reach | pallet 800 x 1200 mm, so the far corner is up to 1.44 m from the near corner (derived) | W30 |
| Height | from 144 mm to 2.20 m | W30, W31 |
| Tool direction | down | W30 |
| Cycle | below 6-8 cases per minute; some sites only 400 a day | W33, W31 |
| Duty | 43 cases and 295 kg for a middle order | W09, W10 |
| Force | weight decides | W06 |
| Accuracy | no data found | - |
| People nearby | yes | W31 |
| Environment | low ceiling at one site | W31 (same source) |
| Budget | payback about 6 months claimed | W31 (same source) |

**Also outside a 0.5-1 m arm,** unless it handles only light cartons on a small pallet or a lift.

### Card 7. Drive M4 screws on a bench

| Need | Value | Evidence |
|---|---|---|
| Object mass | screw below 25 g plus the screwdriver; mass of a robot screwdriver: no data found | F04 |
| Reach | parts up to about 350 mm long in one drill assembly station | F01 (same source) |
| Height | bench 915-935 mm, 5-10 cm below the elbow for light work | E06, E07 |
| Tool direction | mostly down; no counts found | - |
| Cycle | about 20 s per station | F04, F02 |
| Duty | 2-3 shifts | F03 |
| Torque | M3 1.2 Nm, M4 2.6-2.9 Nm, M5 5.2-5.8 Nm, M6 9-10 Nm (steel, class 8.8) | S01, S02, S03, S04 |
| Push force | people push 106 N per Nm with cross-head and 57 N per Nm with inner-hexagon screws | S05, S06 |
| Accuracy | 1-2 mm error had to be corrected at one station | F04 |
| People nearby | yes | F24 |
| Environment | normal hall | E08 |
| Budget | arm about one third of the project | F08 |

*Worked example (derived).* For an M3 screw at 1.2 Nm the push would be about 127 N with a cross-head and about 68 N with a hexagon. The test used small torques in plastic, so this is a rough guide. The lesson: choose hexagon or star heads, and let the screwdriver, not the arm, take the torque.

### Card 8. Push in a plug, clip or stopper

| Need | Value | Evidence |
|---|---|---|
| Object mass | below 0.03 kg up to 0.5 kg | F01 |
| Reach | no data found | - |
| Height | hands at 40-160 cm in truck assembly; one stopper job is overhead | F12, F01 (same source) |
| Tool direction | all, including up | F01 (same source) |
| Cycle | 6 s (switch insert) to 90 s (stopper) | F02 |
| Duty | 2-3 shifts | F03 |
| Force | network plug up to 23 N; clip by hand 70 N | S10, F13 |
| Accuracy | start error of 0.5-2 mm must be tolerated | S11, S12 |
| People nearby | yes; 70 N is above the 65 N face limit | F24, S15 |
| Environment | normal hall | E08 |
| Budget | no data found | - |

### Card 9. Sand a surface

| Need | Value | Evidence |
|---|---|---|
| Object mass | sander mass: no data found | - |
| Reach | no data found | - |
| Height | heavy hand work 20-40 cm below the elbow | E07 |
| Tool direction | at right angles to the surface, so it changes along the part | S07 (same source) |
| Cycle | tool speed 0.016 m/s in the test | S07 |
| Duty | no data found | - |
| Force | people about 48 N; robot studies 2.5-5 N and 15 N | S07, S08, S09 |
| Accuracy | force must be steady; position is less important (our reading) | S08 |
| People nearby | no data found | - |
| Environment | dust: 17.6 % of samples in good shops above 3 mg/m3 | E09, E10 |
| Budget | no data found | - |

*Worked example (derived).* 48 N at 0.7 m from the shoulder is 34 Nm. That equals a 4.9 kg load at the same reach. So a sanding arm needs the strength of a 5 kg arm even if the sander is light.

### Card 10. Put glue dots or a bead on a part

| Need | Value | Evidence |
|---|---|---|
| Object mass | below 0.25 kg at one station | F06 |
| Reach | parts 200-700 mm long | F06 |
| Height | bench 915-935 mm | E06 |
| Tool direction | down or following the edge; no counts found | - |
| Cycle | about 20 s for two dots | F06 |
| Duty | 2-3 shifts | F03 |
| Force | close to zero (follows from the task) | - |
| Accuracy | 1-2 mm path error can already spoil a seam | S13 |
| Motion | constant speed in corners is named as the hardest part | S13 |
| People nearby | no data found | - |
| Budget | no data found | - |

### Card 11. Move parts between tester, tray and line

| Need | Value | Evidence |
|---|---|---|
| Object mass | 0.01-1 kg; one supplier 2.5-3.5 kg (line to pallet) | F01, F15 |
| Reach | no data found | - |
| Height | no data found | - |
| Tool direction | mostly down; no counts found | - |
| Cycle | 6-30 s; 600-700 lifts a day at the heavier cell | F02, F16 |
| Duty | 2-3 shifts, new trays every 20-30 min | F03, F07 |
| Force | weight decides | F01 |
| Accuracy | 0.1 mm guide value | J21 |
| People nearby | yes, side by side | F09 |
| Environment | oil or petrol smell at one station | F01 (same source) |
| Budget | payback of one year or less expected in car and electronics firms | F08 (same source) |

## 3. What is common and what differs

**Common to nearly all cards**

- A person is near, at least in the day shift (F09, F24). Safe contact force is a design value, not an extra.
- The working zone is around 0.9-1.1 m height (E05, E06, J01).
- Two shifts or more are normal once a robot is in use (F03, J15).
- About 0.1 mm repeatability is what the market expects (F22, J21). The tasks we could read mostly forgive 0.5-2 mm at the start (S11, F04). The real need in small work may be lower than the data sheets. This is our reading and must be tested.

**Strongly different**

| Need | Smallest | Largest |
|---|---|---|
| Object mass | 0.01 kg (F01) | 15 kg and more (W32) |
| Push force | 2.5 N (S08) | 70 N (F13) |
| Time per part | 6 s (F02) | 56 min (J05) |
| Height | 11 cm (W26) | 220 cm (W31) |
| Batch | 4 pieces (J26) | 4000 pieces (J34) |

**What an arm of 0.5-1 m reach can aim for (our proposal, not a source)**

| Class | Payload including gripper | Push at full reach | Cards it could serve |
|---|---|---|---|
| Light | 2-3 kg | 25-30 N | 5 (light part), 8 (plugs), 10, 11 |
| Middle | 5 kg | 50 N | adds 1, 4 (about 80 % of items), 7, 9 |
| Heavy | 10 kg and more | 80-100 N | adds clips; cards 3 and 6 still need more reach |

The gripper counts. One supplier uses a 15 kg cobot for parts of 2.5-3.5 kg (F15). We found no measured gripper masses, so the design must state its own allowance.

## 4. Conditions that decide in practice but are rarely in papers

- **Stops come mostly from things around the robot.** In one welding plant cells were available 70-72 % of the time. Of 460 listed faults 50 were "robot stuck"; water, clamps, light curtains and sensors made up most of the rest (F17, F18).
- **Small stops cost a whole night.** In the Swedish cases a dirty sheet or a wrong sensor signal stopped the robot, and it gave no clear reason (J31). The arm should say what went wrong and continue from the same step.
- **A software update can stop production.** One firm lost its program and spent the day rebuilding it (J32). Programs need a backup that the user controls.
- **The gripper decides which parts can be automated.** Two Swedish shops build their own because bought ones are too expensive (J32, same thesis). An Ohio shop needed a special gripper because its forgings vary (J12, same article).
- **Liquids.** A shop's first cobot could not stand coolant; it then bought only waterproof ones (J11).
- **Chips and coolant level** limit unattended hours, not only the arm (J07, same article).
- **Slow can be right.** One shop runs even its fast robots near 0.25 m/s, because a crash costs more than the time (J08).
- **No spare capacity.** A small firm has no second line when the cell stops, and grippers wear (F19, same article).
- **Safety paperwork** can exceed one fifth of the engineering effort (F25). A movable robot may need a new check at each machine (J30, same thesis).
- **Changing over must be fast.** Firms ask for a couple of minutes (J27); a repeat order took 20 min (J30), a new program 55 min (J32).
- **Cables:** no data found on cable life or cable faults of cobots in the field.
- **Spare parts:** no data found on delivery times or repair prices.

## 5. What we could not find, and where the data lean

**Not found**

1. How many hours real cobots run per year, and how often gearboxes, motors, belts or cables fail.
2. A measured distribution of part mass in small machine shops. We only have single cases.
3. Counts of tool directions and wrist angles in real tasks.
4. Reach distances measured at real stations, except truck assembly (F11).
5. IFR numbers by task together with payload; they are in the paid report.
6. Failed or returned robots. Success stories are published, failures hardly.
7. ISO 9283, ISO 9946, ISO 10218 and ISO/TS 15066 themselves. They are sold. We used only values repeated in open papers.
8. Forces for taping, folding and closing chucks; masses of screwdrivers, sanders and grippers.
9. Protection class (IP) really needed per task.

**Pages that refused our reader and were left alone:** US NIOSH and OSHA document stores, the US Bureau of Labor Statistics, Statistics Canada, the Quebec IRSST cobot study, Haas machine data, and some trade magazines. The BLS and IRSST documents would be the most useful to fetch by hand.

**Leanings**

- *Countries:* most facts are from the USA, Germany, Sweden, the UK, France and the Netherlands. China installs more robots than all others together, yet we have almost no task data from there. Item masses in W01-W05 come from Brazil.
- *Company size:* the factory data come mainly from large German firms of 2016 (F01-F09).
- *Sellers:* 17 rows are vendor statements. They are marked and rated low or medium.
- *Success stories:* the cost and payback rows (J17-J19, F19) are chosen good examples.
- *Age:* the US shop survey is from 2010 (J22-J24), the packing study from 2001 (W24, W25).
- *Item mass:* web-shop sellers declare it themselves, and it may include packaging.
- *Laboratory values:* sanding (S07), screwing (S05, S06) and shelf heights (W26) come from tests, not from normal work.

**Conflicts to keep in mind**

- Sanding: about 48 N by people, 2.5-15 N in robot papers (S07, S08, S09). The robot papers used small arms, so their value shows what the arm could do, not what the work needs.
- Set-up time: 2.5-3.5 h (J22) against 27-50 min (J25) and 10-15 min (J14). Different work, different years, and the last is a vendor statement.
- Item mass: 0.7 kg in a web shop (W01), 6.7 kg for grocery cases (W06). Both are right; they are different jobs.
- Screw torque: tables differ by about 10 % because they assume different friction (S01-S04).

## 6. Corrections (after the third review)

1. **W19:** 80 N is the downward force of an arm on an item while it turns the item on a conveyor. We had read it as pressing items into full bins. The need "80 N into bins" is removed from card 4, section 3 and the class table. No measured value for pressing into a bin is known to us.
2. **F15:** the EU-OSHA case is a lifting cell: the cobot takes parts of 2.5-3.5 kg from a line, holds them for a check and puts them on a pallet. There is no lathe. The value is removed from card 1. The only lathe value we have is 0.5 kg (F01).
3. **F03:** counted again over the 21 data sheets: three shifts 9, two to three 2, two 6, one to two 2, one 2. "2 shifts" became "2-3 shifts" in cards 7 and 9 and in section 1.
4. **W01 to W03:** the file has 112,632 sold items with a mass, not 112,624. No percentage changes.
5. **W16:** filling shelves (stowing), one site, the company's own number.
6. **S07:** 21 people, mean age 26, self-rated experience 2.33: not professional sanders. 48 N is what these people used, not a requirement of the trade.
7. **robots.csv:** stopping data were found for Doosan A0509 and M0609 and for Fairino FR3 and FR5 (ten arms of 69, six before; 13 since 24 December 2026, when the FANUC manuals were read). The reach of the reBot RS, 754.7 mm, is with the gripper; without it is 587.5 mm.
8. **Matching (match.txt):** pushing force is no longer turned into payload. A rated payload says nothing about a push sideways or for hours, so the rows "clip" and "sanding" are gone.
