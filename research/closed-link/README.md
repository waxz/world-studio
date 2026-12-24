# Closed links for the reBot B601-RS

Six parts and eight small strips replace the two pairs of stepped link plates and the two printed centre boxes (`1-SPACE-UP`). Motors, elbow brackets and screw positions stay the same. **Calculated only: nothing was built or measured.**

| File | Part | Mass |
|---|---|---|
| `upper_plate_left/right.step` | straight plate, 3 mm aluminium 5052 | 84 g each |
| `upper_tube.step` | rectangular tube 40 x 59.5 x 2 mm, 134 mm long | 137 g |
| `fore_plate_left/right.step` | straight plate, 3 mm aluminium 5052. Elbow: four 2.5 mm holes, **to be tapped M3**. Left plate: also two 3.8 mm pilot holes for the bracket pins | 72 g each |
| `fore_tube.step` | same tube with one extra relief hole on each side | 137 g |
| `strip.step` | **order 8**: aluminium strip 27 x 33 x 5 mm, two 2.5 mm holes, **to be tapped M3**. Sits inside the tube behind the wall | 12 g each |

Also needed: 18 steel dowel pins 4 x 10 mm (16 for the tubes, 2 for the elbow) and 16 countersunk screws M3 x 10 for the tubes.

Drop of the tool with 2 kg, arm stretched, joints rigid: about 6.1 mm today (2.0 to 8.1), 0.96 mm with the straight plates alone, 0.59 mm with the tubes.

**Correction, 24 December 2026.** The first version of the two forearm plates had plain 3.2 mm holes at the elbow bracket. The bracket's screws end in threads *in this plate*, so they would have had nothing to hold. Do not use the first version. The holes are now 2.5 mm, for tapping M3.

**Two pins at the elbow (left plate = motor side)**

Without pins, the four M3 screws are calculated to slide before the elbow motor reaches its peak torque (report, section 3.9). Two steel dowel pins 4 x 10 mm, the size the arm already uses at its motors, stop that.

1. On the bench, screw the left elbow bracket to the left forearm plate with its four M3 screws. Leave cross piece, tube and round cover off.
2. From the inside of the plate, drill through both pilot holes into the bracket with 3.8 mm, right through (3 mm plate + 7.4 mm bracket).
3. Ream both holes to 4H7 through both parts in one go. Remove the chips.
4. Press in the pins until they are flush with the inside of the plate. They end 0.4 mm below the round cover. The cross piece inside and the cover outside keep them in place.
5. Keep this bracket and this plate together as a pair.

Strength at 36 N m, if the pins carried everything and the screws nothing: 1.25 kN per pin (34.9 mm apart), 104 MPa pressure in the plate (5052-H32 yields at about 193 MPa) and 99 MPa shear in the pin. The right plate needs no pins: its bracket turns in a free bearing and carries about a tenth. `tools/check_closed_links.py` reads the files back and checks holes and clearance.

**Tube joint (both links)**

The first version had only eight M3 screws per tube. At peak motor torque one of them would have to hold up to 491 N by friction; an M3 screw can hold about 350 N (class 8.8) or 250 N (stainless). Twice the screws would lower this to 378 N, still too much. So each tube now gets eight pins, one beside each screw. Even if the screws gave no friction at all, a pin would carry at most 543 N: 68 MPa pressure in the 2 mm wall (5052-H32 yields at about 193 MPa) and 43 MPa shear in the pin. For links 30 % longer it would be 610 N.

1. Put a strip inside each tube end, behind the left and the right wall, with its two threaded holes under the screw holes. Fasten the plate with M3 x 10 countersunk screws.
2. From outside, drill through the 3.8 mm pilot holes in the plate, through wall and strip (10 mm in all). Ream to 4H7 through all three in one go. Remove the chips.
3. Mark plates, tube and strips as one set. Take them apart if the motors need it, and press in the pins last, from outside, until flush. Use retaining compound: nothing else holds these pins. If you want to open the link again, buy pins with an internal thread.

Do not move the pins to the middle line of the plate: there they carry almost nothing (calculated).

**Before you order**

- Strips and pins add about 0.11 kg to the arm (payload about 0.03 kg less at full reach).
- The maker's covers, side fillers and handle no longer fit. The cable path through the tubes is not checked.
- Collisions were checked in the drawn pose only (`check.json`; the 0.3 mm entries are the M3 x 8 bracket screws biting into their threads).

Made by `tools/closed_link_cad.py`; calculated by `tools/study_links.py`, run `20261224-090623_study-links`, and `tools/study_tube_joint.py`, run `20261224-103648_study-tube-joint`. Hole positions were taken from the design files of Seeed Studio (CERN-OHL-W-2.0); check its terms before you pass these files on.
