# BOM check: reBot B601-DM

Assembly: `reBot_B601_DM_v1.1_20260625.step` (326 parts, 64 kinds). BOM: `readme.md` (68 rows compared, 15 in skipped sections).

**56 rows agree, 5 differ**; 0 part variants to check; 6 kinds of part in the assembly that no row accounts for; 6 rows not drawn, 1 optional.

## To look at

| BOM row | BOM qty | Assembly | Found | Result | Note |
|---|---|---|---|---|---|
| Silicone pad 30x9x2mm | 1 | SILICONE-L30W9H2 | 2 | **differs** | the BOM probably counts one pack |
| Screw HM3-25mm screw | 14+ | – | 0 | **not in the assembly** | the assembly has HM3-26 (6): length differs from the BOM; closest: HM3-6, HM3-26 |
| Screw KM3*9mm screw | 31+ | KM3-9 | 34 | **more than listed** | 34 in the assembly against 31+ |
| Dowel pin M4*8mm | several | – | 0 | **not in the assembly** | the assembly's pins: D4 x 7, 10, 14 and D3 x 8; none is the BOM's 4 x 8 or 4 x 12; closest: PIN-D4L14, PIN-D4L10, PIN-D4L7 |
| Dowel pin M4*12mm | several | – | 0 | **not in the assembly** | the assembly's pins: D4 x 7, 10, 14 and D3 x 8; none is the BOM's 4 x 8 or 4 x 12; closest: PIN-D4L14, PIN-D4L10, PIN-D4L7 |
| (no row) | – | HM3-26 | 6 | **not in the BOM** | [27.9, 5.5, 5.5] mm; the BOM lists HM3-25 (14+) |
| (no row) | – | PIN-D3L8 | 2 | **not in the BOM** | [8.0, 3.0, 3.0] mm; a 3 mm pin: not in the BOM |
| (no row) | – | PIN-D4L10 | 6 | **not in the BOM** | [10.0, 4.0, 4.0] mm; BOM lists dowel pins 4 x 8 and 4 x 12 only |
| (no row) | – | PIN-D4L14 | 3 | **not in the BOM** | [14.0, 4.0, 4.0] mm; BOM lists dowel pins 4 x 8 and 4 x 12 only |
| (no row) | – | PIN-D4L7 | 6 | **not in the BOM** | [7.0, 4.0, 4.0] mm; BOM lists dowel pins 4 x 8 and 4 x 12 only |
| (no row) | – | S-M4-5-JIMI | 2 | **not in the BOM** | [5.0, 4.0, 4.0] mm; an M4 x 5 set screw ('jimi'): not in the BOM |

## 🖨️ 3D Printed Parts

| BOM row | File / spec | BOM qty | Assembly part | Found | Size (mm) | Result |
|---|---|---|---|---|---|---|
| Robotic Arm Base Platform | 01_BASE_Plate | 1 | 01_BASE_Plate | 1 | [200.0, 140.0, 14.8] | ✓ |
| Robotic Arm Base Link | 01_BASE_Link | 1 | 01_BASE_Link | 1 | [92.0, 92.0, 63.7] | ✓ |
| Upper Arm Left Filler | 01_Upper_Arm_Fuller_L | 1 | 01_Upper_Arm_Fuller_L | 1 | [133.7, 34.6, 20.6] | ✓ |
| Upper Arm Right Filler | 01_Upper_Arm_Fuller_R | 1 | 01_Upper_Arm_Fuller_R | 1 | [133.7, 34.6, 20.6] | ✓ |
| Upper Arm Center Filler | 01_Upper_Arm_Fuller_M | 1 | 01_Upper_Arm_Fuller_M | 1 | [189.9, 59.4, 53.6] | ✓ |
| Upper Arm Horizontal Limit Block | 01_Upper_Arm_Limit | 1 | 01_Upper_Arm_Limit | 1 | [71.2, 21.2, 17.8] | ✓ |
| Arm Handle | 01_Arm_Handle | 1 | 01_Arm_Handle | 1 | [65.2, 26.6, 23.2] | ✓ |
| Lower Arm Left Filler | 01_Lower_Arm_Filler_L | 1 | 01_Lower_Arm_Filler_L | 1 | [125.1, 31.6, 18.9] | ✓ |
| Lower Arm Right Filler | 01_Lower_Arm_Filler_R | 1 | 01_Lower_Arm_Filler_R | 1 | [125.1, 31.6, 18.9] | ✓ |
| Lower Arm Center Filler | 01_Lower_Arm_Filler_M | 1 | 01_Lower_Arm_Filler_M | 1 | [194.4, 63.9, 38.6] | ✓ |
| Upper Arm Cover | 01_Upper_Arm_Cover | 1 | 01_Upper_Arm_Cover | 1 | [73.8, 58.3, 24.9] | ✓ |
| Lower Arm Cover | 01_Lower_Arm_Cover | 1 | 01_Lower_Arm_Cover | 1 | [100.8, 67.4, 27.7] | ✓ |
| Motor 5 Protection Cover | 01_Motor_Cover | 1 | 01_Motor_Cover | 1 | [94.8, 63.1, 33.8] | ✓ |
| Gripper Horizontal Limit | 01_Lower_Arm_Limit | 1 | 01_Lower_Arm_Limit | 1 | [40.0, 35.9, 13.0] | ✓ |
| Gripper Slider Support Bracket | 01-Rail-Bracket | 1 | 01_Rail_Bracket | 1 | [184.1, 68.1, 30.0] | ✓ |
| Gripper Finger | 01_Finger | 2 | 01_Finger | 2 | [64.8, 39.2, 31.4] | ✓ |
| Motor 5 Cable Restraint | 01_Joint5_Cable Restraint_A | 1 | 01_Joint5_Cable Restraint_A | 1 | [79.0, 63.0, 17.5] | ✓ |
| Motor 6 & 7 Cable Restraint A | 01_Joint6_7_Cable Restraint_A | 2 | 01_Joint6_7_Cable Restraint_A | 2 | [77.0, 63.5, 12.4] | ✓ |
| Motor 6 & 7 Cable Restraint B | 01_Joint6_7_Cable Restraint_B | 2 | 01_Joint6_7_Cable Restraint_B | 2 | [77.0, 65.5, 21.1] | ✓ |
| Wiring Harness Clips for Two Sides of Motor 1 | DM_Motor1_wiring_harness_clip | 2 | – | 0 | – | not in the assembly (optional) |

## 🔩 CNC Machined Metal Parts

| BOM row | File / spec | BOM qty | Assembly part | Found | Size (mm) | Result |
|---|---|---|---|---|---|---|
| Motor 1 Bearing Mount | 02_Base_Reinforcement_Part | 1 | 02_Base_Reinforcement_Part | 1 | [92.0, 92.0, 7.0] | ✓ |
| Motor 1 Rotation Axis | 02_Arm_Yaw_Limit | 1 | 02_Arm_Yaw_Limit | 1 | [77.0, 77.0, 7.1] | ✓ |
| Motor 2–5 Front Spacer | 02_Motor_Front_Spacer | 4 | 02_Motor_Front_Spacer | 4 | [34.8, 34.8, 4.0] | ✓ |
| Motor 2–4 Rear Spacer | 02_Motor_Back_Spacer | 3 | 02_Motor_Back_Spacer | 3 | [57.0, 57.0, 5.0] | ✓ |
| Motor 2–4 Rear Flange | 02_FLANGE | 3 | 02_FLANGE | 3 | [34.8, 34.8, 9.8] | ✓ |
| Wrist Motor 5 Bracket | 02_Wrist_Bracket | 1 | 02_Wrist_Bracket | 1 | [92.9, 60.8, 8.0] | ✓ |
| Gripper Connector A | 02_Gripper_Connector_A | 1 | 02_Gripper_Connector_A | 1 | [35.6, 34.4, 6.0] | ✓ |
| Gripper Connector B | 02_Gripper_Connector_B | 1 | 02_Gripper_Connector_B | 1 | [56.8, 56.8, 9.5] | ✓ |
| Gripper Slider Metal Bracket | 02_Slider_Bracket | 1 | 02_Slider_Bracket | 1 | [176.3, 68.5, 3.0] | ✓ |
| Slider to Gripper Extension | 02_Slider_Extension | 2 | 02_Slider_Extension | 2 | [38.4, 26.2, 17.8] | ✓ |
| Upper-Lower Arm Link Left | 02_Lower_Upper_Link_L | 1 | 02_Lower_Upper_Link_L | 1 | [99.0, 76.2, 5.0] | ✓ |
| Upper-Lower Arm Link Right | 02_Lower_Upper_Link_R | 1 | 02_Lower_Upper_Link_R | 1 | [99.0, 76.2, 5.0] | ✓ |
| Lower Arm-Wrist Link Left | 02_Lower_Wrist_Link_L | 1 | 02_Lower_Wrist_Link_L | 1 | [103.9, 83.0, 3.0] | ✓ |
| Lower Arm-Wrist Link Right | 02_Lower_Wrist_Link_R | 1 | 02_Lower_Wrist_Link_R | 1 | [103.9, 83.0, 3.0] | ✓ |
| Gear Connector | 02_Gear_Connector | 1 | 02_Gear_Connector | 1 | [35.0, 35.0, 9.5] | ✓ |
| Rack | 02_Rack | 2 | 02_Rack | 2 | [90.0, 12.0, 6.0] | ✓ |
| Link 1 | 03_Link1 | 1 | 03_Link1 | 1 | [84.2, 83.9, 77.5] | ✓ |
| Link 2 | 03_Link2 | 2 | 03_Link2 | 2 | [321.0, 57.0, 23.0] | ✓ |
| Link 3 Left | 03_Link3_L | 1 | 03_Link3_L | 1 | [297.8, 57.0, 28.6] | ✓ |
| Link 3 Right | 03_Link3_R | 1 | 03_Link3_R | 1 | [297.8, 57.0, 27.6] | ✓ |
| Link 5 | 03_Link5 | 1 | 03_Link5 | 1 | [60.0, 60.0, 50.0] | ✓ |

## 🛒 Purchased Parts (Standard Parts)

| BOM row | File / spec | BOM qty | Assembly part | Found | Size (mm) | Result |
|---|---|---|---|---|---|---|
| Brushless motor | DM4310(V4) | 4 | DM-J4310 | 4 | [69.5, 57.0, 57.0] | ✓ |
| Brushless motor | DM4340P(V4) | 3 | DM-J4340P | 3 | [57.0, 57.0, 56.6] | ✓ |
| CAN-USB driver board | – | 1 | – | 0 | – | not drawn (electronics, cables, tools) |
| Bearing | 6707ZZ | 1 | 6707ZZ | 1 | [45.3, 44.8, 5.0] | ✓ |
| Bearing | 6803ZZ | 3 | 6803ZZ | 3 | [26.0, 26.0, 5.0] | ✓ |
| Bearing | AXK5578 | 1 | AXK5578 | 1 | [77.7, 77.7, 5.0] | ✓ |
| Linear rail | MGN9-170mm | 1 | RAIL-170 | 1 | [170.0, 9.0, 6.5] | ✓ |
| Slider block | MGN9 | 2 | SLIDER | 2 | [28.9, 20.0, 8.0] | ✓ |
| Gear | Module 1, boss type, 16 teeth, 6 mm bore | 1 | GEAR-1M16C | 1 | [19.5, 18.0, 18.0] | ✓ |
| Silicone pad | 30x9x2mm | 1 | SILICONE-L30W9H2 | 2 | [30.0, 9.0, 2.0] | **differs** |
| Screw | HM3-12mm screw | 14+ | HM3-12 | 7 | [14.9, 5.5, 5.5] | ✓ (BOM includes spares) |
| Screw | HM3-25mm screw | 14+ | – | 0 | – | **not in the assembly** |
| Screw | HM3-6mm screw | 16+ | HM3-6 | 8 | [8.9, 5.5, 5.5] | ✓ (BOM includes spares) |
| Screw | HM4-75mm set screw | 4+ | HM4-75 | 4 | [78.4, 6.8, 6.8] | ✓ |
| Screw | KM3*12mm screw | 30+ | KM3-12 | 22 | [12.0, 6.0, 6.0] | ✓ (BOM includes spares) |
| Screw | KM3*16mm screw | 34+ | KM3-16 | 26 | [16.0, 6.0, 6.0] | ✓ (BOM includes spares) |
| Screw | KM3*7mm screw | 76+ | KM3-7 | 64 | [7.0, 6.0, 6.0] | ✓ (BOM includes spares) |
| Screw | KM3*9mm screw | 31+ | KM3-9 | 34 | [9.0, 6.0, 6.0] | **more than listed** |
| Screw | KM3*8mm Socket Micro Profile Head Screw | 31+ | KM3-8-XIAO | 5 | [7.0, 4.2, 4.2] | ✓ (BOM includes spares) |
| Screw | KA3*12mm | 72+ | KA3-12 | 60 | [12.0, 6.0, 6.0] | ✓ (BOM includes spares) |
| Dowel pin | M4*8mm | several | – | 0 | – | **not in the assembly** |
| Dowel pin | M4*12mm | several | – | 0 | – | **not in the assembly** |
| Screwdriver set | Hex key set | 1 | – | 0 | – | not drawn (electronics, cables, tools) |
| – | XT30 2+2 350mm | 2 | – | 0 | – | not drawn (electronics, cables, tools) |
| – | XT30 2+2 350mm | 1 | – | 0 | – | not drawn (electronics, cables, tools) |
| – | XT30 2+2 200mm | 3 | – | 0 | – | not drawn (electronics, cables, tools) |
| – | XT30 2+2 200mm | 1 | – | 0 | – | not drawn (electronics, cables, tools) |

## Not compared (sections skipped by the rules)

About Fixing, Consumables BOM, Printed Parts BOM, 📷 Compatible Camera Mount

