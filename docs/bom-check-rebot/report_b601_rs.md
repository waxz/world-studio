# BOM check: reBot B601-RS

Assembly: `reBot_B601_RS_v1.0_20260625.step` (263 parts, 57 kinds). BOM: `README.md` (66 rows compared, 14 in skipped sections).

**48 rows agree, 9 differ**; 1 part variants to check; 5 kinds of part in the assembly that no row accounts for; 7 rows not drawn, 2 optional.

## To look at

| BOM row | BOM qty | Assembly | Found | Result | Note |
|---|---|---|---|---|---|
| 2-RSM1-ROTOR-1 | 1 | 2-RSM1-ROTOR-1 | 1 | ✓ | named twice in the BOM (Motor 1 Bearing Mount, 1; Link1 Bottom Metal, 3): the bottom plate is likely 2-RSM1-STATOR-2 |
| 2-RSM-ROTOR-R | 4 | 2-RSM-ROTOR-R | 1 | **differs** | BOM typo? its left twin 2-RSM-ROTOR-L is 1 |
| 2-RSM1-ROTOR-1 | 3 | 2-RSM1-ROTOR-1 | 1 | **differs** | named twice in the BOM (Motor 1 Bearing Mount, 1; Link1 Bottom Metal, 3): the bottom plate is likely 2-RSM1-STATOR-2 |
| 2-CD | 3 | 2-CD | 8 | **differs** | the assembly has a disc at 8 joint ends |
| 2-Motor_Back_Spacer | 1 | – | 0 | **not in the assembly** |  |
| Bearing 6803ZZ | 3 | 6-BEARING-F6803ZZ-OD26ID17H5 | 2 | **differs** | found as F6803ZZ: check the variant |
| Silicone pad 30x9x2mm | 1 | 6-SILICONE-L30W9H2 | 4 | **differs** | the BOM probably counts one pack |
| Screw KM3*16mm screw | 8+ | – | 0 | **not in the assembly** |  |
| Screw HM3-6mm screw | 8+ | – | 0 | **not in the assembly** |  |
| Screw HM3-26mm screw | 6+ | – | 0 | **not in the assembly** |  |
| (no row) | – | 2-M7-ROTOR | 1 | **not in the BOM** | [35.0, 35.0, 9.5] mm; the gripper motor's flange the pinion sits on: missing from the BOM |
| (no row) | – | 2-RSM1-STATOR-2 | 1 | **not in the BOM** | [95.0, 95.0, 8.0] mm; likely the BOM's 'Link1 Bottom Metal' (named there as 2-RSM1-ROTOR-1) |
| (no row) | – | 2-SPACE-M4-STATOR | 1 | **not in the BOM** | [63.0, 63.0, 5.5] mm; missing from the BOM |
| (no row) | – | 9-SOCKET-XT30-2-2 | 2 | **not in the BOM** | [15.5, 11.3, 5.2] mm; the base's sockets (not in the BOM) |
| (no row) | – | 9-XT30_2_2-V1 | 12 | **not in the BOM** | [24.9, 21.2, 19.3] mm; the cables' plugs (the BOM lists the cables) |

## 🖨️ 3D Printed Parts

| BOM row | File / spec | BOM qty | Assembly part | Found | Size (mm) | Result |
|---|---|---|---|---|---|---|
| Robotic Arm Base Platform | 1-BASE-PLATE | 1 | 1-BASE-PLATE | 1 | [200.0, 140.0, 10.0] | ✓ |
| Robotic Arm Base Link | 1-RSM1-STATOR-1 | 1 | 1-RSM1-STATOR-1 | 1 | [95.0, 95.0, 60.0] | ✓ |
| Upper Arm Left Filler | 1-DOWN-DL | 1 | 1-DOWN-DL | 1 | [93.4, 40.0, 15.0] | ✓ |
| Upper Arm Right Filler | 1-DOWN-DR | 1 | 1-DOWN-DR | 1 | [93.4, 40.0, 15.0] | ✓ |
| Upper Arm and Lower Arm Center Filler | 1-SPACE-UP | 2 | 1-SPACE-UP | 2 | [134.0, 59.5, 40.0] | ✓ |
| Arm Handle | 1-HANDLE | 1 | 1-HANDLE | 1 | [59.5, 25.0, 23.0] | ✓ |
| Upper and Lower Arm Cover | 1-COVER | 2 | 1-COVER | 2 | [95.1, 66.1, 29.2] | ✓ |
| Lower Arm Left Filler | 1-UP-DL | 1 | 1-UP-DL | 1 | [93.4, 40.0, 15.0] | ✓ |
| Lower Arm Right Filler | 1-UP-DR | 1 | 1-UP-DR | 1 | [93.4, 40.0, 15.0] | ✓ |
| Gripper Horizontal Limit | 1-STOPPER-1 | 1 | 1-STOPPER-1 | 1 | [53.0, 38.0, 32.0] | ✓ |
| Gripper Slider Support Bracket | 1-RAIL-BASE-2 | 1 | 1-RAIL-BASE-2 | 1 | [184.1, 68.1, 30.0] | ✓ |
| Gripper Finger | 1-CLIP | 2 | 1-CLIP | 2 | [64.8, 38.4, 31.4] | ✓ |
| Wiring Harness Clips for Two Sides of Motor 1 | RS_Motor1_wiring_harness_clip | 2 | – | 0 | – | not in the assembly (optional) |
| XT30 Blank Plug (covers an unused gripper connector) | XT30_blank_plug | 1 | – | 0 | – | not in the assembly (optional) |

## 🔩 CNC Machined Metal Parts

| BOM row | File / spec | BOM qty | Assembly part | Found | Size (mm) | Result |
|---|---|---|---|---|---|---|
| Motor 1 Bearing Mount | 2-RSM1-ROTOR-1 | 1 | 2-RSM1-ROTOR-1 | 1 | [78.0, 74.5, 20.4] | ✓ |
| Link1 Left Metal | 2-RSM-ROTOR-L | 1 | 2-RSM-ROTOR-L | 1 | [97.0, 86.5, 19.0] | ✓ |
| Link1 Right Metal | 2-RSM-ROTOR-R | 4 | 2-RSM-ROTOR-R | 1 | [97.0, 86.5, 15.5] | **differs** |
| Link1 Bottom Metal | 2-RSM1-ROTOR-1 | 3 | 2-RSM1-ROTOR-1 | 1 | [78.0, 74.5, 20.4] | **differs** |
| Joint Metal Disc | 2-CD | 3 | 2-CD | 8 | [40.0, 40.0, 3.0] | **differs** |
| RS06 Front Extesnion | 2-RSM2-STATOR-1 | 2 | 2-RSM2-STATOR-1 | 2 | [84.5, 82.0, 5.0] | ✓ |
| RS06 Back Extesnion | 2-RSM2-STATOR-2 | 2 | 2-RSM2-STATOR-2 | 2 | [87.3, 82.0, 21.5] | ✓ |
| Link2 Left and Right Metal | 2-LINK-2_3 | 2 | 2-LINK-2_3 | 2 | [303.0, 67.0, 18.0] | ✓ |
| Upper Limit L | 2-Upper-Limit_L | 1 | 2-Upper-Limit_L | 1 | [50.5, 39.2, 13.5] | ✓ |
| Upper Limit R | 2-Upper-Limit_R | 1 | 2-Upper-Limit_R | 1 | [50.5, 39.2, 13.5] | ✓ |
| Lower & Upper Link L | 2-RSM3-ROTATOR-L | 1 | 2-RSM3-ROTATOR-L | 1 | [122.7, 92.0, 19.0] | ✓ |
| Lower & Upper Link R | 2-RSM3-ROTATOR-R | 1 | 2-RSM3-ROTATOR-R | 1 | [122.8, 92.0, 15.5] | ✓ |
| Link3 Left Metal | 2-LINK-3_4-L | 1 | 2-LINK-3_4-L | 1 | [281.2, 57.0, 18.0] | ✓ |
| Link3 Right Metal | 2-LINK-3_4-R | 1 | 2-LINK-3_4-R | 1 | [281.2, 57.0, 18.0] | ✓ |
| Link3 Right & Left Link | 2-SPACE-UP-2 | 1 | 2-SPACE-UP-2 | 1 | [59.5, 40.0, 17.8] | ✓ |
| Motor4-7 Cable Fixing | 1-O-CLIP | 4 | 1-O-CLIP | 4 | [66.0, 63.0, 15.0] | ✓ |
| Motor4 Back Cable | 2-Motor_Back_Spacer | 1 | – | 0 | – | **not in the assembly** |
| Link4-5_L | 2-LINK-4_5-L | 1 | 2-LINK-4_5-L | 1 | [89.5, 83.5, 13.7] | ✓ |
| Link4-5_R | 2-LINK-4_5-R | 1 | 2-LINK-4_5-R | 1 | [89.5, 83.5, 15.7] | ✓ |
| Link5 | 2-RSM5-STATOR | 1 | 2-RSM5-STATOR | 1 | [98.3, 74.5, 8.0] | ✓ |
| Wrist_Connector_A | 2-RSM6-RORATOR-1 | 1 | 2-RSM6-RORATOR-1 | 1 | [58.0, 41.0, 13.7] | ✓ |
| Wrist_Connector_B | 2-RSM6-RORATOR-2 | 1 | 2-RSM6-RORATOR-2 | 1 | [75.0, 58.0, 8.0] | ✓ |
| Gripper Connector A | 2-M6-ROTOR | 1 | 2-M6-ROTOR | 1 | [35.6, 34.4, 6.0] | ✓ |
| Gripper Connector B | 2-M7-STATOR | 1 | 2-M7-STATOR | 1 | [56.8, 56.8, 9.5] | ✓ |
| Gripper Slider Metal Bracket | 2-RAIL-BASE-1 | 1 | 2-RAIL-BASE-1 | 1 | [176.3, 68.5, 3.0] | ✓ |
| Slider to Gripper Extension | 2-SLIDER-FIX | 2 | 2-SLIDER-FIX | 2 | [38.4, 26.2, 17.8] | ✓ |
| Rack | 2-RACK-1M | 2 | 2-RACK-1M | 2 | [90.0, 12.0, 6.0] | ✓ |

## 🛒 Purchased Parts (Standard Parts)

| BOM row | File / spec | BOM qty | Assembly part | Found | Size (mm) | Result |
|---|---|---|---|---|---|---|
| Brushless motor | RobStride RS00 | 4 | 9-M-RS00 | 4 | [57.1, 57.0, 52.0] | ✓ |
| Brushless motor | RobStride RS06 | 3 | 9-M-RS06 | 3 | [84.5, 82.0, 50.5] | ✓ |
| CAN-USB driver board | – | 1 | – | 0 | – | not drawn (electronics, cables, tools) |
| XT30 2+2 Power Separation Borrd | – | 1 | – | 0 | – | not drawn (electronics, cables, tools) |
| Bearing | 6803ZZ | 3 | 6-BEARING-F6803ZZ-OD26ID17H5 | 2 | [28.0, 28.0, 5.0] | **differs** |
| Bearing | AXK5578 | 1 | 6-THRUST-BEARING-OD78ID55H5 | 1 | [77.7, 77.7, 5.0] | ✓ |
| Linear rail | MGN9-170mm | 1 | 6-RAIL-170 | 1 | [170.0, 9.0, 6.5] | ✓ |
| Slider block | MGN9 | 2 | 6-SLIDER | 2 | [28.9, 20.0, 8.0] | ✓ |
| Gear | Module 1, boss type, 16 teeth, 6 mm bore | 1 | 5-GEAR-1M16C | 1 | [18.0, 18.0, 18.0] | ✓ |
| Silicone pad | 30x9x2mm | 1 | 6-SILICONE-L30W9H2 | 4 | [30.0, 9.0, 2.0] | **differs** |
| Screw | KM3*7mm screw | 80+ | 7-KM3-7 | 58 | [7.0, 6.0, 6.0] | ✓ (BOM includes spares) |
| Screw | KM3*16mm screw | 8+ | – | 0 | – | **not in the assembly** |
| Screw | KA3*12mm | 48+ | 7-KA3-12 | 34 | [12.0, 6.0, 6.0] | ✓ (BOM includes spares) |
| Screw | HM3-8mm screw | 60+ | 7-HM3-8 | 45 | [10.9, 5.5, 5.5] | ✓ (BOM includes spares) |
| Screw | HM3-30mm screw | 16+ | 7-HM3-30 | 8 | [32.9, 5.5, 5.5] | ✓ (BOM includes spares) |
| Screw | HM4-8mm set screw | 6+ | 7-HM4-8 | 6 | [12.0, 7.0, 7.0] | ✓ |
| Screw | HM4-16mm set screw | 18+ | 7-HM4-16 | 18 | [20.0, 7.0, 7.0] | ✓ |
| Screw | HM4-70mm set screw | 4+ | 7-HM4-70 | 4 | [74.0, 7.0, 7.0] | ✓ |
| Screw | HM3-6mm screw | 8+ | – | 0 | – | **not in the assembly** |
| Screw | HM3-26mm screw | 6+ | – | 0 | – | **not in the assembly** |
| XT30 2+2 Cable | Two Side Elbows 320mm | 1+ | – | 0 | – | not drawn (electronics, cables, tools) |
| XT30 2+2 Cable | Two Side Elbows 200mm | 4+ | – | 0 | – | not drawn (electronics, cables, tools) |
| XT30 2+2 Cable | One Side Elbow 300mm | 1+ | – | 0 | – | not drawn (electronics, cables, tools) |
| XT30 2+2 Cable | Two Side Straight | 1+ | – | 0 | – | not drawn (electronics, cables, tools) |
| Screwdriver set | Hex key set | 1 | – | 0 | – | not drawn (electronics, cables, tools) |

## Not compared (sections skipped by the rules)

About Fixing, Consumables BOM

