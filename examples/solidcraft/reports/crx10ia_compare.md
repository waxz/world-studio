# FANUC CRX-10iA: SolidCraft model against the reference URDF

Reference `examples/robots/fanuc_crx10ia/crx10ia.urdf` (FANUC fanuc_description, Apache-2.0); SolidCraft `examples/solidcraft/robots/crx10ia_sc/crx10ia_sc.urdf` (exported by the editor from `models/crx10ia_sc.sc.json`). Everything in the base_link frame, metres, kg, rad.

## Joints at the zero pose

| joint | position ref | position SC | Δ mm | axis Δ | limits Δ rad | effort ref / SC | velocity ref / SC | |
|---|---|---|---|---|---|---|---|---|
| J1 | [0.0, 0.0, 0.245] | [0.0, 0.0, 0.245] | 0.000 | 0.0e+00 | 0.0e+00 | 400 / 400 | 2.0944 / 2.0944 | ok |
| J2 | [0.0, 0.0, 0.245] | [0.0, 0.0, 0.245] | 0.000 | 6.1e-17 | 0.0e+00 | 400 / 400 | 2.0944 / 2.0944 | ok |
| J3 | [0.0, 0.0, 0.785] | [0.0, -0.0, 0.785] | 0.000 | 6.1e-17 | 0.0e+00 | 200 / 200 | 3.1416 / 3.1416 | ok |
| J4 | [0.0, 0.0, 0.785] | [0.0, -0.0, 0.785] | 0.000 | 1.4e-16 | 0.0e+00 | 60 / 60 | 3.1416 / 3.1416 | ok |
| J5 | [0.54, 0.0, 0.785] | [0.54, 0.0, 0.785] | 0.000 | 1.8e-16 | 0.0e+00 | 60 / 60 | 3.1416 / 3.1416 | ok |
| J6 | [0.54, -0.15, 0.785] | [0.54, -0.15, 0.785] | 0.000 | 2.5e-16 | 0.0e+00 | 60 / 60 | 3.1416 / 3.1416 | ok |

## Flange point at random poses

The point 0.16 m along the reference's J6 x axis (the flange), carried by J6 in each model.

| pose | flange ref | flange SC | Δ mm |
|---|---|---|---|
| zero | [0.7, -0.15, 0.785] | [0.7, -0.15, 0.785] | 0.0000 |
| random 1 | [0.7338, -0.6904, -0.2387] | [0.7338, -0.6904, -0.2387] | 0.0000 |
| random 2 | [0.2947, 0.8673, -0.2271] | [0.2947, 0.8673, -0.2271] | 0.0000 |
| random 3 | [0.338, 0.1255, 0.9315] | [0.338, 0.1255, 0.9315] | 0.0000 |
| random 4 | [-0.2023, -0.3248, -0.6475] | [-0.2023, -0.3248, -0.6475] | 0.0000 |
| random 5 | [-0.1303, -0.2034, 1.1723] | [-0.1303, -0.2034, 1.1723] | 0.0000 |

Worst 0.0000 mm: ok

## Mass, centre of mass, inertia (zero pose, base frame)

| link | mass ref | mass SC | com Δ mm | inertia Δ (rel. to the largest term) | |
|---|---|---|---|---|---|
| base_link | 4.517 | 4.517 | 0.000 | 0.0e+00 | ok |
| J1_link | 10.673 | 10.673 | 0.000 | 0.0e+00 | ok |
| J2_link | 10.892 | 10.892 | 0.000 | 4.7e-17 | ok |
| J3_link | 4.162 | 4.162 | 0.000 | 5.3e-18 | ok |
| J4_link | 3.969 | 3.969 | 0.000 | 1.1e-16 | ok |
| J5_link | 2.509 | 2.509 | 0.000 | 4.9e-17 | ok |
| J6_link | 1.305 | 1.305 | 0.000 | 8.2e-18 | ok |

Total mass: reference 38.027 kg, SolidCraft 38.027 kg.

## Shapes (reference collision mesh against the SolidCraft part)

The SolidCraft parts are boxes and cylinders sized to the reference's collision bounding boxes, so the bounding boxes agree where the part is a box and the volumes differ (a primitive is solid and convex, the mesh is not). The reference's visual meshes (Collada, 14 files) are detailed CAD and not comparable to primitives.

| link | bbox ref min → max (mm) | bbox SC min → max (mm) | max edge Δ mm | bbox IoU | volume ref / SC (L) |
|---|---|---|---|---|---|
| base_link | [-99, -95, 0] → [95, 95, 85] | [-97, -95, 0] → [93, 95, 85] | 2.0 | 0.98 | 2.24 / 2.40 |
| J1_link | [-79, -119, 86] → [79, 80, 325] | [-75, -75, 86] → [75, 75, 325] | 44.0 | 0.71 | 5.94 / 4.22 |
| J2_link | [-79, -298, 166] → [79, -76, 853] | [-79, -298, 166] → [79, -76, 853] | 0.0 | 1.00 | 17.18 / 24.15 |
| J3_link | [-70, -75, 715] → [153, 64, 855] | [-70, -75, 715] → [153, 64, 855] | 0.0 | 1.00 | 3.04 / 4.35 |
| J4_link | [154, -64, 728] → [593, 58, 842] | [154, -60, 728] → [593, 54, 842] | 4.2 | 0.93 | 4.42 / 4.44 |
| J5_link | [482, -208, 728] → [640, -65, 842] | [482, -208, 728] → [640, -65, 842] | 0.0 | 1.00 | 1.62 / 2.55 |
| J6_link | [640, -204, 739] → [700, -88, 831] | [641, -192, 739] → [700, -100, 831] | 12.5 | 0.79 | 0.40 / 0.40 |

## Verdict

Kinematics and mass data match the reference to the tolerances above.
