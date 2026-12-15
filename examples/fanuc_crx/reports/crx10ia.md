# Design check

Robot `../robots/fanuc_crx10ia/crx10ia.urdf`; payload 10.0 kg; required safety factor 2; motion limits: speed x1.0, accel [6, 6, 8, 14, 14, 14] rad/s^2.

## Mass budget

| link (joint) | structure kg | drive kg |
|---|---:|---:|
| J1_link (J1) | 10.67 | 0.00 |
| J2_link (J2) | 10.89 | 0.00 |
| J3_link (J3) | 4.16 | 0.00 |
| J4_link (J4) | 3.97 | 0.00 |
| J5_link (J5) | 2.51 | 0.00 |
| J6_link (J6) | 1.30 | 0.00 |

Base and fixed parts 4.52 kg; payload 10.00 kg; **total 48.03 kg** (without payload 38.03 kg). Payload to arm mass 0.26.

## Torque budget

Peak: the larger of holding and moving at the limits, the worst of the sampled poses. RMS: a pick-and-place-like cycle. Capability: motor torque x gear x efficiency.

| joint | hold N m | moving N m | peak N m | RMS N m | peak cap. N m | cont. cap. N m | peak margin | cont. margin | speed rad/s | speed margin |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| J1 | 0.0 | 359.4 | 359.4 | 45.8 | 360.0 | 162.0 | 1.00 | 3.54 | 2.09 | 1.00 |
| J2 | 253.3 | 620.2 | 620.2 | 211.1 | 360.0 | 162.0 | 0.58 | 0.77 | 2.09 | 1.00 |
| J3 | 111.8 | 313.8 | 313.8 | 97.6 | 180.0 | 81.0 | 0.57 | 0.83 | 3.14 | 1.02 |
| J4 | 28.8 | 88.8 | 88.8 | 16.7 | 54.0 | 24.3 | 0.61 | 1.46 | 3.14 | 1.02 |
| J5 | 21.6 | 91.9 | 91.9 | 15.6 | 54.0 | 24.3 | 0.59 | 1.56 | 3.14 | 1.02 |
| J6 | 0.0 | 0.1 | 0.1 | 0.0 | 54.0 | 24.3 | 519.64 | 2652.31 | 3.14 | 1.02 |

Payload the motors carry: **3.1 kg** (first limit: J2).

## Strength (voxel FEM)

| link | material | wall mm | bricks | link kg | stress MPa | peak MPa | yield MPa | safety factor | tip defl. mm | load-path check |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| J1_link | aluminium A356-T6 (cast) | 23.9 | 24149 | 10.67 | n/a | n/a | 165 | n/a | n/a | joint housing: the next joint is at the support |
| J2_link | aluminium A356-T6 (cast) | 9.3 | 40426 | 10.89 | 116.5 | 385.7 | 165 | 1.42 | 10.70 | F 0%, M 0% |
| J3_link | aluminium A356-T6 (cast) | 11.2 | 13696 | 4.16 | n/a | n/a | 165 | n/a | n/a | joint housing: the next joint is at the support |
| J4_link | aluminium A356-T6 (cast) | 8.6 | 26533 | 3.97 | 64.8 | 194.5 | 165 | 2.54 | 2.67 | F 1%, M 2% |
| J5_link | aluminium A356-T6 (cast) | 11.8 | 21445 | 2.51 | 18.3 | 79.5 | 165 | 9.01 | 0.20 | F 0%, M 2% |
| J6_link | aluminium A356-T6 (cast) | - | 18381 | 1.30 | n/a | n/a | 165 | n/a | n/a | joint housing: the next joint is at the support |

Load-path check: the FEM support reaction against the proximal wrench of the rigid-body dynamics (force and moment, relative difference; a few percent expected, more where the link's CAD centre of mass is not where its mesh puts it).

Payload each link carries at the required safety factor (stress affine in the payload): J2_link 5.5 kg, J4_link 13.8 kg, J5_link 51.6 kg.

## Trade-off: J3_link

| material | wall mm | link kg | arm kg | stress MPa | safety factor | tip defl. mm | min motor margin | payload capacity kg | limited by |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| aluminium A356-T6 (cast) | - | 9.02 | 42.88 | 0.0 | inf | 0.00 | 0.55 | 2.4 | J2 |
| aluminium A356-T6 (cast) | 8.0 | 5.75 | 39.62 | 0.0 | inf | 0.00 | 0.57 | 3.3 | J2 |
| aluminium A356-T6 (cast) | 6.0 | 5.30 | 39.16 | 0.0 | inf | 0.00 | 0.57 | 3.4 | J2 |
| aluminium A356-T6 (cast) | 4.0 | 4.81 | 38.67 | 0.0 | inf | 0.00 | 0.58 | 3.5 | J2 |
| aluminium A356-T6 (cast) | 3.8 | 4.76 | 38.63 | 0.0 | inf | 0.00 | 0.58 | 3.5 | J2 |

## Verdict

- warn J1: peak torque margin 1.00 (<1.2)
- warn J1: speed margin 1.00 (<1.2)
- FAIL J2: peak torque margin 0.58 (<1)
- FAIL J2: continuous torque margin 0.77 (<1)
- FAIL J2: hold margin 0.64 (<1)
- warn J2: speed margin 1.00 (<1.2)
- FAIL J3: peak torque margin 0.57 (<1)
- FAIL J3: continuous torque margin 0.83 (<1)
- FAIL J3: hold margin 0.72 (<1)
- warn J3: speed margin 1.02 (<1.2)
- FAIL J4: peak torque margin 0.61 (<1)
- FAIL J4: hold margin 0.84 (<1)
- warn J4: speed margin 1.02 (<1.2)
- FAIL J5: peak torque margin 0.59 (<1)
- warn J5: hold margin 1.12 (<1.2)
- warn J5: speed margin 1.02 (<1.2)
- warn J6: speed margin 1.02 (<1.2)
- FAIL J2_link: safety factor 1.42 < 2
