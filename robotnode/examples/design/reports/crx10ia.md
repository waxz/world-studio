# Design check

Robot `../../../examples/robots/fanuc_crx10ia/crx10ia.urdf`; payload 10.0 kg; required safety factor 2; motion limits: speed x0.5, accel [4, 4, 6, 10, 10, 10] rad/s^2.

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
| J1 | 0.0 | 179.6 | 179.6 | 20.7 | 400.0 | 180.0 | 2.23 | 8.71 | 1.05 | 2.01 |
| J2 | 253.3 | 464.2 | 464.2 | 166.5 | 400.0 | 180.0 | 0.86 | 1.08 | 1.05 | 2.01 |
| J3 | 112.1 | 233.4 | 233.4 | 78.6 | 200.0 | 90.0 | 0.86 | 1.14 | 1.57 | 2.04 |
| J4 | 28.8 | 63.9 | 63.9 | 12.8 | 60.0 | 27.0 | 0.94 | 2.11 | 1.57 | 2.04 |
| J5 | 21.6 | 52.2 | 52.2 | 13.1 | 60.0 | 27.0 | 1.15 | 2.06 | 1.57 | 2.04 |
| J6 | 0.0 | 0.1 | 0.1 | 0.0 | 60.0 | 27.0 | 1180.07 | 5547.78 | 1.57 | 2.04 |

Payload the motors carry: **7.6 kg** (first limit: J2).

## Strength (voxel FEM)

| link | material | wall mm | bricks | link kg | stress MPa | peak MPa | yield MPa | safety factor | tip defl. mm | load-path check |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| J1_link | aluminium A356-T6 (cast) | 23.9 | 24149 | 10.67 | n/a | n/a | 165 | n/a | n/a | joint housing: the next joint is at the support |
| J2_link | aluminium A356-T6 (cast) | 9.3 | 40426 | 10.89 | 38.4 | 190.5 | 165 | 4.30 | 2.92 | F 0%, M 1% |
| J3_link | aluminium A356-T6 (cast) | 11.2 | 13696 | 4.16 | n/a | n/a | 165 | n/a | n/a | joint housing: the next joint is at the support |
| J4_link | aluminium A356-T6 (cast) | 8.6 | 26533 | 3.97 | 40.6 | 132.2 | 165 | 4.06 | 1.71 | F 1%, M 2% |
| J5_link | aluminium A356-T6 (cast) | 11.8 | 21445 | 2.51 | 9.8 | 41.7 | 165 | 16.87 | 0.10 | F 0%, M 2% |
| J6_link | aluminium A356-T6 (cast) | - | 18381 | 1.30 | n/a | n/a | 165 | n/a | n/a | joint housing: the next joint is at the support |

Load-path check: the FEM support reaction against the proximal wrench of the rigid-body dynamics (force and moment, relative difference; a few percent expected, more where the link's CAD centre of mass is not where its mesh puts it).

Payload each link carries at the required safety factor (stress affine in the payload): J2_link 28.6 kg, J4_link 24.6 kg, J5_link 101.3 kg.

## Trade-off: J4_link

| material | wall mm | link kg | arm kg | stress MPa | safety factor | tip defl. mm | min motor margin | payload capacity kg | limited by |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| aluminium A356-T6 (cast) | - | 15.39 | 49.44 | 3.9 | 42.48 | 0.04 | 0.65 | 1.5 | J2 |
| aluminium A356-T6 (cast) | 10.0 | 6.10 | 40.16 | 36.1 | 4.57 | 1.02 | 0.79 | 5.8 | J2 |
| aluminium A356-T6 (cast) | 8.0 | 5.37 | 39.43 | 48.1 | 3.43 | 2.23 | 0.80 | 6.1 | J2 |
| aluminium A356-T6 (cast) | 6.0 | 4.62 | 38.68 | 79.4 | 2.08 | 6.40 | 0.81 | 6.5 | J2 |
| aluminium A356-T6 (cast) | 4.7 | 4.12 | 38.18 | 119.1 | 1.39 | 15.37 | 0.82 | 6.7 | J2 |

## Verdict

- FAIL J2: peak torque margin 0.86 (<1)
- warn J2: continuous torque margin 1.08 (<1.2)
- FAIL J2: hold margin 0.71 (<1)
- FAIL J3: peak torque margin 0.86 (<1)
- warn J3: continuous torque margin 1.14 (<1.2)
- FAIL J3: hold margin 0.80 (<1)
- FAIL J4: peak torque margin 0.94 (<1)
- FAIL J4: hold margin 0.94 (<1)
- warn J5: peak torque margin 1.15 (<1.2)
