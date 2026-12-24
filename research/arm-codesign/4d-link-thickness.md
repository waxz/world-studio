# 4d Link thickness, with FEA

**In short.** The links of the reBot are probably strong enough. Stiffness and manufacturing set the limit, and thinner links gain little. So this extension has the lowest priority now.

## What papers show

- Zhou et al. (2012) optimize drives and lengths together (arm 16.7 → 9.9 kg) but without any strength check, and name this as future work.
- Bahari et al. (2026) check stress with a beam formula inside the search, but keep the cross-section fixed.
- Akande (2026, preprint) searches diameter, wall and material of two tubes. Limits: safety factor 2.5, first frequency 25 Hz, bending 1.5 mm, wall ≥ diameter/40. The final design touches the frequency and the wall limit, **not** the strength limit. 12,080 beam calculations took only 31 s.
- Li (2026, preprint) uses solid FEA and spreads the strain energy evenly: link structure 7.1 → 3.3 kg at 2.5 mm bending.
- Lee et al. (2024) make the links lighter *after* the search: joint torque −26 % and −17 %.

**Correction (23 December 2026):** we said before that nobody searches the structure and the motors together. This is wrong. Zhou and Bai (J. Mechanisms and Robotics 7, 2015) and Gulec and Ertugrul (Advances in Mechanical Engineering 15, 2023, read as abstract only) did it. So link thickness is no research gap for us, only a useful variable.

## Our first check

The cross-sections of the two main aluminium parts, cut from the open 3D model (`tools/link_section.py`), as beams:

| | Metal area | Bending stress at the highest motor torque | Yield of aluminium 6061-T6 |
|---|---|---|---|
| Upper arm | 150 to 230 mm² | about 25 MPa | 276 MPa |
| Forearm | 140 to 240 mm² | about 18 MPa | 276 MPa |

So strength is probably not the limit; **stiffness, screws, bearings and minimum wall** are. A thinner wall also gains little here (+5 % load for −30 % mass). This is why the wall has low priority for the reBot. It becomes more important for longer arms, for the torsion in a 7-joint upper arm, and when the links must carry belt or bar forces ([4a](4a-linkage.md): up to about 1,900 N).

*Limits of this check: no holes, no screws, no torsion; the mesh is not perfectly closed.*

## How to do it cheaply

$$\sigma=\frac{M_b\,c}{I},\qquad \delta=\int\frac{M_b\,\bar m}{E I}\,dx,\qquad f_1=\frac{1}{2\pi}\sqrt{\frac{k}{m_{eff}}}$$

($M_b$ bending moment, $c$ distance to the outer fibre, $I$ second moment of area, $\bar m$ moment from a unit force at the tool, $E$ stiffness of the material, $f_1$ first frequency.)

1. **Inside the search:** beam model with bending, torsion and the motor weights; limits on stress, bending, frequency and wall.
2. **Finalists:** solid FEA. Our repository already has a voxel FEA for links (`worldstudio design-check`).
3. **Report the difference** between 1 and 2, and test one link with weights.
4. Load cases: full load stretched out, **emergency stop**, hit at the tool. No paper we read uses a stop as a load case.
