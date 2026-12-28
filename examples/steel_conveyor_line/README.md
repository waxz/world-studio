# Conveyor line in Steel

`examples/conveyor_line`, run in Steel (Skild AI's solver in NVIDIA Newton 1.9, on the graphics card) instead of MuJoCo.
It uses the same layout, the same PLC program (`../conveyor_line/controller.py`), the same topics and the same page. Only
`line.simulator: steel` differs.

    worldstudio/run.sh project examples/steel_conveyor_line
    robotnode line examples/steel_conveyor_line            # the line alone

It needs Newton in the simulation venv (`~/.venv/bin/python -m pip install newton==1.9.0`, which brings Warp 1.20) and an NVIDIA card. In
WSL the driver is Windows' own: `docs/project-workflow.md`, section 5.

The code is in `robotnode/flow/steel_line.py`. Its moving machines are kinematic bodies, placed by their motors every scan:

| Machine | In Steel |
|---|---|
| Diverter (`diverter_1`) | its plate is a kinematic body; a parcel the plate touches is left to the push (no traction) |
| Elevator (`lift_1`) | its carriage and deck are kinematic bodies; the deck is a conveying surface |
| Wheel sorter (`sorter_1`) | 30 kinematic wheels, each steered by its row's motor; a parcel takes each wheel's own velocity |

## Changes made while getting it to match MuJoCo

Steel's contacts are stiff. A parcel stops dead where MuJoCo's soft contacts let it slide past. Four spots in the line caught parcels:

1. **Belt ends.** A parcel rests about 1 mm into the belt, so it ran square into the next conveyor's end face at the same height.
   Each free end of a flat conveying surface now gets a rounded nose: a cylinder that carries, like a real belt's nose bar.
   This is in Steel only (`_noses`). A belt's drums carry too.
2. **Chute entry legs.** The two legs under the top of a chute's slide poked 2 to 4 cm up through it. They now stop under it.
3. **Chute rails.** The slide's side rails ran in line with the bin's walls, and their top ends stood 8 cm above the conveyor deck.
   Parcels caught on the wall ends and on the rail tops. The rails are now 1 cm inside the walls and start 13 cm down the slope.
4. **Wasted contacts.** Contacts between the moving parts and the frame (and between moving parts) are filtered out:
   248 contacts down to 55, all of them real parcel contacts.

Changes 2 and 3 are in the shared chute asset (`robotnode/assets/shapes.py` and the library's `chute_slide.urdf`), so MuJoCo
gets the corrected chute too.

## Checked against MuJoCo (2026-12-25, w1, RTX 3070)

The table shows sensor edges and chute counts. MuJoCo is `examples/conveyor_line` with the same geometry.

| | MuJoCo 60 s | Steel 60 s | MuJoCo 180 s | Steel 180 s |
|---|---|---|---|---|
| Parcels spawned | 16 | 16 | 46 | 46 |
| eye_1, scan_1 (in) | 14, 14 | 14, 14 | 45, 45 | 45, 46 |
| eye_div, chute_reject (diverter) | 12, 6 | 12, 5 | 43, 21 | 43, 20 |
| banner_1, eye_3 (after the elevator) | 6, 4 | 6, 3 | 21, 19 | 21, 19 |
| chute_side (wheel sorter) | 1 | 1 | 9 | 8 |
| chute_out (keep, holds 8) | 2 | 2 | 7 | 10 (8 inside) |

The differences of one are a parcel arriving right at the moment the table was taken. Steel is also not repeatable from run
to run after about 30 s, because the card orders its contacts differently each time. At 180 s, chute_out counts parcels
that pile above the full bin's catch height and settle back in again.

**Since then (2026-12-28, RTX 5060):** a parcel no longer stubs at the seams between a curve's belt boxes (`examples/bench_long_line/README.md`
says why it did), and a chute's slide ends level with its floor: a 1 cm step there stopped a parcel that came down corner first. Every count
above is now MuJoCo's at 60 s, and at 180 s in three runs, except chute_out (8, 9 and 11; MuJoCo 7 on this computer).

Speed: 60 s of line takes 41 s (×1.46 real time), with 2 ms steps and a scan every 4 ms. Steel itself takes 0.6 ms a step;
the rest is the scan's work on the processor.

Not checked: the page in a browser with this project, a run longer than 180 s, Isaac, pallets (Steel refuses them), the
friction traction (Steel refuses it), stacking chutes.
