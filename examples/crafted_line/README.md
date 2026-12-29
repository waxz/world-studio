# A line of crafted machines

Every machine here was drawn in CAD (a STEP) and made into an asset by [model-crafter](https://github.com/waxz/model-crafter): the
belts, the push diverter, the wheel diverter, the turntable, the elevator, the photo-eyes and the laser banner. Only the parcels'
source and the bins are robotnode's library.

![The line: the laser banner over the infeed, the pusher, the wheels, the buffer belt, the turntable, the elevator, the upper belt](line.png)

```
python -m robotnode line examples/crafted_line                        # MuJoCo
python -m robotnode line examples/crafted_line --simulator steel      # Steel (an NVIDIA card)
worldstudio/run.sh studio examples/crafted_line                       # in the studio
```

The laser banner measures each parcel; `plc.py` decides: wider than 0.28 m, pushed off to the left; else longer than 0.37 m, steered
off to the right; the rest turned 90° on the table, lifted 1 m and carried off on the upper belt. The buffer belt holds a parcel until
the table is back.

| asset | its links and joints | what the program uses |
|---|---|---|
| `belt_2m`, `belt_high` | a frame, a belt (`surfaces`) | `run`, `speed`; `belt_high` has a photo-eye of its own (`upper_eye`) |
| `push_diverter` | a paddle that slides 0.65 m, 1 m/s, 400 N | `push: home / pushed` |
| `wheel_diverter` | 24 wheels, each on a swivel, ±60° | `steer: straight / right / left`, or degrees |
| `turntable` | a deck that turns 0 to 180° | `turn: in / out / around` (0, 90, 180°); its surface has `turns: true`: the parcel turns with it |
| `elevator` | a carriage that rises 1 m, with a belt | `level: low / high` |
| `photo_eye`, `laser_gate` | a stand, its beams | `io.blocked`, `io.new_edges`, `io.measured` |

Only what a parcel can touch collides: the belts and their rails, the paddle and its rod, the wheels, the turntable's strips, the lift's rails.
Frames, legs and motors are only seen: a robot arm put here would go through them too. The photo-eyes' and the banner's beams are thin rods in the
STEP that model-crafter writes as sensors. Both are chosen in `cad/machines.py` (`hit`, `beam`), or in model-crafter's page: *Export → Collision Parts*.

## Change a machine, or put in your own

`cad/machines.py` has the drawings, the joints and what the asset.yaml says of them; `cad/make.py` writes the STEP files, model-crafter's
robot definitions (`cad/step/NAME.robot.json`: links, joints, which parts collide, the asset export's settings) and the assets again (model-crafter beside this repository, or `$MODEL_CRAFTER`):

```
~/.venv/bin/python examples/crafted_line/cad/make.py turntable
```

With a STEP of your own: open it in model-crafter, put its parts into links, give it its joints and choose what collides there, then
`python -m model_crafter asset FILE.step --out DIR --name NAME --to .../assets --joints --origin cad`, and write its `surfaces`
and `actuators` (and `sensors` not drawn as beams) into the asset.yaml (robotnode/README.md, "Machines from files"). They are kept when you export it again.

The masses are the drawn solids' as aluminium, the forces and speeds round numbers: not a real machine's. In Steel nothing holds a moving
part back (a jammed paddle goes on).
