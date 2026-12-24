# The examples workspace

A **workspace** is a folder of projects; worldstudio opens one and switches between its projects in the page. A
**project** is a folder with a `project.yaml` (robotnode/project.py) and the files it uses beside it. The robots'
configs live in `robots/`, shared: a project names them by path.

```
examples/                    this workspace
  README.md
  robots/                    the robots' configs (robotnode/config.py), shared by the projects; not a project
    ur5e_reach.yaml          the UR5e, a reach controller (the tool between two points)
    ur5e_teleop.yaml         the UR5e, the task controller (hold, home, teleop, replay, forward)
    crx10ia_teleop.yaml      the FANUC CRX-10iA, the task controller
    ur5e_actuator.yaml       their drives (runner.actuator)
    crx10ia_actuator.yaml
    plugins/                 your own code: a planner (quintic_planner.py), a joint controller (pd_gravity.py)
  recordings/                what replay and record tasks keep (npz; not in git)
  (and the other projects of this workspace: rebot_b601_dm, rebot_b601_rs, rebot_b601_rs_mit, rebot_mit, parol6, parol6_pd, parol6_mit, fanuc_crx, ...,
   each with its README; their robots' models beside them in model/)
  two_arm_cell/              a project: two robots, a line, a cell, a fieldbus
    project.yaml             its robots (../robots/...), where they stand, the world, the line, the cell, its nodes
    cell_plc.py              the line's PLC program (in the simulator: line.controllers)
    cell_fieldbus.yaml       the fieldbus's channels (TCP: plc on 5101, demo on 5102; line.fieldbus.config)
    cell_plc_tcp.py          a PLC program for robotnode's PLC stand-in on channel plc (line.fieldbus.plc)
    logs/                    the gateway's performance log (gateway_perf.csv; not in git)
  long_line_plc/             a project without robots: parcels and belts, its PLC over TCP (examples/long_line is the
                             same loop for the main studio, no PLC)
    project.yaml             a 113 m loop of belts and curves at 2 m/s, a source of up to 300 parcels; its nodes
    line_fieldbus.yaml       the fieldbus's channel loop (TCP 5201): every belt, the source, the lap eye, the chute
    line_plc_tcp.py          the loop's PLC program (robotnode's PLC stand-in, the node "plc loop"): the belts run,
                             the source feeds only while every belt moves, about 150 parcels kept on the loop
  fea_crx10ia/               a project to check a robot's design: the CRX-10iA on the ground, a bench
    project.yaml             its robot and world; the check itself is the studio's Design tab
  design/                    the Design tab's settings (not a project): NAME.design.yaml, the reports in reports/
    crx10ia.design.yaml      the CRX-10iA's check: model, payload, material, load test, motors, a lighter-forearm sweep
    reports/                 what a run wrote (NAME.md for reading, NAME.json for the page)
```

The URDFs are the repository's: a config in `robots/` names its URDF beside it (`ur5e/ur5e.urdf`); a project or design in another folder, `../robots/...`.

## The simulator a project needs

The project switcher (the project's name in the top bar) lists the simulators each project runs in, read from its robots' `runner.kind`,
the cell's `simulator`, the project's own `simulator:` and MuJoCo for a line. One this machine lacks (MuJoCo not in the nodes' Python,
Isaac Sim without `ISAAC_PY` or without `isaacsim` in it) is marked red with what to do, and the project is not opened.

## Open it

```bash
worldstudio/run.sh project                                    # the studio on this workspace, two_arm_cell open
worldstudio/run.sh project examples/long_line_plc             # the long line with its PLC open
python -m worldstudio examples                      # (run.sh's: the last project opened here)
worldstudio/run.sh project examples/fea_crx10ia     # the design check: open the Design tab, Run
worldstudio/run.sh design                                     # the same check in the terminal (--no-fem: the budget only)
```

The project's name in the studio's top bar opens the switcher (this workspace's projects, *+ New*). The studio runs
the open project's nodes (the cell or the runners, the line, the fieldbus, the controllers) and switches them with
the project: those that autostart (the project's `nodes:`); the others (two_arm_cell's *belt demo*, a TCP client that
runs the CRX's feed conveyor over the fieldbus) from the nodes' list or the Fieldbus tab. Without the studio, each node by hand:

```bash
python -m robotnode cell examples/two_arm_cell                # the robots and the line in one MuJoCo
python -m robotnode controller examples/robots/ur5e_teleop.yaml --project examples/two_arm_cell
python -m robotnode line examples/long_line_plc --bench           # the line alone, its pace printed
python -m robotnode selftest examples/robots/ur5e_reach.yaml  # a robot alone, a check (no project)
```

## Add a project

*+ New* in the switcher (or `python -m worldstudio examples --new "my cell"`) makes `my_cell/project.yaml`
with a ground. Then, in the page or in the file:

```yaml
project: {name: my cell, description: ...}
robots:                                  # robots' configs, relative to this file
  - ../robots/ur5e_teleop.yaml
  - {config: ../robots/crx10ia_teleop.yaml, base_pos: [0, 1.4, 0]}
world:
  ground: true
  objects: [...]                         # boxes, cylinders, spheres (Design)
  assets: [...]                          # the asset library: conveyors, sources, chutes, sensors (Layout)
line: {name: line, timestep: 0.004}      # the conveyors moving parcels (robotnode line)
cell: {robots: [ur5e], line: true}       # robots and line in one simulator (robotnode cell)
```

## Add a robot

A config in `robots/` (copy `ur5e_teleop.yaml`): its URDF, its joints, its tool frame, its drives, its controller;
then name it in a project's `robots:`. A robot on real motors: `runner.kind: hardware` and `runner.hardware:` (the
robotnode README: the real robot); the studio then runs it standalone, out of the cell.
