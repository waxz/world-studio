"""The analysis of a run, on a PC: the robot model (Pinocchio + Coal), the precheck, the checks on a recorded run,
the HTML report, the GIF, and the curve tools. `pip install 'dryrun[analysis]'` (Pinocchio, plotly); the GIF needs
`dryrun[mujoco]`.

    model.py      the URDF in Pinocchio and Coal: mass, limits, gravity, inverse dynamics, self-clearance
    precheck.py   the targets on the model alone
    checks.py     the checks on a run and the cross-check of the simulator with Pinocchio; as_sim for a robot's run
    analyze.py    a run's folder analysed: analysis.json (`dryrun analyze`)
    report.py     report.html
    render.py     NAME.gif (`dryrun gif`)
    curve.py      `dryrun curve fit | preview`
"""
