"""The two-arm cell's line program (robotnode line runs step(io) every scan; robotnode/flow/controls.py): the wheel
sorter steers every second parcel eye_2 sees off its open right side into the side bin (-30 degrees: to the right;
held 2.5 s, as long as a parcel takes to cross the 1 m sorter at 0.5 m/s)."""

from robotnode.flow.controls import SteerOnSensor

LOGIC = [SteerOnSensor("sorter", "eye_2", angle=-30.0, every=2, delay=0.3, hold=2.5)]


def step(io):
    for block in LOGIC:
        block.step(io)
