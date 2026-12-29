"""The line's program (robotnode/flow/controls.py: the blocks and what io has): the pusher pushes every second parcel its own
eye sees, the sorter steers every second one left to the right. Commands go by the actuators' names in the asset.yaml
files: io.command("pusher", push=True), io.command("sorter", steer=-45)."""

from robotnode.flow.controls import DivertOnSensor, SteerOnSensor

LOGIC = [DivertOnSensor("pusher", "pusher_eye", every=2, delay=0.95, hold=0.9),
         SteerOnSensor("sorter", "sorter_eye", angle=-45.0, every=2, delay=0.35, hold=1.4)]


def step(io):
    for block in LOGIC:
        block.step(io)
