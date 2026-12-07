"""A driver for `hardware: {driver: python, module: hardware/driver_template.py, cls: MyRobot, args: {...}}`: the
five methods the run loop calls through Paced (dryrun/src/dryrun/backends/base.py), around your robot's SDK. Arrays are in the robot's joint order (the
`joints` connect() returns), in rad, rad/s and N m. The dry-run's loop calls read() then command() once per tick and
keeps the rate itself; keep both short (no sleeping).

Your robot must damp on its own when commands stop (its watchdog): the studio cannot help if it crashes.
"""

import time

import numpy as np


class MyRobot:
    def __init__(self, host: str = "192.168.0.10", joints=None):
        self.host = host
        self.joints = joints or []
        self.sdk = None

    def connect(self) -> dict:
        # self.sdk = my_sdk.connect(self.host); self.sdk.enter_low_level_mode()
        return {"joints": self.joints, "rate": 400.0}

    def read(self) -> dict:
        # s = self.sdk.joint_states()
        n = len(self.joints)
        return {"t": time.monotonic(),            # the robot's clock if it has one (the watchdog checks it moves)
                "q": np.zeros(n), "dq": np.zeros(n), "tau": np.zeros(n),
                "extra": {"current": np.zeros(n), "temperature": np.zeros(n)}}   # anything per joint, recorded

    def command(self, q, dq, kp, kd, tau) -> None:
        # self.sdk.send_joint_command(position=q, velocity=dq, kp=kp, kd=kd, torque=tau)
        # kp and kd are None when hardware.send_gains is false (the robot keeps its own)
        pass

    def damp(self, kd) -> None:
        # self.sdk.send_joint_command(position=..., velocity=0, kp=0, kd=kd, torque=0)
        pass

    def close(self) -> None:
        # self.sdk.leave_low_level_mode()
        pass
