"""The message types. Every program (the studio, dryrun, simulator and hardware nodes) imports these definitions; a
change to a type's fields bumps its version, and a reader refuses a version it does not know.

Units: SI (s, rad or m, rad/s or m/s, N m or N); t is the writer's clock for what the frame describes (a simulator's
time, or a robot's), not the wall clock of the header. NaN: not measured, or not commanded.
"""

from __future__ import annotations

from linkmsg.message import Field, MessageType

JointState = MessageType(
    "JointState", 1, 1,
    (Field("t"), Field("q", per_name=True), Field("dq", per_name=True), Field("tau", per_name=True)),
    doc="A robot's joints as they are: angle, speed, torque per joint (names: the joints).",
    meta=("units",))

JointCommand = MessageType(
    "JointCommand", 2, 1,
    (Field("t"), Field("q", per_name=True), Field("dq", per_name=True), Field("tau_ff", per_name=True),
     Field("kp", per_name=True), Field("kd", per_name=True)),
    doc="What a robot's joints are told: target angle and speed, feed-forward torque, gains per joint "
        "(names: the joints). tau = kp (q - q_measured) + kd (dq - dq_measured) + tau_ff.",
    meta=("units",))

RunStatus = MessageType(
    "RunStatus", 3, 1,
    (Field("t"), Field("command", "u4"), Field("phase", "u4"), Field("state", "u4")),
    doc="A run's progress (dryrun's): which command (an index into names: the commands), its phase (into "
        "meta.phases) and state (into meta.states); meta.where (on mujoco, on isaac, on the robot) and "
        "meta.message (the safety monitor's first trip) change rarely, so they are in the layout.",
    meta=("phases", "states", "where", "message"))

Signals = MessageType(
    "Signals", 4, 1,
    (Field("t"), Field("values", per_name=True)),
    doc="Named numbers (a line's sensors and outputs, booleans as 0 or 1; names: the tags).",
    meta=("units",))

PoseTarget = MessageType(
    "PoseTarget", 5, 1,
    (Field("t"), Field("values", per_name=True)),
    doc="Where a frame of the robot should go (teleoperation): position and orientation in the robot's base frame "
        "(names: x, y, z in m, qw, qx, qy, qz a unit quaternion). meta.frame names the robot's frame (the end-effector) "
        "and meta.orientation says whether the orientation counts (\"position\": only the position); both change "
        "rarely, so they are in the layout.",
    meta=("frame", "orientation", "units"))

JointTarget = MessageType(
    "JointTarget", 6, 1,
    (Field("t"), Field("q", per_name=True)),
    doc="Where a robot's joints should go (teleoperation, jogging a joint): an angle per joint (names: the joints); "
        "the controller gets there in joint space under its limits.",
    meta=("units",))

TrajectoryPoint = MessageType(
    "TrajectoryPoint", 7, 1,
    (Field("t"), Field("index", "u4"), Field("count", "u4"), Field("task", "u4"), Field("q", per_name=True),
     Field("dq", per_name=True), Field("tau_ff", per_name=True)),
    doc="One waypoint of a replay task (names: the joints): t s from the replay's start, the joints' angle, speed "
        "(NaN: from the angles) and feed-forward torque (NaN: none); index of count. The task's header is the layout's "
        "meta: task (its id), initial (the joints to start from), settle {tol_q, tol_dq, hold, timeout}, feedforward "
        "(RNEA of the motion), kp, kd. Its topic keeps 1024 messages (TASK_CAPACITY): both ends must use it.",
    meta=("task", "initial", "settle", "feedforward", "kp", "kd", "units"))

RecordSample = MessageType(
    "RecordSample", 8, 1,
    (Field("t"), Field("tr"), Field("task", "u4"), Field("phase", "u4"), Field("q", per_name=True),
     Field("dq", per_name=True), Field("tau", per_name=True), Field("q_cmd", per_name=True),
     Field("dq_cmd", per_name=True), Field("tau_ff", per_name=True)),
    doc="What a replay task collects, a control step each (names: the joints): the robot's time t, tr s from the "
        "replay's start (NaN before it), the phase (into meta.phases), the measured angle, speed and torque (NaN: no "
        "torque sensor), and the command sent (angle, speed, feed-forward torque).",
    meta=("phases", "task", "units"))

TASK_CAPACITY = 1024  # messages a task topic keeps: a task's waypoints go at once

POSE_NAMES = ("x", "y", "z", "qw", "qx", "qy", "qz")

TYPES = (JointState, JointCommand, RunStatus, Signals, PoseTarget, JointTarget, TrajectoryPoint, RecordSample)
BY_NAME = {t.name: t for t in TYPES}

# RunStatus's states and dryrun's phases, as the layout's meta lists them by default
STATES = ("idle", "running", "done", "error")
PHASES = ("approach", "hold", "settle", "ready", "record", "finish", "aborted", "stop", "release")


def get(name: str) -> MessageType:
    try:
        return BY_NAME[name]
    except KeyError:
        raise KeyError(f"no message type '{name}' ({', '.join(BY_NAME)})") from None
