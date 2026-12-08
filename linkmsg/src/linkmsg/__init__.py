"""linkmsg: the messages between robot_studio, dryrun, simulators, hardware and programs (docs/architecture.md).

Binary, one set of definitions: a type's fields (types.py) give a packed numpy record; the names (joints, tags,
commands) travel once, in a layout; frames are the record behind a 24-byte header (message.py). On fastmq shared
memory (topic.py; fastmq is the extra `linkmsg[fastmq]`): the core needs numpy only.
"""

from linkmsg.message import Decoder, Encoder, Field, Frame, Layout, MessageType
from linkmsg.topic import Reader, Writer, topic_name
from linkmsg.types import POSE_NAMES, TYPES, JointCommand, JointState, JointTarget, PoseTarget, RunStatus, Signals, get

__all__ = ["Decoder", "Encoder", "Field", "Frame", "Layout", "MessageType", "Reader", "Writer", "topic_name", "TYPES",
           "JointCommand", "JointState", "JointTarget", "PoseTarget", "POSE_NAMES", "RunStatus", "Signals", "get"]
__version__ = "0.1.0"
