# linkmsg

The messages between robot_studio, dryrun, simulator and hardware nodes, and programs: binary, defined once in
Python, on fastmq shared memory (one machine). Step 1 of [docs/architecture.md](../docs/architecture.md). The core
needs numpy only; the topics need fastmq.

```bash
pip install -e ./linkmsg            # the messages
pip install -e './linkmsg[fastmq]'  # and the topics
```

```python
from linkmsg import JointState, Reader, Writer

w = Writer("anymal_state", JointState, names=joints)   # topic studio_anymal_state (STUDIO_LINK_NS)
w.write(t=t, q=q, dq=dq, tau=tau)                       # numpy arrays, one value per joint

r = Reader("anymal_state", JointState)
f = r.latest()                                          # the newest frame or None
f.t, f["q"], f.by_name("q"), f.names, r.connected
```

## The types (`types.py`)

| type | fields | names | meta |
|---|---|---|---|
| `JointState` | t; q, dq, tau per joint | joints | units |
| `JointCommand` | t; q, dq, tau_ff, kp, kd per joint | joints | units |
| `RunStatus` | t; command, phase, state (u32 indices) | commands | phases, states, where, message |
| `Signals` | t; values per tag | tags | units |
| `PoseTarget` | t; values per name: x, y, z, qw, qx, qy, qz | the seven | frame (the end-effector), orientation (`pose` or `position`), units |
| `JointTarget` | t; q per joint | joints | units |
| `TrajectoryPoint` | t; index, count, task (u32); q, dq, tau_ff per joint | joints | task, initial, settle, feedforward, kp, kd, units |
| `RecordSample` | t, tr; task, phase (u32); q, dq, tau, q_cmd, dq_cmd, tau_ff per joint | joints | phases, task, units |
| `TaskRequest` | t; task, action (u32: 1 start, 2 stop) | none | kind, params |
| `TaskStatus` | t; running (u32) | none | node, tasks (the node's task table) |
| `NodeState` | t | none | node, state (JSON: robotnode line's units, counts, logs, shapes) |
| `RecordSignals` | t; task (u32); values per name | target.x .. target.qz, goal.<joint>, <sensor>.<channel> | task, units |

SI units; NaN where not measured or not commanded. A change to a type's fields bumps its version; a reader refuses a
version it does not know.

## The wire format (`message.py`)

- **Header**, 24 bytes, little-endian (`<4sHHIId`): magic `LMSG` (a frame) or `LMSL` (a layout), u16 type, u16
  version, u32 layout id, u32 sequence, f64 wall time of writing.
- **Layout**: the header, then JSON: the type, the names, each field's dtype, shape and offset in the record, the
  record's size, and the meta. Its id is a CRC-32 of its content: the same names give the same id after a restart.
- **Frame**: the header, then one packed record (numpy structured dtype, no padding). A reader in another language
  reads the fields at the layout's offsets.

The writer sends the layout before its first frame, when it changes (`set_layout`), and once a second, so a reader that
joins late waits at most a second. A frame whose layout the reader does not have yet is skipped (counted in
`skipped`). A reader keeps the last 16 layouts.

## Topics (`topic.py`)

`{ns}_{name}`, ns from `STUDIO_LINK_NS` (default `studio`; `ns=""` for the name as it is). One writer per topic;
both ends use the same sizes (`max_size` 16384 bytes, `capacity` 64 messages). The writer never waits: a full topic
drops the frame (counted in `dropped`). The reader attaches when the writer comes and follows a restarted writer.

## Measured (this PC)

ANYmal's 12 joints, `JointState`:

| | binary | JSON (today's robot_link) |
|---|---|---|
| bytes | 320 | 1059 |
| encode | 2.7 us | 20.6 us |
| decode | 1.7 us | 13.8 us |

At 250 Hz across two processes on fastmq: 2 500 of 2 500 frames received, latency median 99 us, p99 154 us.

## Tests

```bash
python -m pytest -q linkmsg/tests
```

## Many readers a topic

A Writer makes a broadcast topic (fastmq's broadcast mode, fastmq from the `multi-consumer` branch on): any number of
Readers, in any processes, each get every frame with their own cursor, from the next frame on (the layout follows
within `layout_every`). The writer never waits; a reader that falls a whole ring (`capacity` frames) behind skips to
the oldest frame still there and counts the rest in `Reader.missed`. `Writer.broadcast` says what the topic is.

With an older fastmq (no broadcast mode) a topic is a queue with one reader: a second reader takes some of the frames
(two processes on one topic split 200 frames 130 / 77), so the first misses them. There, give every reader its own
topic: the writer writes the frame to each (robotnode's `link.state_copies`). `Writer(..., broadcast=False)` asks for
a queue: one reader, and `write()` returns False while it is full.
