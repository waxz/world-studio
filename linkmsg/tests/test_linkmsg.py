"""linkmsg: the wire format (layouts and frames), the four types, and topics on fastmq (when installed)."""

import json
import os
import struct

import numpy as np
import pytest

from linkmsg import Decoder, Encoder, JointCommand, JointState, Reader, RunStatus, Signals, Writer, get
from linkmsg.message import HEADER, Layout
from linkmsg.types import PHASES, STATES, TYPES

JOINTS = ["LF_HAA", "LF_HFE", "LF_KFE"]


def test_round_trip_every_type():
    rng = np.random.default_rng(0)
    for mtype in TYPES:
        names = JOINTS if mtype is not RunStatus else ["real_commands", "pace_real_curve"]
        enc, dec = Encoder(mtype, names), Decoder(TYPES)
        assert dec.decode(enc.layout_message()) is None
        vals = {}
        for f in mtype.fields:
            if f.per_name:
                vals[f.name] = rng.normal(size=len(names))
            elif f.dtype == "u4":
                vals[f.name] = 1
            else:
                vals[f.name] = 1.25
        fr = dec.decode(enc.frame(**vals))
        assert fr.type is mtype and fr.names == names and fr.seq == 1
        for k, v in vals.items():
            assert np.array_equal(fr[k], v), (mtype.name, k)


def test_record_is_packed_and_described():
    """A frame is the 24-byte header and the packed record; the layout gives each field's offset (another language
    reads the record from it)."""
    enc = Encoder(JointState, JOINTS)
    data = enc.frame(t=2.0, q=[1, 2, 3], dq=[4, 5, 6], tau=[7, 8, 9])
    assert len(data) == HEADER.size + 8 * (1 + 3 * 3)
    lay = json.loads(enc.layout_message()[HEADER.size:])
    off = {f["name"]: f["offset"] for f in lay["fields"]}
    assert off == {"t": 0, "q": 8, "dq": 32, "tau": 56} and lay["record_size"] == 80
    rec = data[HEADER.size:]
    assert struct.unpack_from("<3d", rec, off["dq"]) == (4.0, 5.0, 6.0)
    magic, type_id, version, layout_id, seq, wall = HEADER.unpack_from(data)
    assert (magic, type_id, version, layout_id) == (b"LMSG", 1, 1, lay["id"])


def test_missing_fields_and_mistakes():
    enc, dec = Encoder(JointCommand, JOINTS), Decoder([JointCommand])
    dec.decode(enc.layout_message())
    f = dec.decode(enc.frame(t=0.5, q=[0.1, 0.2, 0.3]))
    assert np.isnan(f["tau_ff"]).all() and np.isnan(f["kp"]).all() and f.t == 0.5  # not commanded: NaN
    assert f.by_name("q") == {"LF_HAA": 0.1, "LF_HFE": 0.2, "LF_KFE": 0.3}
    with pytest.raises(ValueError, match="2 values, 3 names"):
        enc.frame(q=[1, 2])
    with pytest.raises(KeyError, match="no field speed"):
        enc.frame(speed=[1, 2, 3])
    with pytest.raises(ValueError, match="a name twice"):
        Encoder(JointState, ["a", "a"])
    with pytest.raises(ValueError, match="not one of"):
        Decoder([JointState]).decode(enc.frame())  # a JointCommand to a JointState reader
    with pytest.raises(ValueError, match="shorter than the header"):
        dec.decode(b"LMSG")


def test_a_late_reader_waits_for_the_layout():
    enc = Encoder(JointState, JOINTS)
    first = enc.layout_message()
    dec = Decoder([JointState])
    assert dec.decode(enc.frame(t=0.0)) is None and dec.skipped == 1  # joined after the layout went
    dec.decode(first)
    assert dec.decode(enc.frame(t=0.1)).t == 0.1


def test_a_changed_layout():
    """New names (or meta) make a new layout with its own id; frames of both decode while both are kept; the same
    content gives the same id (a restarted writer)."""
    enc, dec = Encoder(RunStatus, ["a", "b"], {"phases": list(PHASES), "states": list(STATES)}), Decoder([RunStatus])
    dec.decode(enc.layout_message())
    old = enc.frame(command=1, phase=4, state=1)
    assert not enc.set_layout(meta=enc.layout.meta)  # unchanged
    assert enc.set_layout(meta={**enc.layout.meta, "message": "would stop: LF_HAA at its limit"})
    dec.decode(enc.layout_message())
    new = dec.decode(enc.frame(command=1, phase=4, state=1))
    assert new.meta["message"].startswith("would stop") and dec.decode(old).meta.get("message") is None
    assert new.names == ["a", "b"] and PHASES[new.phase] == "record" and STATES[new.state] == "running"
    assert Encoder(RunStatus, ["a", "b"], dict(new.meta)).layout.id == new.layout.id


def test_a_bad_layout_is_refused():
    enc = Encoder(JointState, JOINTS)
    data = bytearray(enc.layout_message())
    doc = json.loads(data[HEADER.size:])
    doc["names"] = ["x", "y", "z"]  # content changed, id kept
    bad = bytes(data[:HEADER.size]) + json.dumps(doc).encode()
    with pytest.raises(ValueError, match="does not match"):
        Decoder([JointState]).decode(bad)
    doc = json.loads(data[HEADER.size:])
    doc["version"] = 2
    with pytest.raises(ValueError, match="version 2"):
        Layout.from_doc(doc, {1: JointState})
    assert get("Signals") is Signals
    with pytest.raises(KeyError, match="no message type"):
        get("Pose")


class FakePub:
    def __init__(self, full=False):
        self.msgs, self.full = [], full

    def publish(self, data, timeout=0):
        if self.full:
            return False
        self.msgs.append(bytes(data))
        return True


def test_writer_sends_the_layout_when_due(monkeypatch):
    import linkmsg.topic as topic

    clock = [100.0]
    monkeypatch.setattr(topic.time, "monotonic", lambda: clock[0])
    pub = FakePub()
    w = Writer("arm_state", JointState, JOINTS, pub=pub, ns="t")
    assert w.topic == "t_arm_state"
    w.write(t=0.0)
    w.write(t=0.1)
    clock[0] += 1.0
    w.write(t=0.2)
    w.set_layout(names=JOINTS + ["LF_FOOT"])
    w.write(t=0.3, q=np.zeros(4))
    kinds = [m[:4] for m in pub.msgs]
    assert kinds == [b"LMSL", b"LMSG", b"LMSG", b"LMSL", b"LMSG", b"LMSL", b"LMSG"]
    with pytest.raises(ValueError, match="max_size"):
        Writer("x", JointState, [f"j{k}" for k in range(1000)], pub=pub, max_size=4096).write()
    full = Writer("x", JointState, JOINTS, pub=FakePub(full=True))
    assert not full.write() and full.dropped == 2 and full._layout_at is None  # the layout goes again next time


try:
    import fastmq
except ImportError:  # the core needs numpy only; the topics need fastmq
    fastmq = None


def test_on_fastmq():
    """Real shared memory: a reader made before the writer attaches when it comes, gets the layout and the frames;
    latest() keeps the newest; a restarted writer is followed."""
    if fastmq is None:
        pytest.skip("fastmq is not installed")
    ns = f"lmtest{os.getpid()}"
    r = Reader("anymal_state", [JointState], ns=ns)
    assert not r.connected and r.latest() is None
    w = Writer("anymal_state", JointState, JOINTS, ns=ns)
    try:
        for k in range(5):
            w.write(t=k * 0.0025, q=np.full(3, k))
        frames = r.read(timeout=1.0)
        assert r.connected and [f.t for f in frames] == [k * 0.0025 for k in range(5)]
        assert frames[-1].by_name("q") == dict.fromkeys(JOINTS, 4.0)
        for k in range(5, 8):
            w.write(t=k * 0.0025, q=np.full(3, k))
        assert r.latest(timeout=1.0)["q"][0] == 7
        w.close()
        del w
        w = Writer("anymal_state", JointState, JOINTS, ns=ns)  # restarted
        w.write(t=9.0)
        assert r.latest(timeout=1.0).t == 9.0
    finally:
        fastmq.unlink(r.topic)


def test_many_readers_on_fastmq():
    """A broadcast topic: every reader gets every frame (a fastmq before broadcast mode: skipped)."""
    if fastmq is None or "broadcast" not in (fastmq.Publisher.__init__.__doc__ or ""):
        pytest.skip("fastmq without broadcast mode")
    ns = f"lmtest{os.getpid()}"
    w = Writer("many", JointState, JOINTS, ns=ns, capacity=16)
    try:
        readers = [Reader("many", [JointState], ns=ns, capacity=16) for _ in range(3)]
        assert w.broadcast
        for k in range(10):
            w.write(t=float(k), q=np.full(3, k))
        for r in readers:
            assert [f.t for f in r.read(timeout=1.0)] == [float(k) for k in range(10)] and r.missed == 0
        for k in range(10, 50):  # the slow one reads nothing: it misses what the ring could not hold
            w.write(t=float(k), q=np.full(3, k))
            assert readers[0].latest(timeout=1.0).t == float(k)
        assert readers[0].missed == 0 and readers[1].latest().t == 49.0 and readers[1].missed > 0
        q = Writer("queue", JointState, JOINTS, ns=ns, broadcast=False)
        assert not q.broadcast
        fastmq.unlink(q.topic)
    finally:
        fastmq.unlink(w.topic)
