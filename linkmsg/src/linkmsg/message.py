"""The wire format: a layout (the names, once) and frames (fixed binary records), each behind a 24-byte header.

    header   struct "<4sHHIId", 24 bytes, little-endian:
             magic      b"LMSG" (a frame) or b"LMSL" (a layout)
             u16 type   the message type's id (types.py)
             u16 version
             u32 layout the layout's id (a frame: the layout it needs)
             u32 seq    the writer's count of messages, from 0
             f64 wall   the writer's wall clock when it wrote it (time.time(), s)
    layout   the header, then UTF-8 JSON:
             {"format": "linkmsg-layout", "type": name, "type_id", "version", "id",
              "names": [...],                     what the per-name fields are indexed by (joints, tags, commands)
              "fields": [{"name", "dtype", "shape", "offset"}, ...],  the frame's record, for a reader in another
                                                  language (offsets from the end of the header)
              "record_size": bytes,
              "meta": {...}}                      anything else the type keeps there (units, phases, a trip's text)
    frame    the header, then one packed record (numpy's dtype, no padding): every field of the type, in order;
             a per-name field has one value per name

The layout's id is a CRC-32 of its content, so the same names and meta give the same id after a restart, and a reader
keeps the layouts it has seen. A frame whose layout the reader does not have yet is skipped (counted) until the
layout comes: the writer sends it before its first frame, when it changes, and once a second.
"""

from __future__ import annotations

import json
import struct
import time
import zlib
from dataclasses import dataclass, field

import numpy as np

HEADER = struct.Struct("<4sHHIId")
FRAME, LAYOUT = b"LMSG", b"LMSL"
FORMAT = "linkmsg-layout"


@dataclass(frozen=True)
class Field:
    """A field of a message type: one value, or one per name (per_name), of a numpy dtype ("f8", "u4", "i4")."""

    name: str
    dtype: str = "f8"
    per_name: bool = False


@dataclass(frozen=True)
class MessageType:
    """A message type: its id, version and fields; what its layout's meta may carry (doc only)."""

    name: str
    type_id: int
    version: int
    fields: tuple[Field, ...]
    doc: str = ""
    meta: tuple[str, ...] = field(default_factory=tuple)

    def dtype(self, n: int) -> np.dtype:
        """The packed record for n names (little-endian)."""
        return np.dtype([(f.name, "<" + f.dtype, (n,)) if f.per_name else (f.name, "<" + f.dtype) for f in self.fields])

    def field(self, name: str) -> Field:
        for f in self.fields:
            if f.name == name:
                return f
        raise KeyError(f"{self.name} has no field '{name}' ({', '.join(f.name for f in self.fields)})")


def _fill(dt: np.dtype) -> object:
    return np.nan if dt.kind == "f" else 0


class Layout:
    """A message type with its names and meta: the record's dtype, and the layout message's bytes."""

    def __init__(self, mtype: MessageType, names: list[str] | tuple[str, ...] = (), meta: dict | None = None):
        self.type, self.names, self.meta = mtype, [str(n) for n in names], dict(meta or {})
        if len(set(self.names)) != len(self.names):
            raise ValueError(f"{mtype.name}: a name twice in {self.names}")
        self.dtype = mtype.dtype(len(self.names))
        doc = {"format": FORMAT, "type": mtype.name, "type_id": mtype.type_id, "version": mtype.version,
               "names": self.names,
               "fields": [{"name": f.name, "dtype": f.dtype, "shape": [len(self.names)] if f.per_name else [],
                           "offset": self.dtype.fields[f.name][1]} for f in mtype.fields],
               "record_size": self.dtype.itemsize, "meta": self.meta}
        body = json.dumps(doc, sort_keys=True, separators=(",", ":"))
        self.id = zlib.crc32(body.encode())
        doc["id"] = self.id
        self.doc = doc
        self._body = body

    @property
    def json(self) -> bytes:
        """The layout message's text: the document with its id, the keys sorted. The id goes in after "format" (the text without it
        is there already; a state's scene is long, and a reader never asks for this)."""
        at = f'"format":{json.dumps(FORMAT)},'
        head, _, tail = self._body.partition(at)
        return f'{head}{at}"id":{self.id},{tail}'.encode()

    @classmethod
    def from_doc(cls, doc: dict, types: dict[int, MessageType]) -> "Layout":
        mtype = types.get(int(doc["type_id"]))
        if mtype is None:
            raise ValueError(f"unknown message type {doc.get('type')} ({doc.get('type_id')})")
        if int(doc["version"]) != mtype.version:
            raise ValueError(f"{mtype.name}: version {doc['version']}, this reader knows {mtype.version}")
        lay = cls(mtype, doc["names"], doc.get("meta"))
        if lay.id != int(doc["id"]):
            raise ValueError(f"{mtype.name}: layout id {doc['id']} does not match its content ({lay.id})")
        return lay


class Encoder:
    """Writes one message type: layouts and frames as bytes.

        enc = Encoder(JointState, names=["a", "b"])
        enc.layout_message()                 # send first, and when it changes
        enc.frame(t=0.1, q=[0.3, 0.4])       # fields left out: NaN (floats), 0 (integers)"""

    def __init__(self, mtype: MessageType, names=(), meta: dict | None = None):
        self.type = mtype
        self.seq = 0
        self.set_layout(names, meta)

    def set_layout(self, names=None, meta: dict | None = None) -> bool:
        """New names or meta (None: as they were). True if the layout changed."""
        old = getattr(self, "layout", None)
        names = old.names if names is None and old is not None else (names or ())
        meta = old.meta if meta is None and old is not None else meta
        lay = Layout(self.type, names, meta)
        if old is not None and lay.id == old.id:
            return False
        self.layout = lay
        self._rec = np.zeros(1, lay.dtype)
        self._parts = [(f.name, f.per_name, self._rec[f.name][0] if f.per_name else self._rec[f.name],
                        _fill(lay.dtype[f.name].base)) for f in self.type.fields]   # views of the record
        return True

    def _header(self, magic: bytes) -> bytes:
        h = HEADER.pack(magic, self.type.type_id, self.type.version, self.layout.id, self.seq & 0xFFFFFFFF, time.time())
        self.seq += 1
        return h

    def layout_message(self) -> bytes:
        return self._header(LAYOUT) + self.layout.json

    def frame(self, **values) -> bytes:
        rec, n = self._rec, len(self.layout.names)
        for name, per_name, view, fill in self._parts:
            v = values.pop(name, None)
            if v is None:
                view[...] = fill
            elif per_name:
                a = np.asarray(v, dtype=view.dtype)
                if a.shape != (n,):
                    raise ValueError(f"{self.type.name}.{name}: {a.shape[0] if a.ndim == 1 else a.shape} values, "
                                     f"{n} names")
                view[...] = a
            else:
                view[...] = v
        if values:
            raise KeyError(f"{self.type.name} has no field {', '.join(values)}")
        return self._header(FRAME) + rec.tobytes()


class Frame:
    """A decoded frame: its fields as numpy values (views of the received bytes), its layout, header."""

    __slots__ = ("layout", "seq", "wall", "_rec")

    def __init__(self, layout: Layout, seq: int, wall: float, rec: np.ndarray):
        self.layout, self.seq, self.wall, self._rec = layout, seq, wall, rec

    @property
    def type(self) -> MessageType:
        return self.layout.type

    @property
    def names(self) -> list[str]:
        return self.layout.names

    @property
    def meta(self) -> dict:
        return self.layout.meta

    def __getitem__(self, name: str):
        v = self._rec[name]
        return v if v.ndim else v.item()

    def __getattr__(self, name: str):
        try:
            return self[name]
        except (KeyError, ValueError):
            raise AttributeError(name) from None

    def by_name(self, name: str) -> dict:
        """A per-name field as {name: value}."""
        return dict(zip(self.names, self._rec[name].tolist()))

    def __repr__(self) -> str:
        return f"<{self.type.name} seq={self.seq} names={len(self.names)}>"


class Decoder:
    """Reads messages of the given types: keeps the layouts it has seen, decodes frames.

        dec = Decoder([JointState])
        for data in messages:
            f = dec.decode(data)             # a Frame, or None (a layout, or a frame whose layout it lacks)"""

    KEEP = 16  # layouts kept (a writer whose layout changes often: its last ones)

    def __init__(self, types):
        self.types = {t.type_id: t for t in types}
        self.layouts: dict[int, Layout] = {}
        self.skipped = 0  # frames whose layout had not come yet
        self.errors: list[str] = []

    def decode(self, data) -> Frame | None:
        buf = memoryview(data)
        if len(buf) < HEADER.size:
            raise ValueError(f"a message of {len(buf)} bytes, shorter than the header")
        magic, type_id, version, layout_id, seq, wall = HEADER.unpack_from(buf)
        if type_id not in self.types:
            raise ValueError(f"message type {type_id}: not one of {sorted(self.types)}")
        if magic == LAYOUT:
            try:
                lay = Layout.from_doc(json.loads(bytes(buf[HEADER.size:])), self.types)
            except (ValueError, KeyError) as e:
                self.errors.append(str(e))
                raise
            self.layouts[lay.id] = lay
            while len(self.layouts) > self.KEEP:
                self.layouts.pop(next(iter(self.layouts)))
            return None
        if magic != FRAME:
            raise ValueError(f"not a linkmsg message (magic {magic!r})")
        lay = self.layouts.get(layout_id)
        if lay is None:
            self.skipped += 1
            return None
        if version != lay.type.version:
            raise ValueError(f"{lay.type.name}: frame version {version}, layout {lay.type.version}")
        size = lay.dtype.itemsize
        if len(buf) - HEADER.size != size:
            raise ValueError(f"{lay.type.name}: a record of {len(buf) - HEADER.size} bytes, the layout's is {size}")
        rec = np.frombuffer(buf, lay.dtype, count=1, offset=HEADER.size)[0]
        return Frame(lay, seq, wall, rec)
