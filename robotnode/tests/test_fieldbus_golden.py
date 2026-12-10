"""The fieldbus wire protocol against golden frames (tests/golden/fieldbus_frames.json): the same file generates the PLC
side's AX ST test (axdev-fieldbus), so a change to the framing on either side fails a test on the other."""

import json
from pathlib import Path

import pytest

GOLDEN = json.loads((Path(__file__).parent / "golden" / "fieldbus_frames.json").read_text())


@pytest.mark.parametrize("case", GOLDEN["pack"], ids=lambda c: c["name"])
def test_pack_matches_the_golden_frame(case):
    from robotnode.fieldbus import tcp
    assert tcp.pack(bytes.fromhex(case["payload"]), case["type"], case["node"]).hex() == case["frame"]


@pytest.mark.parametrize("case", GOLDEN["parse"], ids=lambda c: c["name"])
def test_parser_yields_the_golden_frames(case):
    from robotnode.fieldbus import tcp
    parser, got = tcp.StreamParser(), []
    for chunk in case["chunks"]:
        got += [{"node": f.node, "type": f.type, "payload": f.payload.hex()} for f in parser.feed(bytes.fromhex(chunk))]
    assert got == case["frames"]


def test_magic_and_header_sizes():
    from robotnode.fieldbus import tcp
    assert tcp.MAGIC.hex() == GOLDEN["magic"] and tcp.HEADER == 10 and tcp.TRAILER == 4


def test_frame_types():
    from robotnode.fieldbus import tcp
    assert {n: getattr(tcp, n) for n in GOLDEN["types"]} == GOLDEN["types"]
