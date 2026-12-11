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


def test_generated_contract_frame_types_match_the_golden_file():
    """The PLC's generated FieldbusContract carries the frame types: they must be the golden file's."""
    import re
    from robotnode.fieldbus import tcp
    from robotnode.fieldbus.codegen import GENERATORS

    config = Path(__file__).resolve().parents[1] / "examples" / "two_arm_cell" / "cell_fieldbus.yaml"
    plc = {c.name: c for c in tcp.channels(config)}["plc"]
    st = GENERATORS["ax"].generate(plc, config.name, {"namespace": "", "max_payload": 4096})
    found = {m.group(1): int(m.group(2)) for m in re.finditer(r"FRAME_(\w+) : BYTE := BYTE#(\d+);", st)}
    assert found == GOLDEN["types"]
