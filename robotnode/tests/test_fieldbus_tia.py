"""The Siemens TIA Portal sources (robotnode/fieldbus/tia_export.py): the generated reads evaluated on the gateway's own
bytes, the writes on its values, the client's contract, one-way channels, names, the command line. (The files were also run in
a software PLC against the gateway; TIA Portal itself is not part of these tests.)"""

import re
import struct
from pathlib import Path

import pytest

from robotnode.fieldbus import tcp, tia_export
from robotnode.fieldbus.codegen import GENERATORS

EXAMPLES = Path(__file__).resolve().parents[2] / "examples"
FIELDS = ["BIT on", "BIT b[11]", "BYTE by", "WORD w[3]", "INT i", "DWORD dw", "DINT di", "REAL r[2]", "LWORD lw", "LREAL lr"]
UNPACK = {"UINT": "H", "INT": "h", "UDINT": "I", "DINT": "i", "REAL": "f", "ULINT": "Q", "LREAL": "d"}


def _doc(endian="LE", inputs=True, outputs=True) -> dict:
    return {"channels": {"all": {
        "port": 5301, "node": 7, "endian": endian,
        "inputs": {"d_1": {"type": "Thing", "fields": FIELDS}, "in": ["BIT region"], "clock": ["LWORD t_ns", "DWORD scan"]} if inputs else {},
        "outputs": {"d_1": {"type": "Thing", "fields": FIELDS}, "clock": ["LWORD ack_ns", "DWORD scan"]} if outputs else {}}}}


def _block(text: str, name: str) -> str:
    return re.search(rf'^FUNCTION(?:_BLOCK)? "{name}".*?^END_FUNCTION(?:_BLOCK)?$', text, re.M | re.S).group()


def _shifts(scl: str, p: str, kind: str) -> list[int]:
    """The bit shift of each byte, in the order of the bytes, as the Get function has them."""
    body = _block(scl, f"{p}_Get{kind}")
    found = re.findall(r"#part := BYTE_TO_\w+\(#buffer\.data\[#pos(?: \+ (\d+))?\]\);\n\s+#bits := (?:#bits OR )?"
                       r"(?:SHL\(IN := #part, N := (\d+)\)|#part);", body)
    assert [int(at or 0) for at, _ in found] == list(range({"Word": 2, "DWord": 4, "LWord": 8}[kind]))
    put = re.findall(r"#buffer\.data\[#pos(?: \+ \d+)?\] := \w+_TO_BYTE\((?:SHR\(IN := #value, N := (\d+)\)|#value)\);",
                     _block(scl, f"{p}_Put{kind}"))
    shifts = [int(s or 0) for _, s in found]
    assert [int(s or 0) for s in put] == shifts
    return shifts


def _plain(member: str) -> str:
    return member.replace('"', "")


def _read(scl: str, p: str, name: str, data: bytes) -> dict:
    """What <prefix>_Read<name> makes of the bytes: {member: value}."""
    out = {}
    for line in _block(scl, f"{p}_Read{name}").splitlines():
        if m := re.fullmatch(r"\s+#value\.(\S+) := \(#buffer\.data\[#start(?: \+ (\d+))?\] AND 16#(\w\w)\) <> 16#00;", line):
            out[_plain(m[1])] = bool(data[int(m[2] or 0)] & int(m[3], 16))
        elif m := re.fullmatch(r"\s+#value\.(\S+) := #buffer\.data\[#start(?: \+ (\d+))?\];", line):
            out[_plain(m[1])] = data[int(m[2] or 0)]
        elif m := re.fullmatch(rf'\s+#value\.(\S+) := (\w+)_TO_(\w+)\("{p}_Get(\w+)"\(pos := #start(?: \+ (\d+))?, buffer := #buffer\)\);', line):
            assert m[2] == m[4].upper()
            at, shifts = int(m[5] or 0), _shifts(scl, p, m[4])
            bits = sum(data[at + i] << s for i, s in enumerate(shifts))
            out[_plain(m[1])] = struct.unpack("<" + UNPACK[m[3]], bits.to_bytes(len(shifts), "little"))[0]
        else:
            assert "#value." not in line, line
    return out


@pytest.mark.parametrize("endian", ["LE", "BE"])
def test_reads_and_writes_match_the_gateways_packer(endian):
    chan = tcp.channel(_doc(endian))
    p = tia_export.default_prefix(chan)
    assert p == "Fieldbus_all"
    scl = tia_export.generate_scl(chan, "x.yaml")
    for name, layout in (("Inputs", chan.inputs), ("Outputs", chan.outputs)):
        values = tia_export._samples(layout)
        got = _read(scl, p, name, layout.pack_flat(values))
        assert len(got) == len(layout.fields) and list(got.values()) == values
    # the write puts each member where the read of the same image takes it from
    writes = {_plain(m[1]): (int(m[0] or 0), m[2]) for m in re.findall(
        rf'"{p}_Put\w+"\(pos := #start(?: \+ (\d+))?, value := \w+_TO_\w+\(#value\.(\S+)\), buffer := #buffer\);()',
        _block(scl, f"{p}_WriteOutputs"))}
    want = {f.path.split("/")[1]: f.byte for f in chan.outputs.fields if f.type not in ("BIT", "BYTE")}
    assert {k.split(".", 1)[1]: at for k, (at, _) in writes.items()} == want
    bits, byte = {}, []
    for line in _block(scl, f"{p}_WriteOutputs").splitlines():
        if m := re.search(r"IF #value\.(\S+) THEN", line):
            byte.append([_plain(m[1]), 0])
        elif m := re.search(r"OR 16#(\w\w);", line):
            byte[-1][1] = int(m[1], 16)
        elif (m := re.search(r"data\[#start(?: \+ (\d+))?\] := #bits;", line)):
            bits.update({n: (int(m[1] or 0), v) for n, v in byte})
            byte = []
    assert list(bits.values()) == [(f.byte, 1 << f.bit) for f in chan.outputs.fields if f.type == "BIT"]


def test_client_contract_and_names():
    chan = tcp.channel(_doc())
    args = (chan, "x.yaml", None, 4096)
    udt, scl, tests = tia_export.generate_udt(*args), tia_export.generate_scl(*args), tia_export.generate_tests(*args)
    fb = _block(scl, "Fieldbus_all_Client")
    const = dict(re.findall(r"^      (\w+) : \w+ := (?:16#)?(\w+);", fb, re.M))
    assert int(const["INPUTS_FINGERPRINT"], 16) == chan.inputs.fingerprint and int(const["INPUTS_SIZE"]) == chan.inputs.size
    assert int(const["OUTPUTS_FINGERPRINT"], 16) == chan.outputs.fingerprint and int(const["OUTPUTS_SIZE"]) == chan.outputs.size
    assert (int(const["NODE"], 16), int(const["port"])) == (7, 5301)
    assert [int(const[f"FRAME_{n}"], 16) for n in ("IO", "LAYOUT_CHECK", "HOLD")] == [tcp.IO, tcp.LAYOUT_CHECK, tcp.HOLD]
    assert "#outputs.clock.ack_ns := #inputs.clock.t_ns;" in fb and "#outputs.clock.scan := #inputs.clock.scan;" in fb
    # both directions of one type, a data type each; a member that is an SCL word is quoted; every type used is declared
    assert 'TYPE "Fieldbus_all_ThingIn"' in udt and 'TYPE "Fieldbus_all_ThingOut"' in udt
    assert '"in" : "Fieldbus_all_InIn";' in udt and '#value."in"."region"' in scl
    assert '"region" : Bool;' in udt and "w : Array[0..2] of UInt;" in udt
    declared = set(re.findall(r'^(?:TYPE|FUNCTION|FUNCTION_BLOCK) "(\w+)"', udt + scl + tests, re.M))
    assert set(re.findall(r'"(Fieldbus_all_\w+)"', udt + scl + tests)) - {"Fieldbus_all_Client_DB"} == declared
    seen = set()   # and declared before it is used, as TIA generates a source from the top
    for m in re.finditer(r'^(?:TYPE|FUNCTION|FUNCTION_BLOCK) "(\w+)".*?^END_\w+$', "\n".join((udt, scl, tests)), re.M | re.S):
        body = re.sub(r"//.*", "", m[0])
        assert set(re.findall(r'"(Fieldbus_all_\w+)"', body)) <= seen | {m[1]}
        seen.add(m[1])
    for text in (udt, scl, tests):
        assert text.isascii() and "Cell_Io_" in GENERATORS["tia_udt"].generate(chan, "x", {"namespace": "Cell.Io"})
    golden = {int(a) - 10: int(b, 16) for a, b in re.findall(r"#expected\.data\[(\d+)\] := 16#(\w\w);", tests.split("// outputs")[1])}
    assert bytes(golden[i] for i in range(chan.outputs.size)) == chan.outputs.pack_flat(tia_export._samples(chan.outputs))


def test_one_way_channels_and_limits():
    only_in, only_out = tcp.channel(_doc(outputs=False)), tcp.channel(_doc(inputs=False))
    a, b = tia_export.generate_scl(only_in), tia_export.generate_scl(only_out)
    assert "Outputs\"" not in a and "HOLD" not in _block(a, "Fieldbus_all_Client").split("BEGIN")[1] and "OUTPUTS_SIZE : DInt := 0;" in a
    assert "Inputs\"" not in b and "newInputs" not in b and "sendInterval" in b
    with pytest.raises(ValueError, match="no fields"):
        tia_export.generate_udt(tcp.channel(_doc(inputs=False, outputs=False)))
    with pytest.raises(ValueError, match="more than the PLC"):
        tia_export.generate_scl(only_in, max_payload=16)


def test_command_line_and_examples(tmp_path, capsys):
    cfg = EXAMPLES / "two_arm_cell" / "cell_fieldbus.yaml"
    args = [str(cfg), "--channel", "plc", "-o", str(tmp_path), "--tests"]
    assert tia_export.main([*args, "--check"]) == 1 and not list(tmp_path.iterdir())
    assert tia_export.main(args) == 0 and tia_export.main([*args, "--check"]) == 0
    assert {f.name for f in tmp_path.iterdir()} == {"plc.udt", "plc.scl", "plc_test.scl"}
    chan = tcp.channel(cfg, "plc")
    for gen in ("tia_udt", "tia_scl", "tia_tests"):   # the page's files are the command line's
        g = GENERATORS[gen]
        assert (tmp_path / f"plc{g.suffix}").read_text() == g.generate(chan, cfg.name, {"namespace": "", "max_payload": 4096})
    assert tia_export.main([str(cfg)]) == 2 and "which channel" in capsys.readouterr().err
