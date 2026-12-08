"""The line's fieldbus (copied from robot_studio's studio/fieldbus): the line's equipment as raw I/O images to and from a
PLC over TCP, and the PLC's side generated.

  inner.py      in robotnode line (or cell): every scan the line's feedback as an input image to the gateway, the
                PLC's output image applied as commands (line: fieldbus: in the project)
  gateway.py    fastmq <-> TCP: a port per channel of a config file, each with its own input and output images
  tcp.py        the wire: framed TCP, the images' layouts (bits packed, values by type), the config's channels
  devices.py    each kind of equipment's fields: feedback (to the PLC) and commands (from it)
  plc_mock.py   a PLC as a TCP client of a channel, running a Python program on the images
  st_export.py  a channel as SIMATIC AX structured text (IEC 61131-3): the images' STRUCTs, (de)serialisers, the
                contract; AxUnit golden vectors; codegen.py: the generators
  report.py     a config checked against the project and drawn: an HTML I/O map (offsets, %I / %Q addresses)
"""

from __future__ import annotations


class _Element:
    def __init__(self, eid: str, kind: str, params: dict):
        self.id, self.type, self.kind, self._p = eid, "generator", kind, params

    def resolved(self) -> dict:
        return dict(self._p)


class LineProject:
    """A robotnode project as the fieldbus reads one (the main studio's project: elements with id, kind, resolved()):
    the world's library assets."""

    def __init__(self, path):
        from pathlib import Path

        from robotnode.assets.library import CATALOG, params_of
        from robotnode.project import load_project

        self.project = load_project(path)
        self.path = Path(self.project.path)
        self.name = self.project.name
        self.elements = []
        for a in self.project.world.assets:
            if a.asset in CATALOG:
                kind, p = params_of(a.asset, a.params)
                self.elements.append(_Element(a.name, kind, p))

    def fieldbus(self) -> dict:
        return dict((self.project.line or {}).get("fieldbus") or {})


def load(path) -> LineProject:
    return LineProject(path)
