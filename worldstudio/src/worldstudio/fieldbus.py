"""The Fieldbus tab: the project's line on a PLC's fieldbus (robotnode/fieldbus): the config's channels (a TCP port each)
with every field of their input and output images (offset, bit, type, IEC address), the config checked against the
line (report.analyse: a signal the line does not have, a value narrowed, an output two channels write), the inner
controller's log (the gateway there, a PLC's outputs arriving, the round trip), and the PLC's side generated.

    fieldbus_generate {channel, generator: ax | ax_tests, namespace?}   -> {name, text}: SIMATIC AX structured text
    fieldbus_report                                                     -> {html}: the I/O map
    fieldbus_write_config {name}                                        a config of the whole line, beside the project
"""

from __future__ import annotations

from pathlib import Path


class Fieldbus:
    def __init__(self, app):
        self.app = app

    def _project(self):
        from robotnode.fieldbus import LineProject

        if not self.app.project.path:
            raise RuntimeError("the fieldbus needs a project file (robotnode/project.py)")
        return LineProject(self.app.project.path)

    def _config(self) -> Path | None:
        fb = (self.app.project.line or {}).get("fieldbus")
        fb = fb if isinstance(fb, dict) else {}
        if not fb.get("config") or not self.app.project.path:
            return None
        p = Path(fb["config"]).expanduser()
        return p if p.is_absolute() else Path(self.app.project.path).parent / p

    def _specs(self):
        from robotnode.fieldbus import tcp

        cfg = self._config()
        return (cfg, tcp.channels(cfg)) if cfg is not None and cfg.exists() else (cfg, [])

    def state(self) -> dict:
        from robotnode.fieldbus.report import address

        line = self.app.project.line or {}
        out = {"line": bool(line), "config": None, "channels": [], "issues": [], "plcs": {}, "error": None,
               "whole": None}
        fb = line.get("fieldbus") if line else None
        if not line:
            return out
        out["plcs"] = dict((fb or {}).get("plc") or {}) if isinstance(fb, dict) else {}
        try:
            cfg, specs = self._specs()
            out["config"] = None if cfg is None else str(cfg)
            for s in specs:
                ch = {"name": s.name, "port": s.port, "node": s.node, "endian": s.endian, "host": s.host,
                      "watchdog": s.watchdog, "program": out["plcs"].get(s.name)}
                for side in ("inputs", "outputs"):
                    lay = getattr(s, side)
                    ch[side] = None if lay is None else {
                        "size": lay.size, "fingerprint": f"{lay.fingerprint:08X}",
                        "fields": [{"path": f.path, "type": f.type, "byte": f.byte, "bit": f.bit,
                                    "address": address(side, f)} for f in lay.fields]}
                out["channels"].append(ch)
            if specs:
                from robotnode.fieldbus.report import analyse

                out["issues"] = [list(i) for i in analyse(self._project(), specs)["issues"]]
            from robotnode.fieldbus.devices import channel_of_project

            whole = channel_of_project(self._project())
            out["whole"] = {"devices": len(whole.devices), "inputs": whole.inputs.size, "outputs": whole.outputs.size}
        except Exception as e:  # noqa: BLE001  (a config that does not read: said in the tab)
            out["error"] = str(e)
        return out

    def action(self, name: str, data: dict) -> dict:
        if name == "generate":
            from robotnode.fieldbus.codegen import GENERATORS

            cfg, specs = self._specs()
            chan = next((s for s in specs if s.name == data.get("channel")), None)
            if chan is None:
                raise ValueError(f"no channel {data.get('channel')} in the config")
            g = GENERATORS.get(str(data.get("generator", "ax")))
            if g is None:
                raise ValueError(f"a generator: {', '.join(GENERATORS)}")
            opts = {k: data.get(k) or v[1] for k, v in g.options.items()}
            return {"name": f"{chan.name}{g.suffix}", "text": g.generate(chan, cfg.name, opts)}
        if name == "report":
            from robotnode.fieldbus.report import analyse, render

            cfg, specs = self._specs()
            if not specs:
                raise ValueError("no fieldbus config (line: fieldbus: config:)")
            return {"html": render(analyse(self._project(), specs), f"I/O map · {self.app.project.name}", str(cfg))}
        if name == "write_config":
            from robotnode.fieldbus.devices import channel_of_project, config_text

            fname = Path(str(data.get("name") or "fieldbus_all.yaml")).name
            out = Path(self.app.project.path).parent / fname
            if out.exists():
                raise ValueError(f"{out.name} exists: another name")
            out.write_text(config_text(channel_of_project(self._project()), int(data.get("port") or 5101)))
            self.app.message = f"wrote {out.name}: name it in the project's line: fieldbus: config:, cut it down"
            return {"file": str(out)}
        raise ValueError(f"no fieldbus action {name}")
