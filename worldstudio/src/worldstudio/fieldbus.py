"""The Fieldbus tab: the project's line on a PLC's fieldbus (robotnode/fieldbus): the config's channels (a TCP port each)
with every field of their input and output images (offset, bit, type, IEC address), the config checked against the
line (report.analyse: a signal the line does not have, a value narrowed, an output two channels write), the inner
controller's log (the gateway there, a PLC's outputs arriving, the round trip), and the PLC's side generated.

    fieldbus_load                                    -> the editor's start: the line's devices and signals, the config
                                                        as a model (robotnode/fieldbus/editor.py), generators
    fieldbus_preview {model, file}                   -> the model checked: sizes, fingerprints, issues, the file's text
    fieldbus_save {model, file}                      the config written beside the project, line: fieldbus: to match
    fieldbus_generate {channel, generator: ax | ax_tests | tia_udt | tia_scl | tia_tests, namespace?, model?}   -> {name, text}: SIMATIC AX structured
                                                        text (of the model given, else the saved config)
    fieldbus_report {model?}                         -> {html}: the I/O map
    fieldbus_write_config {name}                                        a config of the whole line, beside the project
"""

from __future__ import annotations

from pathlib import Path


class Fieldbus:
    def __init__(self, app):
        self.app = app
        self._state: tuple | None = None   # (what it was made from, state()'s answer)

    def _project(self):
        from robotnode.fieldbus import LineProject

        if not self.app.project.path:
            raise RuntimeError("the fieldbus needs a project file (robotnode/project.py)")
        return LineProject(self.app.project.path)

    def _sources(self) -> tuple:
        """What state() is made from: the project's line: block, and the project's and the config's files (path, time, size)."""
        def stamp(p):
            try:
                st = Path(p).stat()
                return str(p), st.st_mtime_ns, st.st_size
            except OSError:
                return str(p), None, None
        return repr(self.app.project.line), *(stamp(p) for p in (self.app.project.path, self._config()) if p)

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
        """The tab's state: worked out again only when the line, the project file or the config changed (reading and checking them
        takes tens of ms, and every page asks after every change of anything)."""
        import copy

        key = self._sources()
        if self._state is None or self._state[0] != key:
            self._state = key, self._read()
        return copy.copy(self._state[1])

    def _read(self) -> dict:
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

    def _model_specs(self, data: dict):
        """(file name, specs): the model the editor sends (unsaved), else the saved config's."""
        if data.get("model") is None:
            cfg, specs = self._specs()
            return (cfg.name if cfg else "fieldbus.yaml"), specs
        from robotnode.fieldbus import editor

        model = editor.with_types(data["model"], self._project())
        return str(data.get("file") or "fieldbus.yaml"), editor.specs_of_model(model)

    def action(self, name: str, data: dict) -> dict:
        if name == "load":
            from robotnode.fieldbus import editor
            from robotnode.fieldbus.codegen import listing

            if not self.app.project.line:
                raise ValueError("the project has no line: block: the fieldbus is the line's")
            return {**editor.load(self._project()), "generators": listing()}
        if name == "preview":
            from robotnode.fieldbus import editor
            from robotnode.fieldbus.report import address, analyse

            project = self._project()
            model = editor.with_types(data["model"], project)
            try:
                specs = editor.specs_of_model(model)
            except ValueError as e:
                return {"error": str(e)}
            a = analyse(project, specs)
            chans = []
            for s in specs:
                ch = {"name": s.name, "port": s.port}
                for side in ("inputs", "outputs"):
                    lay = getattr(s, side)
                    ch[side] = {"size": lay.size, "fingerprint": f"{lay.fingerprint:08X}",
                                "fields": [{"path": f.path, "type": f.type, "byte": f.byte, "bit": f.bit,
                                            "address": address(side, f)} for f in lay.fields]}
                chans.append(ch)
            return {"error": None, "channels": chans, "issues": [list(i) for i in a["issues"]],
                    "held": dict(a["held"]),
                    "text": editor.text_of_model(model)}
        if name == "save":
            from robotnode.fieldbus import editor
            from robotnode.fieldbus.report import analyse

            project = self._project()
            model = editor.with_types(data["model"], project)
            errors = [f"{w}: {t}" for lvl, w, t in analyse(project, editor.specs_of_model(model))["issues"]
                      if lvl == "error"]
            if errors:
                raise ValueError("the config has errors: " + "; ".join(errors[:5]))
            out = editor.save(project, model, str(data.get("file") or "fieldbus.yaml"))
            if out["wired"]:  # the project file's line: fieldbus: changed: the studio's project too
                from robotnode.project import load_project

                self.app.project.line = load_project(self.app.project.path).line
            self.app.message = (f"saved {out['file']}" + (" and the project's line: fieldbus:" if out["wired"] else "")
                                + "; restart the simulation (run.sh) for the gateway and the PLC to read it"
                                + (f"; missing program: {', '.join(out['missing'])}" if out["missing"] else ""))
            return out
        if name == "generate":
            from robotnode.fieldbus.codegen import GENERATORS

            src, specs = self._model_specs(data)
            chan = next((s for s in specs if s.name == data.get("channel")), None)
            if chan is None:
                raise ValueError(f"no channel {data.get('channel')} in the config")
            g = GENERATORS.get(str(data.get("generator", "ax")))
            if g is None:
                raise ValueError(f"a generator: {', '.join(GENERATORS)}")
            opts = {k: data.get(k) or v[1] for k, v in g.options.items()}
            return {"name": f"{chan.name}{g.suffix}", "text": g.generate(chan, src, opts)}
        if name == "report":
            from robotnode.fieldbus.report import analyse, render

            src, specs = self._model_specs(data)
            if not specs:
                raise ValueError("no fieldbus config (line: fieldbus: config:)")
            return {"html": render(analyse(self._project(), specs), f"I/O map · {self.app.project.name}", src)}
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
