"""python -m worldstudio CONFIG [--port 8092] [--host 127.0.0.1] [--verify] [--no-link]
python -m worldstudio verify CONFIG          the report only, in the terminal (exit 1 on an error)

CONFIG: a robotnode config (the robot, its link, its runner, its world). The page: http://HOST:PORT.
"""

from __future__ import annotations

import argparse
import sys

import worldstudio  # noqa: F401  (the sibling packages on the path)


def main(argv=None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    if argv and argv[0] == "verify":
        ap = argparse.ArgumentParser(prog="worldstudio verify", description="Verify a robotnode config's model.")
        ap.add_argument("config")
        ap.add_argument("--margin", type=float, help="m: how close shapes may come (default: the runner's)")
        a = ap.parse_args(argv[1:])
        from robotnode.config import load
        from worldstudio.verify import verify

        rep = verify(load(a.config), margin=a.margin)
        print(rep.text())
        return 1 if rep.errors else 0

    ap = argparse.ArgumentParser(prog="worldstudio", description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("config")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8092)
    ap.add_argument("--verify", action="store_true", help="verify the model when the page starts")
    ap.add_argument("--no-link", action="store_true", help="do not follow the data link (the model and the world only)")
    a = ap.parse_args(argv)

    from robotnode.config import load
    from worldstudio.scene import Studio

    cfg = load(a.config)
    live = None
    if not a.no_link:
        from worldstudio.live import Live

        live = Live(cfg).start()
    studio = Studio(cfg, host=a.host, port=a.port, live=live, verify_now=a.verify)
    print(f"[worldstudio] {cfg.robot.name}: http://{a.host}:{studio.port}"
          + ("" if live is None else f"  (following {cfg.link.state})"), flush=True)
    studio.run()
    return 0
