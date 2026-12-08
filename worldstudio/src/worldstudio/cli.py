"""python -m worldstudio CONFIG [CONFIG ...] [--port 8090] [--host 127.0.0.1] [--verify] [--no-link] [--access-key KEY]
python -m worldstudio verify CONFIG          the report only, in the terminal (exit 1 on an error)

CONFIG: a robotnode config (the robot, its link, its runner, its world). The page: http://HOST:PORT. More configs: more
robots, drawn at their own bases (robot.base_pos) and chosen in the Teleop tab; the first is the one the other tabs
show, and its world is the one drawn.
From this machine (and its user) no sign-in; from another machine (--host 0.0.0.0) or by a domain name
(--allowed-host) the page asks for the access key (--access-key, or one made and printed at the start).
"""

from __future__ import annotations

import argparse
import signal
import sys
import threading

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
    ap.add_argument("config", nargs="+")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8090)
    ap.add_argument("--verify", action="store_true", help="verify the model when the page starts")
    ap.add_argument("--no-link", action="store_true", help="do not follow the data link (the model and the world only)")
    ap.add_argument("--access-key", help="the key to sign in with from another machine (default: one made at the start)")
    ap.add_argument("--allowed-host", action="append", default=[],
                    help="a domain name the page may be reached by (a reverse proxy, a tunnel); signing in needed")
    a = ap.parse_args(argv)

    from robotnode.config import load
    from worldstudio.app import WorldApp
    from worldstudio.web import WorldWeb

    cfgs = [load(c) for c in a.config]
    cfg = cfgs[0]
    lives = [None] * len(cfgs)
    if not a.no_link:
        from worldstudio.live import Live

        lives = [Live(c).start() for c in cfgs]
    app = WorldApp(cfg, live=lives[0], extras=list(zip(cfgs[1:], lives[1:])))
    web = WorldWeb(app, host=a.host, port=a.port, allowed_hosts=a.allowed_host, access_key=a.access_key)
    app.start()
    web.start()
    print(f"[worldstudio] {', '.join(c.robot.name for c in cfgs)} ({app.model.mass():.2f} kg compiled, the first): "
          f"http://{a.host}:{web.port}" + ("" if a.no_link else
                                           f"  (following {', '.join(c.link.state for c in cfgs)})"), flush=True)
    if web.access_key:
        print(f"[worldstudio] sign-in key (another machine, a domain name): {web.access_key}", flush=True)
    if a.verify:
        app.action("verify", {})
    done = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: done.set())
    try:
        done.wait()
    finally:
        web.stop()
        app.stop()
    return 0
