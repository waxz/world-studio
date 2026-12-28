"""worldstudio's web page: the 3D view (viser, in an iframe) on the left, the panel on the right (Explore, Project,
Design, Kinematics, Link, Checks), a JSON API for its actions and server-sent events for what changes.

Copied from robot_studio's studio/web.py (2026-12-08), the parts that are not the studio's own project API:
- one port: viser runs on an internal port (127.0.0.1) and is reached through this server under /viser/; the proxy
  marks the websocket (X-Studio-Proxy, a secret of this run), and viser closes one without it, so its internal port
  is no way around the sign-in;
- who may use it: requests must name this server by an IP address or "localhost" (DNS rebinding), come from its own
  origin, and a POST to /api/ must carry this page's token (X-Studio-Token, in a <meta> tag of the page);
- signing in: from another machine (bound off loopback), through a proxy or by a domain name (allowed_hosts), the
  access key at /login gives a session cookie (30 days). From this machine and its user: no sign-in.

    GET  /                  the page (index.html with this run's token)
    GET  /login, POST /login, GET /logout
    *    /viser/...         the 3D view, proxied
    GET  /static/<file>     worldstudio/web/<file>
    GET  /api/config        {"viser_path", "signed_in", "stale"}
    GET  /api/state         everything the panel shows (WorldApp.state)
    GET  /api/events        server-sent events: {"type": "live"} a few times a second, {"type": "state"} on a change
    POST /api/<action>      WorldApp.action(name, body): see app.py
"""

from __future__ import annotations

import gzip
import hmac
import ipaddress
import json
import mimetypes
import os
import queue
import re
import secrets
import socket
import threading
import sys
import time
import traceback

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from worldstudio.debug import DEBUG

STATIC = Path(__file__).with_name("web")


def plotly_js() -> Path | None:
    """The browser library inside the Python package plotly (read from its folder: importing it takes a second); None: not installed."""
    from importlib.util import find_spec

    spec = find_spec("plotly")
    f = Path(spec.origin).parent / "package_data" / "plotly.min.js" if spec and spec.origin else None
    return f if f is not None and f.is_file() else None


def _code_stamp() -> int:
    """The newest change of the studio's Python files (the page's files are read anew at every load, these only at the start)."""
    import robotnode

    return max(f.stat().st_mtime_ns for d in (Path(__file__).parent, Path(robotnode.__file__).parent) for f in d.rglob("*.py"))


STARTED_FROM = _code_stamp()


def _versioned(page: bytes) -> bytes:
    """index.html with every /static/x.js and .css followed by ?v=<its mtime>: a browser (Edge keeps files longer than the others)
    never mixes an old script with a new page."""
    import re

    def tag(m):
        f = STATIC / m.group(2).decode()
        v = f"{f.stat().st_mtime_ns:x}" if f.is_file() else "0"
        return m.group(1) + m.group(2) + b"?v=" + v.encode() + m.group(3)
    return re.sub(rb'((?:src|href)="/static/)([\w./-]+\.(?:js|css))(")', tag, page)
UNLOCKED = frozenset({"estop", "estop_reset", "layout_upload_cancel", "bom_status", "bom_mjob", "design_robot_export_status", "design_cad_gif_status"})   # actions run outside the lock: they only set a flag another action reads (the E-stop: its latch; it must not wait for a long action)
MAX_JSON = 40 << 20  # bytes a POST body: a DXF floor plan comes base64 in one (layout_upload)



_STATIC_CACHE: dict[str, tuple] = {}  # path -> (bytes, gzipped bytes, etag): read again when the file changes
_COMPRESSIBLE = ("text/html", "text/css", "text/javascript", "application/javascript", "application/json", "image/svg+xml")


def _finite(text: str) -> float:  # 1e999 is an Infinity too
    v = float(text)
    if v != v or v in (float("inf"), float("-inf")):
        raise ValueError(f"{text} is not a finite number")
    return v


def _no_constant(name: str):
    """JSON's NaN and Infinity are not numbers a robot may be sent: a request with one is refused."""
    raise ValueError(f"{name} is not a number: a request carries finite numbers only")


class WorldWeb:
    """The page's server. app: a WorldApp (state(), action(), subscribe(), unsubscribe(), viser_port, guard_viser())."""

    def __init__(self, app, host: str = "127.0.0.1", port: int = 8090, allowed_hosts=(), access_key: str | None = None):
        self.token = secrets.token_urlsafe(32)
        self.allowed_hosts = frozenset(h.strip().lower() for h in allowed_hosts if h.strip())
        self.access_key = access_key or (secrets.token_urlsafe(24) if self.allowed_hosts or not _loopback(host) else None)
        self.viser_secret = secrets.token_urlsafe(24)
        self.app = app  # (the setter: its viser guarded)
        handler = type("Handler", (_Handler,), {"web": self, "token": self.token, "lock": threading.RLock(),
                                                "viser_secret": self.viser_secret, "sessions_scope": id(self),
                                                "allowed_hosts": self.allowed_hosts, "access_key": self.access_key})
        self.httpd = _Server((host, port), handler)
        self.httpd.daemon_threads = True
        self.thread = threading.Thread(target=self.httpd.serve_forever, daemon=True)

    @property
    def app(self):
        """The app the page talks to: the studio (studio.py) puts another one here when a project opens."""
        return self._app

    @app.setter
    def app(self, app) -> None:
        guard = getattr(app, "guard_viser", None)
        if callable(guard):
            guard(self.viser_secret)
        self._app = app

    @property
    def port(self) -> int:
        return self.httpd.server_address[1]

    @property
    def url(self) -> str:
        host, port = self.httpd.server_address[:2]
        return f"http://{host}:{port}"

    def start(self) -> None:
        self.thread.start()

    def stop(self) -> None:
        self.httpd.shutdown()
        self.httpd.server_close()


def split_view(rest: str) -> tuple[str, str | None]:
    """/~ID/... -> (/..., ID): a page names its own 3D view in the path (viser's page keeps the path for its websocket, not the query),
    so that the page can ask where its camera is (scene.camera_of)."""
    m = re.match(r"/~([A-Za-z0-9]{1,32})(?=[/?]|$)", rest)
    if not m:
        return rest, None
    rest = rest[m.end():]
    return (rest if rest.startswith("/") else "/" + rest), m.group(1)


def _host_name(host: str | None) -> str:
    return (host or "").rsplit(":", 1)[0].strip("[]").lower() if not (host or "").endswith("]") else host.strip("[]").lower()


def _loopback(address: str) -> bool:
    try:
        return ipaddress.ip_address(address.strip("[]").removeprefix("::ffff:")).is_loopback
    except ValueError:
        return address.lower() == "localhost"


FORWARDED = ("X-Forwarded-For", "X-Forwarded-Host", "X-Forwarded-Proto", "Forwarded", "Via", "X-Real-IP", "CF-Connecting-IP")  # a proxy's: the request is not local


def _socket_uid(client_port: int, server_port: int) -> int | None:
    """Linux: the user that owns a loopback connection's client socket (its local port the client's, its remote port
    ours), from /proc/net/tcp; None where that cannot be read."""
    for name in ("/proc/net/tcp", "/proc/net/tcp6"):
        try:
            with open(name) as f:
                next(f, None)
                for line in f:
                    p = line.split()
                    if (len(p) > 7 and int(p[1].rsplit(":", 1)[1], 16) == client_port
                            and int(p[2].rsplit(":", 1)[1], 16) == server_port):
                        return int(p[7])
        except (OSError, ValueError):
            continue
    return None


def _host_ok(host: str | None) -> bool:
    """A Host header that names this machine by address or as localhost (not a domain a rebinding page controls)."""
    if not host:
        return True  # not a browser (HTTP/1.0 clients); browsers always send it
    name = host.rsplit(":", 1)[0] if not host.endswith("]") else host
    name = name.strip("[]").lower()
    if name == "localhost" or name.endswith(".localhost"):
        return True
    try:
        ipaddress.ip_address(name)
        return True
    except ValueError:
        return False


# ---- signing in (a domain name, another machine) ----------------------------------------------------------------------
SESSION_S = 30 * 24 * 3600  # a session cookie's life
FAILS_PER_MIN = 20          # wrong keys a minute from one address; then its sign-in waits
_SESSIONS: dict[int, dict[str, float]] = {}  # per server (its id): session token -> until (time.time())
_FAILS: dict[str, list[float]] = {}  # per source address: when its wrong keys were tried
_SESSIONS_LOCK = threading.Lock()

_LOGIN_PAGE = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>World Studio: Sign in</title>
<style>
  :root { --bg: #f4f5f7; --fg: #1f2937; --card: #ffffff; --line: #d1d5db; --muted: #6b7280; --btn: #111827;
          --btn-hover: #374151; --code: #f3f4f6; --err: #b91c1c; --err-bg: #fef2f2; --err-line: #fecaca; }
  @media (prefers-color-scheme: dark) {
    :root { --bg: #111318; --fg: #e5e7eb; --card: #1b1e25; --line: #374151; --muted: #9ca3af; --btn: #2563eb;
            --btn-hover: #1d4ed8; --code: #262a33; --err: #fca5a5; --err-bg: #2a1215; --err-line: #7f1d1d; }
  }
  * { box-sizing: border-box; }
  body { font-family: system-ui, -apple-system, sans-serif; background: var(--bg); color: var(--fg); display: flex;
         align-items: center; justify-content: center; min-height: 100vh; margin: 0; padding: 16px; }
  .card { background: var(--card); padding: 32px; border-radius: 12px; box-shadow: 0 4px 20px rgba(0, 0, 0, 0.06);
          width: 100%; max-width: 380px; }
  h3 { margin: 0 0 20px; font-size: 20px; font-weight: 600; letter-spacing: -0.01em; }
  input { width: 100%; padding: 10px 12px; font-size: 15px; color: var(--fg); background: var(--card);
          border: 1px solid var(--line); border-radius: 8px; outline: none; transition: border-color 0.15s, box-shadow 0.15s; }
  input:focus { border-color: #2563eb; box-shadow: 0 0 0 3px rgba(37, 99, 235, 0.15); }
  button { width: 100%; margin-top: 12px; padding: 10px; font-size: 15px; font-weight: 500; color: #ffffff;
           background: var(--btn); border: none; border-radius: 8px; cursor: pointer; transition: background 0.15s; }
  button:hover { background: var(--btn-hover); }
  .error { margin-top: 12px; padding: 8px 12px; font-size: 13px; color: var(--err); background: var(--err-bg);
           border: 1px solid var(--err-line); border-radius: 6px; }
  .hint { margin: 18px 0 0; font-size: 13px; line-height: 1.5; color: var(--muted); }
  code { background: var(--code); padding: 2px 5px; border-radius: 4px; font-size: 12px; }
</style>
</head>
<body>
<div class="card">
  <h3>World Studio</h3>
  <form method="post" action="/login">
    <input type="password" name="key" placeholder="Access key" autocomplete="current-password" required autofocus>
    <button type="submit">Sign in</button>
  </form>
  {error}
  <p class="hint">The key is printed where the studio was started (or set with <code>--access-key</code>).</p>
</div>
</body>
</html>
"""


# the browser hung up before its answer was out (a page closed, reloaded or put to sleep): nobody is there to tell, and nothing is wrong
GONE = (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, TimeoutError)


class _Left(ConnectionResetError):
    """The browser hung up in the middle of its request."""


class _Server(ThreadingHTTPServer):
    def handle_error(self, request, client_address):
        """What no request handler took: into the Debug panel, and on the terminal in one piece (two threads' tracebacks do not mix)."""
        e = sys.exc_info()[1]
        if isinstance(e, GONE):
            return
        text = traceback.format_exc()
        DEBUG.add("web server", f"{type(e).__name__}: {e}", "error", text[-2000:])
        sys.stderr.write(f"[web] a request failed:\n{text}")


class _Handler(BaseHTTPRequestHandler):
    web = None  # set by WorldWeb

    @property
    def app(self):  # (read every request: another project's app after a switch)
        return self.web.app

    token = ""
    allowed_hosts: frozenset = frozenset()
    access_key: str | None = None
    KEY_COOKIE = "worldstudio_session"
    sessions_scope = 0
    viser_secret = ""
    lock = None  # the actions that change things run one at a time
    protocol_version = "HTTP/1.1"
    timeout = 120

    def _guard(self, api_post: bool = False) -> bool:
        """True when the request may go on; otherwise answered with 403. See the module's docstring."""
        host = self.headers.get("Host")
        domain = not _host_ok(host)  # named by a domain: one of allowed_hosts
        if domain and _host_name(host) not in self.allowed_hosts:
            self._send(403, b"forbidden: unknown Host", "text/plain")
            return False
        origin = self.headers.get("Origin")
        if origin is not None and origin.lower() not in (f"http://{host}".lower(), f"https://{host}".lower()):
            self._send(403, b"forbidden: cross-origin request", "text/plain")
            return False
        if self.path.startswith("/api/") and self.headers.get("Sec-Fetch-Site") == "cross-site":   # another site's page (an <img> sends no Origin)
            self._send(403, b"forbidden: cross-site request", "text/plain")
            return False
        remote = domain or not self._local_peer()  # by a domain, from another machine or through a proxy: signed in
        if remote and not self.access_key:
            self._send(403, b"forbidden: not from this machine and its user (start the studio with an access key to allow it)",
                       "text/plain")
            return False
        if remote and not self._signed_in():
            if self.path.split("?", 1)[0] == "/login":
                return True  # the sign-in page itself
            if self.command == "GET" and self.path.split("?", 1)[0] in ("/", "/index.html"):
                self.send_response(303)
                self.send_header("Location", "/login")
                self.send_header("Content-Length", "0")
                self.end_headers()
                return False
            self._send(401, b"sign in first: /login", "text/plain")
            return False
        if api_post and not hmac.compare_digest(self.headers.get("X-Studio-Token", ""), self.token):
            self._send(403, b"forbidden: missing or wrong X-Studio-Token", "text/plain")
            return False
        return True

    def _local_peer(self) -> bool:
        """From this machine, by this user: a loopback peer, no proxy's header, and (Linux) a socket of the user the
        studio runs as (another account on a shared machine signs in like a remote one)."""
        if not _loopback(str(self.client_address[0])) or any(self.headers.get(h) for h in FORWARDED):
            return False
        if not hasattr(self, "_peer_uid"):  # once a connection
            self._peer_uid = _socket_uid(self.client_address[1], self.server.server_address[1]) if hasattr(os, "getuid") else None
        return self._peer_uid is not None and self._peer_uid == os.getuid()   # whose socket it is unknown (Windows): not local, the key

    def _length(self, limit: int) -> int:
        """The request body's length (ValueError when it is not a number, negative or over limit)."""
        try:
            n = int(self.headers.get("Content-Length") or 0)
        except ValueError:
            n = -1
        if n < 0 or n > limit:
            self.close_connection = True  # its body is not read
            raise ValueError(f"a request body of {self.headers.get('Content-Length')} bytes (at most {limit})")
        return n

    def _session(self) -> str:
        from http.cookies import CookieError, SimpleCookie

        try:
            c = SimpleCookie(self.headers.get("Cookie") or "")
        except CookieError:
            return ""
        return c[self.KEY_COOKIE].value if self.KEY_COOKIE in c else ""

    def _signed_in(self) -> bool:
        """A session cookie made at sign-in (a random token, never the key itself), not expired."""
        if not self.access_key:
            return False
        got, now = self._session(), time.time()
        with _SESSIONS_LOCK:
            until = _SESSIONS.get(self.sessions_scope, {}).get(got)
            return until is not None and until > now

    def _https(self) -> bool:
        """The browser's side is HTTPS (a tunnel or proxy says so, or it is reached by its domain name)."""
        return self.headers.get("X-Forwarded-Proto", "").lower() == "https" or not _host_ok(self.headers.get("Host"))

    def _logout(self) -> None:
        with _SESSIONS_LOCK:
            _SESSIONS.get(self.sessions_scope, {}).pop(self._session(), None)
        self.send_response(303)
        self.send_header("Set-Cookie", f"{self.KEY_COOKIE}=; Path=/; Max-Age=0; HttpOnly; SameSite=Strict")
        self.send_header("Location", "/login")
        self.send_header("Content-Length", "0")
        self.end_headers()

    def _login(self) -> None:
        """GET: the sign-in form; POST (key=...): the key checked, a session cookie (30 days), back to the page. Wrong
        keys: a second each, and at most FAILS_PER_MIN a minute from one address (another one is not locked out with it)."""
        from urllib.parse import parse_qs

        error = ""
        if self.command == "POST":
            try:
                n = self._length(4096)
            except ValueError as e:
                return self._send(413, str(e).encode(), "text/plain")
            key = parse_qs(self.rfile.read(n).decode(errors="replace")).get("key", [""])[0] if n else ""
            now = time.time()
            with _SESSIONS_LOCK:
                src = str(self.client_address[0])
                for k in list(_FAILS):
                    _FAILS[k] = [t for t in _FAILS[k] if t > now - 60.0]
                    if not _FAILS[k]:
                        del _FAILS[k]
                locked = len(_FAILS.get(src, ())) >= FAILS_PER_MIN
            if locked:
                error = "Too many wrong keys: wait a minute."
            elif self.access_key and hmac.compare_digest(key.encode(), self.access_key.encode()):
                token = secrets.token_urlsafe(32)
                with _SESSIONS_LOCK:
                    s = _SESSIONS.setdefault(self.sessions_scope, {})
                    for k in [k for k, until in s.items() if until <= now]:
                        del s[k]
                    s[token] = now + SESSION_S
                self.send_response(303)
                self.send_header("Set-Cookie", f"{self.KEY_COOKIE}={token}; Path=/; Max-Age={SESSION_S}; HttpOnly; "
                                 + ("Secure; " if self._https() else "") + "SameSite=Strict")
                self.send_header("Location", "/")
                self.send_header("Content-Length", "0")
                self.end_headers()
                return
            else:
                with _SESSIONS_LOCK:
                    _FAILS.setdefault(src, []).append(now)
                time.sleep(1.0)  # a wrong key: slowly
                error = "Wrong key."
        page = _LOGIN_PAGE.replace("{error}", f"<div class='error'>{error}</div>" if error else "")
        self._send(401 if error else 200, page.encode(), "text/html; charset=utf-8")

    def log_message(self, *args):  # quiet
        pass

    def handle(self):
        try:
            super().handle()
        except GONE:
            self.close_connection = True

    # ---- helpers -----------------------------------------------------------------------------------------------------
    def _send(self, code: int, body: bytes, ctype: str) -> None:
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Frame-Options", "SAMEORIGIN")  # no other site frames it (the 3D view is our own frame)
        self.send_header("Content-Security-Policy", "frame-ancestors 'self'")
        self.end_headers()
        self.wfile.write(body)

    def _json(self, obj, code: int = 200) -> None:
        self._send(code, json.dumps(obj).encode(), "application/json")

    def _body(self) -> dict:
        n = self._length(MAX_JSON)
        return json.loads(self.rfile.read(n) or b"{}", parse_constant=_no_constant, parse_float=_finite) if n else {}

    # ---- GET ---------------------------------------------------------------------------------------------------------
    def do_GET(self):
        self._answered = False
        try:
            self._get()
        except GONE:
            raise   # (handle: the browser is gone)
        except Exception as e:  # noqa: BLE001  (the page hears of it; the server goes on)
            path = self.path.split("?", 1)[0]
            DEBUG.add(f"request {path}", f"{type(e).__name__}: {e}", "error", traceback.format_exc()[-2000:])
            if self._answered:   # half an answer is out: the browser sees it cut off
                self.close_connection = True
                return
            self._json({"ok": False, "error": f"{type(e).__name__}: {e}"}, 500)

    def send_response(self, *args, **kw):
        self._answered = True
        super().send_response(*args, **kw)

    def _get(self):
        if not self._guard():
            return
        path = self.path.split("?", 1)[0]
        if path == "/login":
            return self._login()
        if path == "/logout":
            return self._logout()
        if path == "/viser" and self.headers.get("Upgrade", "").lower() == "websocket":
            return self._proxy_viser()  # viser's client opens its websocket at its page URL without the slash
        if path == "/viser":
            self.send_response(301)
            self.send_header("Location", "/viser/" + (self.path[6:] if "?" in self.path else ""))
            self.send_header("Content-Length", "0")
            self.end_headers()
            return
        if path.startswith("/viser/"):
            return self._proxy_viser()
        if path in ("/", "/index.html"):  # the page, with this session's token for the API
            page = _versioned((STATIC / "index.html").read_bytes()).replace(
                b'<meta charset="utf-8">', b'<meta charset="utf-8">\n  <meta name="studio-token" content="'
                + self.token.encode() + b'">', 1)
            return self._send(200, page, "text/html; charset=utf-8")
        if path == "/solidcraft":  # the Model tab's editor: SolidCraft's web build, hosted here (solidcraft.py)
            self.send_response(301)
            self.send_header("Location", "/solidcraft/" + ("?" + self.path.split("?", 1)[1] if "?" in self.path else ""))
            self.send_header("Content-Length", "0")
            self.end_headers()
            return
        if path.startswith("/solidcraft/"):
            return self._site_file(path[len("/solidcraft/"):])
        if path.startswith("/static/"):
            if path == "/static/vendor/plotly.min.js":   # the charts' library, from the Python package plotly (not a copy of it here)
                f = plotly_js()
                return self._file(f) if f else self._send(404, b"the Python package plotly is not installed", "text/plain")
            p = (STATIC / path[len("/static/"):]).resolve()
            if STATIC.resolve() not in p.parents:
                return self._send(403, b"forbidden", "text/plain")
            return self._file(p)
        if path.startswith("/cad-export/"):   # a CAD file's parts as STL (design_web.cad_stl)
            from urllib.parse import unquote

            from worldstudio.design_web import export_file

            f = export_file(self.app, unquote(path[len("/cad-export/"):]))
            return self._file(f) if f else self._send(404, b"no such export", "text/plain")
        if path.startswith("/bom/"):   # a BOM check's exploded page or report (bom_web.py: the workspace's design/bom/RUN/)
            from urllib.parse import unquote

            from worldstudio.bom_web import page_file

            f = page_file(self.app, unquote(path[len("/bom/"):]))
            return self._file(f) if f else self._send(404, b"no such BOM check", "text/plain")
        if path == "/api/config":
            return self._json({"viser_path": "/viser/", "signed_in": bool(self.access_key and self._signed_in()),
                               "stale": _code_stamp() != STARTED_FROM})   # the program is older than its files: restart it
        if path == "/api/state":
            return self._json(self.app.state())
        if path == "/api/events":
            return self._events()
        if path == "/api/export":  # a recording as a file (replay.py)
            from urllib.parse import parse_qs, urlparse

            q = {k: v[0] for k, v in parse_qs(urlparse(self.path).query).items()}
            try:
                body, ctype, name = self.app.export(q)
            except (KeyError, ValueError) as e:
                return self._send(400, str(e).encode(), "text/plain")
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Content-Disposition", "attachment; filename=\"" + "".join(c if c.isalnum() or c in "._-" else "_" for c in name) + "\"")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)
            return
        self._send(404, b"not found", "text/plain")

    # ---- the 3D view: viser behind /viser/ ---------------------------------------------------------------------------
    def _proxy_viser(self) -> None:
        """Forward this request to viser; a websocket upgrade stays open and is piped both ways."""
        rest = self.path[len("/viser"):] or "/"
        if not rest.startswith("/"):
            rest = "/" + rest
        rest, view = split_view(rest)
        upgrade = self.headers.get("Upgrade", "").lower() == "websocket"
        try:
            upstream = socket.create_connection(("127.0.0.1", self.app.viser_port), timeout=10)
        except OSError as e:
            return self._send(502, f"3D view unavailable: {e}".encode(), "text/plain")
        upstream.settimeout(None)
        lines = [f"{self.command} {rest} {self.request_version}"]
        for k, v in self.headers.items():
            if k.lower() in ("x-studio-proxy", "x-studio-view", "cookie"):
                continue  # only ours; the session cookie is not for the 3D view's server
            if k.lower() == "host":
                v = f"127.0.0.1:{self.app.viser_port}"
            if k.lower() == "connection" and not upgrade:
                continue
            lines.append(f"{k}: {v}")
        if self.viser_secret:
            lines.append(f"X-Studio-Proxy: {self.viser_secret}")
        if view:
            lines.append(f"X-Studio-View: {view}")
        if not upgrade:
            lines.append("Connection: close")
        try:
            upstream.sendall(("\r\n".join(lines) + "\r\n\r\n").encode("latin-1"))
        except OSError as e:   # (the 3D view's server just stopped)
            upstream.close()
            return self._send(502, f"3D view unavailable: {e}".encode(), "text/plain")
        try:
            n = self._length(MAX_JSON)
        except ValueError as e:
            upstream.close()
            return self._send(413, str(e).encode(), "text/plain")
        if n:
            upstream.sendall(self.rfile.read(n))
        client = self.connection
        if upgrade:
            client.settimeout(None)  # the 3D view's websocket: open as long as the page is

        def pipe(src, dst):
            try:
                while True:
                    data = src.recv(65536)
                    if not data:
                        break
                    dst.sendall(data)
            except OSError:
                pass
            finally:
                for sock in (src, dst):
                    try:
                        sock.shutdown(socket.SHUT_RDWR)
                    except OSError:
                        pass

        t = threading.Thread(target=pipe, args=(client, upstream), daemon=True)
        if upgrade:
            t.start()
        pipe(upstream, client)
        upstream.close()
        self.close_connection = True

    def _site_file(self, rel: str) -> None:
        """A file of SolidCraft's site, streamed in chunks (its wasm is 248 MB: no whole read, no cache, no gzip)."""
        from urllib.parse import unquote

        from worldstudio.solidcraft import site_dir

        root = site_dir().resolve()
        p = (root / (unquote(rel) or "index.html")).resolve()
        if p.is_dir():
            p = p / "index.html"
        if root not in p.parents:
            return self._send(403, b"forbidden", "text/plain")
        if not p.is_file():
            msg = b"not found" if root.is_dir() else b"SolidCraft is not installed: python tools/get_solidcraft.py"
            return self._send(404, msg, "text/plain")
        ctype = mimetypes.guess_type(str(p))[0] or "application/octet-stream"
        if p.suffix == ".wasm":
            ctype = "application/wasm"
        if ctype.startswith("text/") or ctype in ("application/javascript", "text/javascript"):
            ctype += "; charset=utf-8"
        st = p.stat()
        etag = f'"{st.st_mtime_ns:x}-{st.st_size:x}"'
        if self.headers.get("If-None-Match") == etag:
            self.send_response(304)
            self.send_header("ETag", etag)
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            return
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(st.st_size))
        self.send_header("ETag", etag)
        self.send_header("Cache-Control", "no-cache")
        self.send_header("X-Frame-Options", "SAMEORIGIN")
        self.send_header("Content-Security-Policy", "frame-ancestors 'self'")
        self.end_headers()
        try:
            with p.open("rb") as f:
                while chunk := f.read(1 << 20):
                    self.wfile.write(chunk)
        except (BrokenPipeError, ConnectionResetError):
            self.close_connection = True

    def _file(self, p: Path) -> None:
        if not p.exists() or not p.is_file():
            return self._send(404, b"not found", "text/plain")
        ctype = mimetypes.guess_type(str(p))[0] or "application/octet-stream"
        if ctype.startswith("text/") or ctype in ("application/javascript",):
            ctype += "; charset=utf-8"
        st = p.stat()
        etag = f'"{st.st_mtime_ns:x}-{st.st_size:x}"'
        if self.headers.get("If-None-Match") == etag:  # unchanged: the browser keeps its copy
            self.send_response(304)
            self.send_header("ETag", etag)
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            return
        body, gz = _STATIC_CACHE.get(str(p), (None, None))[0:2] if _STATIC_CACHE.get(str(p), (None, None, None))[2] == etag else (None, None)
        if body is None:
            body = p.read_bytes()
            gz = gzip.compress(body, 6) if len(body) > 1024 and ctype.split(";")[0] in _COMPRESSIBLE else None
            _STATIC_CACHE[str(p)] = (body, gz, etag)
        use_gz = gz is not None and "gzip" in self.headers.get("Accept-Encoding", "")
        out = gz if use_gz else body
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(out)))
        self.send_header("ETag", etag)
        self.send_header("Cache-Control", "no-cache")  # revalidate each time: an edit shows at once, an unchanged file is a 304
        self.send_header("Vary", "Accept-Encoding")
        if use_gz:
            self.send_header("Content-Encoding", "gzip")
        self.send_header("X-Frame-Options", "SAMEORIGIN")
        self.send_header("Content-Security-Policy", "frame-ancestors 'self'")
        self.end_headers()
        self.wfile.write(out)

    def _events(self) -> None:
        try:
            q = self.app.subscribe()
        except RuntimeError as e:
            return self._send(503, str(e).encode(), "text/plain")
        try:
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "keep-alive")
            self.end_headers()
            self.wfile.write(b"retry: 2000\n\n")
            self.wfile.flush()
            while True:
                try:
                    event = q.get(timeout=15)
                    self.wfile.write(b"data: " + json.dumps(event).encode() + b"\n\n")
                except queue.Empty:
                    self.wfile.write(b": ping\n\n")
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass
        finally:
            self.app.unsubscribe(q)

    # ---- POST --------------------------------------------------------------------------------------------------------
    def do_POST(self):
        path = self.path.split("?", 1)[0]
        if not self._guard(api_post=path.startswith("/api/")):
            self.close_connection = True  # its body is not read
            return
        if path == "/login":
            return self._login()
        if path.startswith("/viser/"):
            return self._proxy_viser()
        if not path.startswith("/api/"):
            return self._send(404, b"not found", "text/plain")
        code, answer, t0 = self._act(path)
        try:   # (apart from the action: an answer that cannot be delivered is no failed action)
            self._send(code, answer if isinstance(answer, bytes) else json.dumps(answer).encode(), "application/json")
        except GONE:
            self.close_connection = True
            dt = time.monotonic() - t0
            if dt > 1.0:
                print(f"[web] the page left before {path[5:]} was answered ({'done' if code == 200 else 'refused'}, {dt:.1f} s)", flush=True)

    def _act(self, path: str) -> tuple[int, dict | bytes, float]:
        """The action a page asked for: (status, answer or its JSON, when it began)."""
        t0 = time.monotonic()
        try:
            try:
                data = self._body()
            except GONE as e:   # it left while still sending: nothing was asked for
                raise _Left from e
            name = path[len("/api/"):]
            if name in UNLOCKED:   # (an upload holds the lock while it reads: its Cancel cannot wait for it)
                out = self.app.action(name, data)
            else:
                with self.lock:
                    out = self.app.action(name, data)
            return 200, json.dumps({"ok": True, **(out or {})}).encode(), t0
        except _Left:
            raise
        except PermissionError as e:   # a path the page may not name
            return 403, {"ok": False, "error": str(e)}, t0
        except (KeyError, ValueError, TypeError, RuntimeError) as e:
            msg = str(e) if not isinstance(e, KeyError) else f"unknown {e}"
            DEBUG.add(f"action {path[5:]}", msg, "warn")
            return 400, {"ok": False, "error": msg}, t0
        except Exception as e:  # noqa: BLE001  (the page shows it; the server goes on)
            DEBUG.add(f"action {path[5:]}", f"{type(e).__name__}: {e}", "error", traceback.format_exc()[-2000:])
            return 500, {"ok": False, "error": f"{type(e).__name__}: {e}"}, t0
