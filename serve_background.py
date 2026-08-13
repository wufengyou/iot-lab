"""Windowless local preview server for docs/.

Launched at login by a shortcut in the Windows Startup folder, using pyw.exe
(the console-less Python launcher).

Why this exists instead of pointing the shortcut straight at
`pyw -m http.server`:

    pyw.exe has no console, so sys.stdout and sys.stderr are None.
    http.server logs every request to stderr, so the very first request raises
    inside the handler and the connection is closed with no response.
    The port still accepts TCP connections, so it *looks* healthy while
    serving nothing -- a listening socket is not a working service.

So this script owns its logging: requests go to a log file, and any startup
failure is recorded there too, because with no console there is nowhere else
for an error to appear.

Standard library only, matching the rest of the project.
"""

from __future__ import annotations

import datetime as _dt
import http.server
import os
import socket
import socketserver
import sys
from pathlib import Path

HOST = "127.0.0.1"
PORT = 8765
ROOT = Path(__file__).resolve().parent / "docs"
LOG = Path(__file__).resolve().parent / "server.log"
MAX_LOG_BYTES = 512 * 1024


def log(message: str) -> None:
    """Append a timestamped line, trimming the file if it grows too large."""
    try:
        if LOG.exists() and LOG.stat().st_size > MAX_LOG_BYTES:
            tail = LOG.read_text("utf-8", errors="replace").splitlines()[-500:]
            LOG.write_text("\n".join(tail) + "\n", encoding="utf-8")
        stamp = _dt.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
        with LOG.open("a", encoding="utf-8") as fh:
            fh.write(f"{stamp}  {message}\n")
    except OSError:
        pass  # never let logging take the server down


class Handler(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=str(ROOT), **kwargs)

    # The whole reason this file exists: send log lines somewhere real.
    def log_message(self, fmt, *args):
        log(f"{self.address_string()}  {fmt % args}")

    def end_headers(self):
        # A stale cached app.js while editing is a great way to waste an hour.
        self.send_header("Cache-Control", "no-store")
        super().end_headers()


class Server(socketserver.ThreadingTCPServer):
    daemon_threads = True
    allow_reuse_address = True


def port_in_use() -> bool:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.settimeout(0.5)
        return s.connect_ex((HOST, PORT)) == 0


def main() -> int:
    # pyw.exe gives us None for the standard streams; anything that writes to
    # them (including a stray print in future edits) would raise.
    if sys.stdout is None:
        sys.stdout = open(os.devnull, "w")
    if sys.stderr is None:
        sys.stderr = open(os.devnull, "w")

    if not ROOT.is_dir():
        log(f"ERROR docs folder not found: {ROOT}")
        return 1

    if port_in_use():
        log(f"already serving on {HOST}:{PORT}, not starting a second copy")
        return 0

    try:
        with Server((HOST, PORT), Handler) as httpd:
            log(f"serving {ROOT} at http://{HOST}:{PORT}/")
            httpd.serve_forever()
    except OSError as exc:
        log(f"ERROR could not start: {exc}")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
