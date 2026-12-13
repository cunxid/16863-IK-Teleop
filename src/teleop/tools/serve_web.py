"""Serve the interactive playgrounds in ``web/`` — ``uv run serve-web`` (lesson §11).

Why a server at all? Two of the pages need one:

* every page loads shared modules (``web/js/*.js``) and the measured robot
  geometry (``web/chains/*.json``) with ``fetch()``/ES imports, which browsers
  block on ``file://`` URLs;
* the webcam page needs camera access, which browsers only grant to a
  *secure context* — and ``http://localhost`` counts as one.

This is the whole of it: Python's stdlib static file server pointed at the
repository root, so both the playgrounds (``/web/``) and the written lesson
(``/lesson/``) come from one URL. No framework, no build step. (Driving the
*simulator* from the webcam page uses a different server — the HTTPS/WebSocket
bridge in ``sources/webcam.py`` — exactly like the Pico page does.)
"""

from __future__ import annotations

import argparse
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer

from teleop import REPO_ROOT


class FreshHandler(SimpleHTTPRequestHandler):
    """Static files, but never cached: students edit the pages and reload."""

    def end_headers(self) -> None:
        self.send_header("Cache-Control", "no-cache")
        super().end_headers()


def main() -> None:
    parser = argparse.ArgumentParser(description="Serve the web/ playgrounds on localhost.")
    parser.add_argument("--port", type=int, default=8000, help="HTTP port (default: 8000)")
    args = parser.parse_args()

    handler = partial(FreshHandler, directory=str(REPO_ROOT))
    # Loopback only: the pages are for this machine's browser, and the webcam
    # page needs a secure context anyway (http://localhost qualifies; a LAN
    # address would not), so a wider bind buys nothing.
    with ThreadingHTTPServer(("127.0.0.1", args.port), handler) as server:
        print(f"Playgrounds:  http://localhost:{args.port}/web/")
        print(f"Lesson:       http://localhost:{args.port}/lesson/   (Ctrl+C to stop)")
        print("Tip: the 3D pages need  uv run export-chain  once (after setup-assets).")
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            print("\nstopped")


if __name__ == "__main__":
    main()
