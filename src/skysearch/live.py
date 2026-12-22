"""A small web server that shows the flight in the browser.

It is view only: it answers GET requests and has no way to pass anything to
the drone. It listens on 127.0.0.1, so only this computer can open the page.
"""

import json
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from importlib.resources import files
from urllib.parse import parse_qs, urlsplit

PORT = 8765
PAGES = {
    "/": ("index.html", "text/html"),
    "/style.css": ("style.css", "text/css"),
    "/app.js": ("app.js", "text/javascript"),
}


class LiveView:
    """Serves the page. `snapshot(start)` returns the data to show."""

    def __init__(self, snapshot):
        self._snapshot = snapshot
        self._page_open = False
        self._page_has_everything = threading.Event()
        view = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                view._answer(self)

            def log_message(self, *_):
                pass  # keep the terminal for the flight

        try:
            self._server = ThreadingHTTPServer(("127.0.0.1", PORT), Handler)
        except OSError:  # The port is busy: let the system pick a free one.
            self._server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self._server.daemon_threads = True
        self.url = f"http://127.0.0.1:{self._server.server_address[1]}/"
        threading.Thread(target=self._server.serve_forever, daemon=True).start()

    def open_browser(self):
        # In the background, so a slow browser cannot delay the flight.
        threading.Thread(target=webbrowser.open, args=(self.url,), daemon=True).start()

    def close(self, wait_s=3):
        """Stop, but first let an open page fetch the end of the flight."""
        if self._page_open:
            self._page_has_everything.wait(wait_s)
        self._server.shutdown()
        self._server.server_close()

    def _answer(self, request):
        address = urlsplit(request.path)
        if address.path == "/data":
            try:
                start = max(0, int(parse_qs(address.query)["start"][0]))
            except (KeyError, ValueError):
                start = 0
            data = self._snapshot(start)
            self._page_open = True
            self._send(request, 200, "application/json", json.dumps(data).encode())
            if data["finished"]:
                self._page_has_everything.set()
        elif address.path in PAGES:
            name, kind = PAGES[address.path]
            body = files("skysearch").joinpath("web", name).read_bytes()
            self._send(request, 200, f"{kind}; charset=utf-8", body)
        else:
            self._send(request, 404, "text/plain", b"Not found")

    @staticmethod
    def _send(request, code, kind, body):
        try:
            request.send_response(code)
            request.send_header("Content-Type", kind)
            request.send_header("Content-Length", str(len(body)))
            request.send_header("Cache-Control", "no-store")
            request.end_headers()
            request.wfile.write(body)
        except OSError:
            pass  # the page was closed


def show_replay(data):
    """Show a saved flight until Ctrl+C."""
    view = LiveView(lambda start: {**data, "start": start, "samples": data["samples"][start:]})
    print(f"Replay: {view.url}  (press Ctrl+C to close)", flush=True)
    view.open_browser()
    try:
        while True:
            time.sleep(1)
    finally:
        view.close(wait_s=0)
