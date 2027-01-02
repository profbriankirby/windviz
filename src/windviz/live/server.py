"""
windviz.live.server -- the small web server that shows the live view in your browser.

How it works (the same way a Jupyter notebook does): this Python program serves a page at
http://127.0.0.1:<port>/ ON YOUR OWN COMPUTER ("localhost"; nothing is sent over the internet, and
other computers cannot connect).  The page draws the turbine with your graphics card (three.js,
MIT license, shipped inside windviz so it works offline) and asks this program for numbers:
  GET  /            the page (static/index.html; static/farm.html for the farm view of level 12)
  GET  /static/...  its script and the three.js library
  GET  /scene.json  the turbine: meshes and where the rotor sits (sent once)
  GET  /setup.json  the source's signals and settings, and what is unlocked
  GET  /stream      the frames, about 30 per second (Server-Sent Events: one JSON line each)
  POST /control     the page's buttons and sliders -> Engine.control
In a GitHub Codespace the port is forwarded and the page opens in your own browser.
Stop it with Ctrl+C in the terminal (closing the terminal stops it too).
Packages: standard library.
"""

import json
import socket
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

STATIC = Path(__file__).resolve().parent / "static"
FILES = {"index.html": "text/html; charset=utf-8", "live.js": "text/javascript; charset=utf-8",
         "three.module.min.js": "text/javascript; charset=utf-8",
         "OrbitControls.js": "text/javascript; charset=utf-8", "live.css": "text/css; charset=utf-8",
         "farm.html": "text/html; charset=utf-8", "farm.js": "text/javascript; charset=utf-8",
         "farm.css": "text/css; charset=utf-8",
         # Fira Sans (SIL OFL 1.1), packed by tools/make_fonts.py: the one font of every page and canvas
         "fonts/FiraSans-Regular.woff": "font/woff", "fonts/FiraSans-Italic.woff": "font/woff",
         "fonts/FiraSans-Bold.woff": "font/woff", "fonts/OFL.txt": "text/plain; charset=utf-8"}
FRAME_S = 1.0 / 30.0          # seconds between frames sent to the page


def free_port(first):
    """The first free port from `first` on (localhost only)."""
    for p in range(first, first + 50):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            try:
                s.bind(("127.0.0.1", p))
                return p
            except OSError:
                continue
    raise OSError("no free port in %d-%d" % (first, first + 49))


def make_handler(scene, setup, engine):
    scene_bytes = json.dumps(scene, separators=(",", ":")).encode("utf-8")
    # the page: the one-turbine view (index.html), or the farm view (farm.html, level 12)
    page = "farm.html" if setup().get("page") == "farm" else "index.html"

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):          # keep the terminal narrative clean
            pass

        def _send(self, body, ctype, code=200):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = self.path.split("?")[0]
            if path in ("/", "/index.html", "/farm.html"):
                self._send((STATIC / page).read_bytes(), FILES[page])
            elif path.startswith("/static/") and path[8:] in FILES:
                self._send((STATIC / path[8:]).read_bytes(), FILES[path[8:]])
            elif path == "/scene.json":
                self._send(scene_bytes, "application/json")
            elif path == "/setup.json":
                self._send(json.dumps(setup()).encode("utf-8"), "application/json")
            elif path == "/stream":
                self._stream()
            else:
                self._send(b"not found", "text/plain", 404)

        def _stream(self):
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            try:
                while True:
                    f = engine.take_frame()      # latest state + min/max since the last frame
                    if f is not None:
                        self.wfile.write(b"data: " + json.dumps(f).encode("utf-8") + b"\n\n")
                        self.wfile.flush()
                    time.sleep(FRAME_S)
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                return                                  # the page was closed or reloaded

        def do_POST(self):
            if self.path != "/control":
                return self._send(b"not found", "text/plain", 404)
            n = int(self.headers.get("Content-Length", 0))
            try:
                msg = json.loads(self.rfile.read(n).decode("utf-8"))
                reply = engine.control(msg)
            except ValueError as e:
                reply = "bad message: %s" % e
            self._send(json.dumps({"reply": reply}).encode("utf-8"), "application/json")

    return Handler


def serve(scene, setup, engine, port=8765, open_browser=True, ready=None):
    """Serve the live view until Ctrl+C.  scene: windviz.live.mesh.scene(...); setup: a function
    returning the setup dict (signals, settings, unlocked capabilities); engine: a started or
    unstarted windviz.live.engine.Engine.  Returns the address it served."""
    port = free_port(port)
    httpd = ThreadingHTTPServer(("127.0.0.1", port), make_handler(scene, setup, engine))
    httpd.daemon_threads = True
    url = "http://127.0.0.1:%d/" % port
    if engine._thread is None:
        engine.start()
    if ready:
        ready(url)
    if open_browser:
        threading.Timer(0.5, webbrowser.open, args=(url,)).start()
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        engine.stop()
        httpd.server_close()
    return url
