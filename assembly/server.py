"""A small local web server: the control page for the agent and an operator page for you.

The simulation (Isaac Sim) runs on the main thread. The server runs in a background
thread and only exchanges messages with the main thread through Shared.
"""
from __future__ import annotations

import json
import queue
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

WEB_DIR = Path(__file__).resolve().parent.parent / "web"


class Request:
    def __init__(self, kind: str, payload: dict):
        self.kind, self.payload = kind, payload
        self.reply: dict | None = None
        self.event = threading.Event()

    def respond(self, reply: dict):
        self.reply = reply
        self.event.set()


class Shared:
    def __init__(self):
        self.lock = threading.Lock()
        self.frames: dict[str, bytes] = {}
        self.agent_state: dict = {}
        self.operator_state: dict = {}
        self.inbox: "queue.Queue[Request]" = queue.Queue()

    def ask(self, kind: str, payload: dict, timeout: float = 3.0) -> dict:
        req = Request(kind, payload)
        self.inbox.put(req)
        if not req.event.wait(timeout):
            return {"ok": False, "error": "simulator did not answer"}
        return req.reply or {"ok": False, "error": "no reply"}


class Handler(BaseHTTPRequestHandler):
    server_version = "SkydiveCarAssembly/1.0"
    shared: Shared = None  # set by make_server

    def log_message(self, fmt, *args):  # keep the terminal quiet
        pass

    def _send(self, code: int, body: bytes, ctype: str):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            pass

    def _json(self, obj: dict, code: int = 200):
        self._send(code, json.dumps(obj, ensure_ascii=False).encode("utf-8"), "application/json; charset=utf-8")

    def do_GET(self):
        path = self.path.split("?", 1)[0]
        if path in ("/", "/index.html"):
            return self._file("index.html")
        if path in ("/operator", "/operator.html"):
            return self._file("operator.html")
        if path.startswith("/frame/") and path.endswith(".jpg"):
            view = path[len("/frame/"):-4]
            with self.shared.lock:
                jpg = self.shared.frames.get(view)
            if jpg is None:
                return self._send(404, b"no such view", "text/plain")
            return self._send(200, jpg, "image/jpeg")
        if path == "/api/state":
            with self.shared.lock:
                return self._json(self.shared.agent_state)
        if path == "/api/operator":
            with self.shared.lock:
                return self._json(self.shared.operator_state)
        self._send(404, b"not found", "text/plain")

    def do_POST(self):
        path = self.path.split("?", 1)[0]
        routes = {"/api/command": "command", "/api/stop": "stop", "/api/done": "done", "/api/reset": "reset"}
        if path not in routes:
            return self._send(404, b"not found", "text/plain")
        try:
            n = min(int(self.headers.get("Content-Length") or 0), 10_000)
            payload = json.loads(self.rfile.read(n) or b"{}")
            if not isinstance(payload, dict):
                raise ValueError
        except ValueError:
            return self._json({"ok": False, "error": "bad JSON"}, 400)
        self._json(self.shared.ask(routes[path], payload))

    def _file(self, name: str):
        p = WEB_DIR / name
        if not p.is_file():
            return self._send(404, b"missing page", "text/plain")
        self._send(200, p.read_bytes(), "text/html; charset=utf-8")


def make_server(shared: Shared, host: str, port: int) -> ThreadingHTTPServer:
    handler = type("BoundHandler", (Handler,), {"shared": shared})
    srv = ThreadingHTTPServer((host, port), handler)
    srv.daemon_threads = True
    return srv
