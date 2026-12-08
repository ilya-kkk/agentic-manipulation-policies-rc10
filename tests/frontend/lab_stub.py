"""Local stand-in for the bridge and the agent control server.

The dashboard under test talks to this process. It records whether Stop
reached episode cancel, and it never has to touch the shared simulator.
"""
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse


# Larger than the dashboard's 64 KiB stream read, so one frame is forwarded
# instead of waiting for the socket read to fill.
JPEG = (Path(__file__).resolve().parent / "camera_frame.jpg").read_bytes()


class LabStub:
    def __init__(self):
        self.lock = threading.Lock()
        self.calls = []
        self.episode_status = "READY"
        self.generation = 1
        self.perception = None
        self._httpd = None
        self.base = ""

    def hit(self, method, path):
        with self.lock:
            self.calls.append((method, path))

    def paths(self, method=None):
        with self.lock:
            if method is None:
                return [path for _method, path in self.calls]
            return [path for called, path in self.calls if called == method]

    def start(self):
        stub = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, fmt, *args):
                return

            def _json(self, code, payload):
                body = json.dumps(payload).encode()
                self.send_response(code)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def _read(self):
                length = int(self.headers.get("Content-Length") or 0)
                if length:
                    self.rfile.read(length)

            def do_GET(self):
                path = urlparse(self.path).path
                stub.hit("GET", path)
                if path == "/health":
                    self._json(200, {"ok": True})
                elif path == "/tasks/active":
                    self._json(200, {"task": None})
                elif path == "/run-options":
                    recipe = Path(__file__).resolve().parents[2] / "agent/rc10_amp/comparable.json"
                    self._json(200, {"comparable": json.loads(recipe.read_text()),
                         "limits": {"turn_limit": 30, "wall_s": 450, "budget_usd": 2},
                         "benchmark": {"available": True, "slots": [
                        {"seed": 4, "scene_id": "bin-transfer", "policy": "fixture",
                         "instruction": "Fixed transfer task"}]}, "default_model": "qwen3.8-flash", "models": {
                        "qwen3.8-flash": {"levels": ["low", "xhigh"], "default": "xhigh"},
                        "gemini-4-argon": {"levels": ["low", "medium", "high"], "default": "high"},
                    }})
                elif path == "/api/dashboard/telemetry":
                    cameras = {
                        name: {"fps": 0.0, "fresh": False, "width": 1, "height": 1, "has_depth": False, "age_s": None}
                        for name in ("wrist", "j1_mount", "scene")
                    }
                    self._json(200, {
                        "ok": True, "mode": "ready", "activity": "idle", "motions": 0, "last": None,
                        "joints": {}, "tcp": [0.4, 0.0, 0.3, 0, 0, 0, 1],
                        "gripper": {"cmd": None, "measured": None, "gap_m": None},
                        "cameras": cameras, "highlight": None, "recording": False,
                        "episode": {"status": stub.episode_status, "episode_id": "", "generation": stub.generation, "reason": ""},
                        "stamp": 0,
                    })
                elif path == "/api/dashboard/scene":
                    self._json(200, {
                        "source": "planning_scene", "objects": [], "attached": [],
                        "trajectory": None, "cameras": {},
                    })
                elif path == "/api/dashboard/cloud":
                    self._json(200, {"counts": {}, "xyz": [], "rgb": []})
                elif path == "/api/dashboard/description":
                    body = b'<?xml version="1.0"?><robot name="rc10"><link name="base_link"/></robot>'
                    self.send_response(200)
                    self.send_header("Content-Type", "application/xml")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                elif path == "/api/dashboard/perception":
                    if stub.perception is None:
                        self._json(404, {"message": "not found"})
                    else:
                        self._json(200, stub.perception)
                elif path.startswith("/api/dashboard/stream/"):
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    frame = (
                        f"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: {len(JPEG)}\r\n\r\n".encode()
                        + JPEG + b"\r\n"
                    )
                    try:
                        while True:
                            self.wfile.write(frame)
                            self.wfile.flush()
                            time.sleep(0.3)
                    except (BrokenPipeError, ConnectionResetError, TimeoutError):
                        return
                else:
                    self._json(404, {"message": "not found"})

            def do_POST(self):
                path = urlparse(self.path).path
                self._read()
                stub.hit("POST", path)
                if path == "/_episode/cancel":
                    stub.episode_status = "CANCELLED"
                    stub.generation += 1
                    self._json(200, {
                        "ok": True, "status": "CANCELLED", "motion_stopped": True,
                        "cancelled": True, "message": "episode cancelled",
                    })
                elif path == "/api/stop":
                    self._json(200, {
                        "ok": True, "status": "RUNNING",
                        "message": "agent stop left the episode open",
                    })
                else:
                    self._json(404, {"message": "not found"})

        self._httpd = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.base = f"http://127.0.0.1:{self._httpd.server_address[1]}"
        threading.Thread(target=self._httpd.serve_forever, daemon=True).start()
        return self.base

    def close(self):
        if self._httpd is not None:
            self._httpd.shutdown()
            self._httpd.server_close()
