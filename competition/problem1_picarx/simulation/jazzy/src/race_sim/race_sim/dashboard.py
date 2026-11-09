"""Read-only localhost monitor; works in a Windows browser with WSL ROS nodes."""

import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Lock, Thread


class Dashboard:
    def __init__(self, port=8090):
        self.lock = Lock()
        self.state = b"{}"
        self.jpeg = b""
        self.lane_jpeg = b""
        page = Path(__file__).with_name("dashboard.html").read_bytes()
        owner = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                path = self.path.split("?")[0]
                with owner.lock:
                    data, content_type = {
                        "/": (page, "text/html; charset=utf-8"),
                        "/api/state": (owner.state, "application/json"),
                        "/camera.jpg": (owner.jpeg, "image/jpeg"),
                        "/lane.jpg": (owner.lane_jpeg, "image/jpeg"),
                    }.get(path, (b"Not found", "text/plain"))
                self.send_response(
                    200
                    if path in ("/", "/api/state", "/camera.jpg", "/lane.jpg")
                    else 404
                )
                self.send_header("Content-Type", content_type)
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                try:
                    self.wfile.write(data)
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def log_message(self, *args):
                pass

        self.server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
        self.server.daemon_threads = True
        self.thread = Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def update(self, state, course, jpeg, backend):
        course = {
            key: value for key, value in course.items() if not key.startswith("_")
        }
        with self.lock:
            self.state = json.dumps(
                {
                    "race": state,
                    "course": course,
                    "backend": backend,
                    "lane_debug": bool(self.lane_jpeg),
                },
                ensure_ascii=False,
            ).encode("utf-8")
            self.jpeg = jpeg

    def update_lane(self, jpeg):
        with self.lock:
            self.lane_jpeg = jpeg

    def close(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2)
