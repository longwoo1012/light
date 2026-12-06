#!/usr/bin/env python3
"""Local standard-library SSE relay for Python trajectories -> robot_viewer.

Run this first:
    python trajectory_server.py

The browser subscribes to /events and each trajectory script POSTs JSON to
/pose. No third-party Python package is required.
"""

from __future__ import annotations

import json
import queue
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any


HOST = "127.0.0.1"
PORT = 8765
JOINT_NAMES = tuple(f"Joint_{index}" for index in range(1, 8))
SUBSCRIBERS: set[queue.Queue[str]] = set()
SUBSCRIBERS_LOCK = threading.Lock()


def broadcast(message: dict[str, Any]) -> None:
    payload = f"data: {json.dumps(message, ensure_ascii=False, separators=(',', ':'))}\n\n"
    with SUBSCRIBERS_LOCK:
        subscribers = list(SUBSCRIBERS)
    for subscriber in subscribers:
        try:
            subscriber.put_nowait(payload)
        except queue.Full:
            pass


class Handler(BaseHTTPRequestHandler):
    # Pose publishers use one request per connection. HTTP/1.0 avoids the
    # keep-alive read that can race with urllib closing its socket.
    protocol_version = "HTTP/1.0"

    def handle(self) -> None:
        try:
            super().handle()
        except (ConnectionResetError, BrokenPipeError, TimeoutError):
            # A browser or urllib client closing its socket is normal.
            self.close_connection = True

    def log_message(self, format: str, *args: Any) -> None:
        print(f"[{self.address_string()}] {format % args}")

    def _headers(self, content_type: str, length: int | None = None, keep_alive: bool = False) -> None:
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Connection", "keep-alive" if keep_alive else "close")
        self.send_header("Content-Type", content_type)
        if length is not None:
            self.send_header("Content-Length", str(length))

    def do_OPTIONS(self) -> None:
        self.send_response(204)
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.end_headers()

    def do_GET(self) -> None:
        if self.path == "/health":
            body = json.dumps({"ok": True, "subscribers": len(SUBSCRIBERS)}).encode()
            self.send_response(200)
            self._headers("application/json", len(body))
            self.end_headers()
            self.wfile.write(body)
            return

        if self.path != "/events":
            self.send_error(404)
            return

        subscriber: queue.Queue[str] = queue.Queue(maxsize=120)
        with SUBSCRIBERS_LOCK:
            SUBSCRIBERS.add(subscriber)
        self.send_response(200)
        self._headers("text/event-stream", keep_alive=True)
        self.end_headers()
        try:
            self.wfile.write(b": connected\n\n")
            self.wfile.flush()
            while True:
                try:
                    payload = subscriber.get(timeout=15)
                except queue.Empty:
                    payload = ": keepalive\n\n"
                self.wfile.write(payload.encode("utf-8"))
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, TimeoutError):
            pass
        finally:
            with SUBSCRIBERS_LOCK:
                SUBSCRIBERS.discard(subscriber)

    def do_POST(self) -> None:
        if self.path != "/pose":
            self.send_error(404)
            return
        # urllib.request closes each publisher request after reading the
        # response. Do not let BaseHTTPRequestHandler wait for another
        # request on that socket; otherwise a normal client close is logged
        # as ConnectionResetError on the next read.
        self.close_connection = True
        try:
            size = int(self.headers.get("Content-Length", "0"))
            message = json.loads(self.rfile.read(size))
            joints = message.get("joints")
            if message.get("type", "pose") != "pose" or not isinstance(joints, dict):
                raise ValueError("body must contain type=pose and joints")
            clean_joints = {name: float(joints[name]) for name in JOINT_NAMES if name in joints}
            if len(clean_joints) != len(JOINT_NAMES):
                raise ValueError(f"joints must contain {', '.join(JOINT_NAMES)}")
            message["type"] = "pose"
            message["joints"] = clean_joints
            broadcast(message)
            body = b"{\"ok\":true}"
            self.send_response(202)
            self._headers("application/json", len(body))
            self.end_headers()
            self.wfile.write(body)
        except (ValueError, TypeError, json.JSONDecodeError) as error:
            body = json.dumps({"ok": False, "error": str(error)}).encode()
            self.send_response(400)
            self._headers("application/json", len(body))
            self.end_headers()
            self.wfile.write(body)


if __name__ == "__main__":
    print(f"trajectory server: http://{HOST}:{PORT}")
    print("POST /pose  -> browser SSE clients at /events")
    ThreadingHTTPServer((HOST, PORT), Handler).serve_forever()
