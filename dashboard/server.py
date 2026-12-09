#!/usr/bin/env python3
"""
QNX AEB-Guard Host Web Digital Cockpit Server (Zero external dependencies — Python 3 stdlib only).

Connects to the running QNX 8.0 VM over io-sock TCP forwarding:
  - 127.0.0.1:9000 -> live 20 Hz JSON telemetry stream from aeb_guard
  - 127.0.0.1:9001 -> live fault-injection, scenario, mode & ISMR black-box commands

Serves the interactive 2D ADAS Cockpit UI on http://127.0.0.1:8080
"""

from __future__ import annotations

import argparse
import http.server
import json
import os
import queue
import socket
import threading
import time
from pathlib import Path
from urllib.parse import urlparse

DASH_DIR = Path(__file__).resolve().parent


class QNXBridge:
    """Maintains a resilient TCP telemetry reader and broadcasts snapshots to SSE clients."""

    def __init__(self, host: str, telem_port: int, ctrl_port: int) -> None:
        self.host = host
        self.telem_port = telem_port
        self.ctrl_port = ctrl_port
        self.latest: dict | None = None
        self.connected = False
        self._lock = threading.Lock()
        self._subscribers: list[queue.Queue[str]] = []
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._reader_loop, daemon=True)
        self._thread.start()

    def subscribe(self) -> queue.Queue[str]:
        q: queue.Queue[str] = queue.Queue(maxsize=32)
        with self._lock:
            self._subscribers.append(q)
        return q

    def unsubscribe(self, q: queue.Queue[str]) -> None:
        with self._lock:
            if q in self._subscribers:
                self._subscribers.remove(q)

    def _broadcast(self, line: str) -> None:
        with self._lock:
            dead = []
            for q in self._subscribers:
                try:
                    if q.full():
                        q.get_nowait()
                    q.put_nowait(line)
                except Exception:
                    dead.append(q)
            for q in dead:
                self._subscribers.remove(q)

    def _reader_loop(self) -> None:
        while not self._stop.is_set():
            sock = None
            try:
                sock = socket.create_connection((self.host, self.telem_port), timeout=3.0)
                sock.settimeout(3.0)
                self.connected = True
                buf = b""
                while not self._stop.is_set():
                    chunk = sock.recv(4096)
                    if not chunk:
                        break
                    buf += chunk
                    while b"\n" in buf:
                        raw, buf = buf.split(b"\n", 1)
                        line = raw.decode("utf-8", "replace").strip()
                        if not line:
                            continue
                        try:
                            parsed = json.loads(line)
                            parsed["qnx_connected"] = True
                            self.latest = parsed
                            self._broadcast(json.dumps(parsed))
                        except json.JSONDecodeError:
                            pass
            except Exception:
                self.connected = False
                self._broadcast(json.dumps({"qnx_connected": False}))
                time.sleep(0.75)
            finally:
                if sock is not None:
                    try:
                        sock.close()
                    except Exception:
                        pass

    def send_cmd(self, cmd: str) -> str:
        with socket.create_connection((self.host, self.ctrl_port), timeout=3.0) as s:
            s.settimeout(3.0)
            s.sendall((cmd.strip() + "\n").encode("utf-8"))
            chunks = []
            while True:
                data = s.recv(16384)
                if not data:
                    break
                chunks.append(data)
            return b"".join(chunks).decode("utf-8", "replace").strip()


def make_handler(bridge: QNXBridge):
    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, fmt: str, *args) -> None:
            return  # quiet console

        def _send_bytes(self, code: int, body: bytes, ctype: str, extra_headers: dict[str, str] | None = None) -> None:
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            if extra_headers:
                for k, v in extra_headers.items():
                    self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self) -> None:
            path = urlparse(self.path).path
            if path in ("/", "/index.html"):
                html = (DASH_DIR / "index.html").read_bytes()
                self._send_bytes(200, html, "text/html; charset=utf-8")
                return

            if path == "/api/status":
                payload = bridge.latest or {"qnx_connected": bridge.connected}
                self._send_bytes(200, json.dumps(payload).encode("utf-8"), "application/json")
                return

            if path == "/api/ismr":
                try:
                    raw = bridge.send_cmd("ISMR")
                    events = []
                    for ln in raw.splitlines():
                        ln = ln.strip()
                        if not ln:
                            continue
                        try:
                            events.append(json.loads(ln))
                        except json.JSONDecodeError:
                            pass
                    self._send_bytes(200, json.dumps({"events": events}).encode("utf-8"), "application/json")
                except Exception as exc:
                    self._send_bytes(502, json.dumps({"error": str(exc), "events": []}).encode("utf-8"), "application/json")
                return

            if path == "/api/ismr.jsonl":
                try:
                    raw = bridge.send_cmd("ISMR")
                    body = (raw + "\n") if raw else ""
                    self._send_bytes(
                        200,
                        body.encode("utf-8"),
                        "application/x-ndjson",
                        {"Content-Disposition": 'attachment; filename="qnx-aeb-guard-ismr.jsonl"'},
                    )
                except Exception as exc:
                    self._send_bytes(502, str(exc).encode("utf-8"), "text/plain")
                return

            if path == "/events":
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-cache")
                self.send_header("Connection", "keep-alive")
                self.end_headers()
                q = bridge.subscribe()
                try:
                    if bridge.latest:
                        self.wfile.write(f"data: {json.dumps(bridge.latest)}\n\n".encode("utf-8"))
                        self.wfile.flush()
                    while True:
                        try:
                            msg = q.get(timeout=2.0)
                            self.wfile.write(f"data: {msg}\n\n".encode("utf-8"))
                            self.wfile.flush()
                        except queue.Empty:
                            self.wfile.write(b": ping\n\n")
                            self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
                finally:
                    bridge.unsubscribe(q)
                return

            self._send_bytes(404, b"Not Found", "text/plain")

        def do_POST(self) -> None:
            path = urlparse(self.path).path
            if path == "/api/cmd":
                try:
                    length = int(self.headers.get("Content-Length", "0"))
                except ValueError:
                    self._send_bytes(400, b'{"error":"invalid content-length"}', "application/json")
                    return
                if length < 0:
                    self._send_bytes(400, b'{"error":"invalid content-length"}', "application/json")
                    return
                body = self.rfile.read(min(length, 4096)).decode("utf-8", "replace")
                try:
                    req = json.loads(body) if body else {}
                    cmd = str(req.get("cmd", "")).strip()
                    if not cmd:
                        self._send_bytes(400, b'{"error":"empty cmd"}', "application/json")
                        return
                    resp = bridge.send_cmd(cmd)
                    self._send_bytes(200, (resp or '{"ok":true}').encode("utf-8"), "application/json")
                except Exception as exc:
                    self._send_bytes(502, json.dumps({"error": str(exc)}).encode("utf-8"), "application/json")
                return
            self._send_bytes(404, b"Not Found", "text/plain")

    return Handler


def main() -> None:
    parser = argparse.ArgumentParser(description="QNX AEB-Guard Host Web Cockpit")
    parser.add_argument("--bind", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--qnx-host", default="127.0.0.1")
    parser.add_argument("--telem-port", type=int, default=9000)
    parser.add_argument("--ctrl-port", type=int, default=9001)
    args = parser.parse_args()

    bridge = QNXBridge(args.qnx_host, args.telem_port, args.ctrl_port)
    srv = http.server.ThreadingHTTPServer((args.bind, args.port), make_handler(bridge))
    print(f"[dashboard] QNX AEB-Guard Cockpit live at http://{args.bind}:{args.port} "
          f"(QNX io-sock -> {args.qnx_host}:{args.telem_port}/{args.ctrl_port})", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        srv.server_close()


if __name__ == "__main__":
    main()
