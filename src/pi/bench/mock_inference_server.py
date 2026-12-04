"""Local stand-in for the ML team's FastAPI inference server.

For offline benchmarks of issue #19 only. This server never runs on the suit.
Mirrors the routes and response format of macexo/exoskeleton-ml archive/2025-26/scripts/server.py (GET /health, POST /predict_msgpack) without loading the ONNX model.
"""

from __future__ import annotations

import argparse
import json
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import msgpack

_HEALTH_PATH = "/health"
_PREDICT_PATH = "/predict_msgpack"
_WINDOW_LEN = 5236  # 187 timesteps x 28 features, row-major
_MSGPACK = "application/x-msgpack"


class _Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def setup(self):
        super().setup()
        # Without TCP_NODELAY, keep-alive requests stall about 40 ms from
        # Nagle's algorithm interacting with delayed ACK. The real uvicorn
        # server already sets TCP_NODELAY.
        self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.server.owner._note_connection()

    def handle(self):
        try:
            super().handle()
        except OSError:
            # The peer hung up, or stop() closed an idle keep-alive socket.
            return

    def log_message(self, format, *args):
        pass

    def do_GET(self):
        if self.path.split("?", 1)[0] != _HEALTH_PATH:
            self._send(404, b"")
            return
        body = json.dumps({"status": "ok"}).encode("utf-8")
        self._send(200, body, content_type="application/json")

    def do_POST(self):
        path = self.path.split("?", 1)[0]
        payload = self._read_body()
        if payload is None:
            self.close_connection = True
        if path != _PREDICT_PATH:
            self._send(404, b"", close=payload is None)
            return
        if payload is None or not _is_window(payload):
            self.server.owner._note_request()
            self._send(400, b"expected a list of 5236 floats", close=payload is None)
            return
        delay_s = self.server.owner.delay_s
        time.sleep(delay_s)
        body = msgpack.packb({
            "hip_left": 0.1,
            "hip_right": 0.3,
            "knee_left": 0.2,
            "knee_right": 0.4,
            "inference_ms": round(delay_s * 1000.0, 3),
        })
        self.server.owner._note_request()
        self._send(200, body)

    def _read_body(self) -> bytes | None:
        """Read exactly Content-Length bytes, or None if the body is unframed."""
        header = self.headers.get("Content-Length")
        if header is None:
            return None
        try:
            length = int(header.strip())
        except (AttributeError, ValueError):
            return None
        if length < 0:
            return None
        payload = self.rfile.read(length)
        if len(payload) != length:
            return None
        return payload

    def _send(self, status: int, payload: bytes, close: bool = False, content_type: str | None = None):
        self.send_response(status)
        if content_type is None:
            if status == 200:
                content_type = _MSGPACK
            elif payload:
                content_type = "text/plain; charset=utf-8"
        if content_type is not None:
            self.send_header("Content-Type", content_type)
        if close:
            self.send_header("Connection", "close")
        self.send_header("Content-Length", str(len(payload)))
        self.end_headers()
        if payload:
            self.wfile.write(payload)


def _is_window(payload: bytes) -> bool:
    try:
        data = msgpack.unpackb(payload, raw=False)
    except Exception:
        return False
    return isinstance(data, list) and len(data) == _WINDOW_LEN


class _Server(ThreadingHTTPServer):
    # Handler threads are daemons, so a keep-alive connection blocked in
    # readline cannot keep the process alive after stop().
    daemon_threads = True

    def __init__(self, server_address, owner: MockInferenceServer):
        self.owner = owner
        super().__init__(server_address, _Handler)

    def process_request(self, request, client_address):
        self.owner._track_socket(request)
        super().process_request(request, client_address)

    def process_request_thread(self, request, client_address):
        try:
            super().process_request_thread(request, client_address)
        finally:
            self.owner._untrack_socket(request)


class MockInferenceServer:
    """In-process inference server. Use as a context manager, or start/stop."""

    def __init__(self, host: str = "127.0.0.1", port: int = 0, delay_s: float = 0.001):
        self.delay_s = delay_s
        self._host = host
        self._lock = threading.Lock()
        self._request_count = 0
        self._connection_count = 0
        self._sockets: set[socket.socket] = set()
        self._stopped = False
        self._httpd = _Server((host, port), self)
        self._thread: threading.Thread | None = None

    def _note_connection(self):
        with self._lock:
            self._connection_count += 1

    def _note_request(self):
        with self._lock:
            self._request_count += 1

    def _track_socket(self, conn: socket.socket):
        with self._lock:
            self._sockets.add(conn)

    def _untrack_socket(self, conn: socket.socket):
        with self._lock:
            self._sockets.discard(conn)

    @property
    def request_count(self) -> int:
        with self._lock:
            return self._request_count

    @property
    def connection_count(self) -> int:
        with self._lock:
            return self._connection_count

    @property
    def port(self) -> int:
        return int(self._httpd.server_address[1])

    @property
    def base_url(self) -> str:
        return f"http://{self._host}:{self.port}"

    def start(self):
        """Serve in a daemon thread. A second call while running does nothing."""
        with self._lock:
            if self._stopped:
                raise RuntimeError("MockInferenceServer cannot be restarted")
            if self._thread is not None:
                return
            self._thread = threading.Thread(
                target=self._httpd.serve_forever,
                kwargs={"poll_interval": 0.05},
                name="mock-inference-server",
                daemon=True,
            )
            self._thread.start()

    def stop(self):
        """Stop accepting connections and close the listening socket."""
        with self._lock:
            if self._stopped:
                return
            self._stopped = True
        thread = self._thread
        if thread is not None and thread.is_alive():
            self._httpd.shutdown()
        with self._lock:
            open_sockets = list(self._sockets)
        for conn in open_sockets:
            try:
                # Unblock handlers waiting on a keep-alive read.
                conn.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        self._httpd.server_close()
        if thread is not None:
            thread.join(timeout=2)

    def __enter__(self) -> MockInferenceServer:
        self.start()
        return self

    def __exit__(self, exc_type, exc, tb):
        self.stop()


def main(argv: list[str] | None = None):
    parser = argparse.ArgumentParser(
        description="Offline mock inference server for issue #19 benchmarks.",
    )
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--delay-ms", type=float, default=1.0)
    args = parser.parse_args(argv)
    server = MockInferenceServer(port=args.port, delay_s=args.delay_ms / 1000.0)
    try:
        server.start()
        print(server.base_url, flush=True)
        while True:
            time.sleep(0.5)
    except KeyboardInterrupt:
        print(flush=True)
    finally:
        server.stop()


if __name__ == "__main__":
    main()
