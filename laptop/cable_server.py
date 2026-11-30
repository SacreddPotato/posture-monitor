"""Local control page for the ESP32-CAM cable link.

    py laptop/cable_server.py                    # first USB-serial adapter (COM6 here), page at http://127.0.0.1:8000/
    py laptop/cable_server.py --port COM6
    py laptop/cable_server.py --port socket://127.0.0.1:7777   # board_emulator.py instead of the board

Settings: laptop/cable_config.toml. Needs Python 3.12+ and pyserial (laptop/requirements.txt).
The page shows the camera stream, the HC-SR04 reading, the LCD and buzzer controls, the board's
status and log, all over the serial cable. It listens on 127.0.0.1 only, and nothing is recorded:
the server keeps the newest camera frame in memory, nothing on disk.

HTTP API (used by the page; also handy for scripts on this PC):
    GET  /                  the control page (laptop/panel.html)
    GET  /stream.mjpg       MJPEG stream; the board sends video only while someone watches
    GET  /frame.jpg         newest frame
    GET  /api/state         link, board status, sensor and video info (JSON)
    GET  /api/log?after=N   log lines after number N (JSON)
    POST /api/cmd           JSON {"cmd": "lcd", "l1": "...", "l2": "..."} etc., forwarded to the board
    POST /api/link          JSON {"action": "renegotiate" | "reconnect" | "baud", "rate": 921600}
POSTs must be Content-Type: application/json (blocks other web pages from sending commands).
"""

from __future__ import annotations

import argparse
import json
import sys
import time
import tomllib
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cable_link import LinkConfig, LinkManager  # noqa: E402

HERE = Path(__file__).resolve().parent
PANEL = HERE / "panel.html"

# Commands the page may send, with the fields each may carry (the board checks the values again).
ALLOWED = {
    "lcd": {"l1", "l2", "beep"},
    "screen": {"mode"},
    "buzz": {"pattern", "ms", "count"},
    "us": {"mode"},
    "camera": {"size", "q"},
    "stream": {"fps"},
    "status": set(),
    "hello": set(),
    "reboot": set(),
}


def load_config(path: Path) -> dict:
    if not path.exists():
        return {}
    with path.open("rb") as f:
        return tomllib.load(f)


class PanelServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = False  # on Windows reuse would let two servers share the port silently

    def __init__(self, addr, link: LinkManager):
        super().__init__(addr, Handler)
        self.link = link
        self.allowed_hosts = {f"127.0.0.1:{addr[1]}", f"localhost:{addr[1]}", f"[::1]:{addr[1]}"}


class Handler(BaseHTTPRequestHandler):
    server_version = "cable_server/1"
    protocol_version = "HTTP/1.1"

    def log_message(self, fmt, *args):  # quiet: the page polls twice a second
        pass

    @property
    def link(self) -> LinkManager:
        return self.server.link

    def _host_ok(self) -> bool:
        # Only requests addressed to this PC by name (no DNS-rebinding tricks from web pages).
        if self.headers.get("Host", "") in self.server.allowed_hosts:
            return True
        self._send(HTTPStatus.FORBIDDEN, b"Forbidden host\n", "text/plain")
        return False

    def _send(self, code: int, body: bytes, ctype: str, extra: dict | None = None) -> None:
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.end_headers()
        self.wfile.write(body)

    def _json(self, value, code: int = 200) -> None:
        self._send(code, json.dumps(value).encode(), "application/json")

    def do_GET(self):
        if not self._host_ok():
            return
        url = urlsplit(self.path)
        if url.path in ("/", "/index.html"):
            try:
                self._send(200, PANEL.read_bytes(), "text/html; charset=utf-8")
            except OSError as exc:
                self._send(500, f"panel.html missing: {exc}\n".encode(), "text/plain")
        elif url.path == "/api/state":
            self._json(self.link.snapshot())
        elif url.path == "/api/log":
            try:
                after = int(parse_qs(url.query).get("after", ["0"])[0])
            except ValueError:
                after = 0
            last, lines = self.link.log_since(after)
            self._json({"last": last, "lines": lines})
        elif url.path == "/frame.jpg":
            frame = self.link.latest_frame()
            if frame is None:
                self._send(404, b"No frame yet\n", "text/plain")
            else:
                self._send(200, frame.jpeg, "image/jpeg")
        elif url.path == "/stream.mjpg":
            self._stream()
        elif url.path == "/favicon.ico":
            self._send(204, b"", "image/x-icon")
        else:
            self._send(404, b"Not found\n", "text/plain")

    def _stream(self) -> None:
        self.close_connection = True
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        last = None
        with self.link.video_consumer():
            try:
                while True:
                    frame = self.link.wait_frame(last, timeout=10.0)
                    if frame is None:
                        continue  # no video yet (link not ready, or the board is busy)
                    last = frame.seq
                    head = (f"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: {len(frame.jpeg)}\r\n"
                            f"X-Frame: {frame.frame_no}\r\n\r\n").encode()
                    self.wfile.write(head + frame.jpeg + b"\r\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
                pass  # the viewer left

    def _read_json(self) -> dict | None:
        if self.headers.get("Content-Type", "").split(";")[0].strip() != "application/json":
            self._json({"ok": False, "msg": "Use Content-Type: application/json"}, 415)
            return None
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if length > 4096:
                raise ValueError("too long")
            value = json.loads(self.rfile.read(length) or b"{}")
            if not isinstance(value, dict):
                raise ValueError("not an object")
            return value
        except ValueError as exc:
            self._json({"ok": False, "msg": f"Bad request: {exc}"}, 400)
            return None

    def do_POST(self):
        if not self._host_ok():
            return
        url = urlsplit(self.path)
        body = self._read_json()
        if body is None:
            return
        if url.path == "/api/cmd":
            cmd = str(body.get("cmd", ""))
            if cmd not in ALLOWED:
                self._json({"ok": False, "msg": f"Unknown command {cmd!r}"}, 400)
                return
            params = {"cmd": cmd}
            for key, value in body.items():
                if key == "cmd":
                    continue
                if key not in ALLOWED[cmd] or not isinstance(value, (str, int, float, bool)):
                    self._json({"ok": False, "msg": f"Field {key!r} not allowed for {cmd}"}, 400)
                    return
                params[key] = int(value) if isinstance(value, bool) else value
            reply = self.link.command(params)
            if cmd == "stream" and "fps" in params and reply.get("ok"):
                self.link.cfg.fps_cap = int(params["fps"])  # kept when the server turns video on again
            self._json(reply)
        elif url.path == "/api/link":
            action = body.get("action")
            if action == "renegotiate":
                self.link.request_renegotiate()
                self._json({"ok": True, "msg": "Trying the faster rates again."})
            elif action == "reconnect":
                self.link.request_reconnect()
                self._json({"ok": True, "msg": "Reopening the port."})
            elif action == "baud":
                try:
                    rate = int(body.get("rate", 0))
                except (TypeError, ValueError):
                    rate = 0
                if rate not in (self.link.cfg.boot_baud, *self.link.cfg.try_bauds, 230400):
                    self._json({"ok": False, "msg": "Rate not offered."}, 400)
                    return
                self.link.request_baud(rate)
                self._json({"ok": True, "msg": f"Switching to {rate} baud."})
            else:
                self._json({"ok": False, "msg": "Unknown action."}, 400)
        else:
            self._send(404, b"Not found\n", "text/plain")


def main() -> int:
    ap = argparse.ArgumentParser(description="Control page for the ESP32-CAM cable link.")
    ap.add_argument("--config", default=str(HERE / "cable_config.toml"))
    ap.add_argument("--port", help='COM port, "auto" (first USB-serial adapter), or socket://host:port (emulator)')
    ap.add_argument("--http-port", type=int, help="page port (default from the config, 8000)")
    args = ap.parse_args()

    conf = load_config(Path(args.config))
    serial_conf = conf.get("serial", {})
    http_conf = conf.get("http", {})
    video_conf = conf.get("video", {})
    cfg = LinkConfig(
        port=args.port or serial_conf.get("port", "auto"),
        boot_baud=int(serial_conf.get("boot_baud", 115200)),
        try_bauds=[int(b) for b in serial_conf.get("try_bauds", [2000000, 1500000, 921600, 460800])],
        fps_cap=int(video_conf.get("fps_cap", 0)),
    )
    host = str(http_conf.get("host", "127.0.0.1"))
    if host not in ("127.0.0.1", "localhost", "::1"):
        print("Refusing to listen beyond this PC: set [http] host = \"127.0.0.1\" in the config.")
        return 2
    port = args.http_port or int(http_conf.get("port", 8000))

    link = LinkManager(cfg)
    try:
        server = PanelServer((host, port), link)
    except OSError as exc:
        print(f"Cannot listen on {host}:{port}: {exc} (is cable_server.py already running?)")
        return 1
    print(f"Control page: http://127.0.0.1:{port}/   (Ctrl+C to stop)", flush=True)
    link.start()
    try:
        server.serve_forever(poll_interval=0.5)
    except KeyboardInterrupt:
        pass
    finally:
        link.stop()
        server.server_close()
        time.sleep(0.2)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
