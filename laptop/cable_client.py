"""HTTP client for laptop/cable_server.py: the board's video (MJPEG), its state and HC-SR04 readings
(/api/state) and commands (/api/cmd). Standard library only.

The cable server owns the COM port (only one program can hold it), so other programs on this PC, such
as laptop/posture_monitor.py, use its HTTP API instead of opening the port again. While a stream reader
is connected, the cable server counts it as a viewer and asks the board for video.
"""

from __future__ import annotations

import http.client
import json
import threading
import time
from dataclasses import dataclass
from urllib.parse import urlsplit

MAX_JPEG = 512 * 1024  # a VGA JPEG from the board is roughly 10-40 KB


class CableServer:
    """Where cable_server.py listens. Requests go to 127.0.0.1 (or localhost): the server only answers
    requests addressed to this PC by name, and http.client sends exactly that Host header."""

    def __init__(self, base_url: str = "http://127.0.0.1:8000"):
        u = urlsplit(base_url)
        if u.scheme != "http" or u.hostname not in ("127.0.0.1", "localhost", "::1"):
            raise ValueError(f"cable server URL must be http://127.0.0.1:<port>, not {base_url!r}")
        self.host = u.hostname
        self.port = u.port or 80
        self.base_url = base_url.rstrip("/")

    def connection(self, timeout: float) -> http.client.HTTPConnection:
        return http.client.HTTPConnection(self.host, self.port, timeout=timeout)

    def get_json(self, path: str, timeout: float = 3.0) -> dict:
        conn = self.connection(timeout)
        try:
            conn.request("GET", path)
            resp = conn.getresponse()
            body = resp.read()
            if resp.status != 200:
                raise OSError(f"HTTP {resp.status} for {path}")
            return json.loads(body)
        finally:
            conn.close()

    def command(self, params: dict, timeout: float = 6.0) -> dict:
        """POST /api/cmd; the server forwards it to the board and waits up to 3 s for the board's reply.
        Never raises: problems come back as {"ok": False, "msg": ...}."""
        conn = self.connection(timeout)
        try:
            body = json.dumps(params).encode()
            conn.request("POST", "/api/cmd", body=body, headers={"Content-Type": "application/json"})
            resp = conn.getresponse()
            data = resp.read()
            try:
                value = json.loads(data)
            except ValueError:
                value = {"ok": False, "msg": f"HTTP {resp.status}: {data[:80]!r}"}
            return value if isinstance(value, dict) else {"ok": False, "msg": "Bad reply"}
        except (OSError, http.client.HTTPException) as exc:
            return {"ok": False, "msg": f"Cable server not reachable: {exc}"}
        finally:
            conn.close()


@dataclass
class JpegFrame:
    seq: int                # counter on this side
    frame_no: int | None    # the board's frame number (X-Frame header)
    jpeg: bytes
    received: float         # time.monotonic() when it arrived


class MjpegReader(threading.Thread):
    """Reads GET /stream.mjpg and keeps only the newest frame, so a slow consumer always gets the
    latest picture instead of a growing backlog. Reconnects by itself."""

    def __init__(self, server: CableServer, path: str = "/stream.mjpg", read_timeout: float = 15.0):
        super().__init__(name="mjpeg-reader", daemon=True)
        self.server = server
        self.path = path
        self.read_timeout = read_timeout  # the server sends nothing while the board has no video
        self._stop_event = threading.Event()
        self._cond = threading.Condition()
        self._frame: JpegFrame | None = None
        self._seq = 0
        self.connected = False
        self.error: str | None = None
        self.fps = 0.0
        self._last_rx: float | None = None

    def stop(self) -> None:
        self._stop_event.set()

    def latest(self) -> JpegFrame | None:
        return self._frame

    def wait_frame(self, after_seq: int | None, timeout: float) -> JpegFrame | None:
        """The newest frame if it is newer than after_seq, waiting up to timeout; else None."""
        with self._cond:
            ok = self._cond.wait_for(lambda: self._frame is not None and self._frame.seq != after_seq, timeout)
            return self._frame if ok else None

    def run(self) -> None:
        while not self._stop_event.is_set():
            conn = None
            try:
                conn = self.server.connection(self.read_timeout)
                conn.request("GET", self.path)
                resp = conn.getresponse()
                if resp.status != 200:
                    raise OSError(f"HTTP {resp.status}")
                self.connected, self.error = True, None
                self._read_parts(resp)
            except Exception as exc:  # server not running, stopped, or the stream broke
                self.error = str(exc) or type(exc).__name__
            finally:
                self.connected = False
                if conn is not None:
                    conn.close()
            self._stop_event.wait(1.0)

    def _read_parts(self, resp) -> None:
        while not self._stop_event.is_set():
            line = resp.readline(1024)
            if not line:
                raise OSError("stream ended")
            if not line.startswith(b"--"):
                continue  # the CRLF after a JPEG, or anything before the first boundary
            headers = {}
            while True:
                h = resp.readline(1024)
                if not h:
                    raise OSError("stream ended")
                if h in (b"\r\n", b"\n"):
                    break
                key, _, value = h.decode("latin-1").partition(":")
                headers[key.strip().lower()] = value.strip()
            length = int(headers.get("content-length", "-1"))
            if not 0 < length <= MAX_JPEG:
                raise OSError(f"bad part length {length}")
            jpeg = resp.read(length)
            if len(jpeg) != length:
                raise OSError("stream ended inside a frame")
            frame_no = headers.get("x-frame")
            self._publish(jpeg, int(frame_no) if frame_no and frame_no.isdigit() else None)

    def _publish(self, jpeg: bytes, frame_no: int | None) -> None:
        now = time.monotonic()
        if self._last_rx is not None:
            dt = now - self._last_rx
            if dt > 0:
                self.fps = 1.0 / dt if self.fps == 0 else self.fps + 0.1 * (1.0 / dt - self.fps)
        self._last_rx = now
        with self._cond:
            self._seq += 1
            self._frame = JpegFrame(self._seq, frame_no, jpeg, now)
            self._cond.notify_all()


class StatePoller(threading.Thread):
    """Polls GET /api/state (link state, board STATUS, latest SENSOR reading) a few times a second."""

    def __init__(self, server: CableServer, interval: float = 0.25):
        super().__init__(name="state-poller", daemon=True)
        self.server = server
        self.interval = interval
        self._stop_event = threading.Event()
        self._lock = threading.Lock()
        self._state: dict | None = None
        self._at: float | None = None
        self.error: str | None = "not polled yet"

    def stop(self) -> None:
        self._stop_event.set()

    def snapshot(self) -> tuple[dict | None, float | None]:
        """(the last state, its age in seconds); (None, None) before the first answer."""
        with self._lock:
            if self._at is None:
                return None, None
            return self._state, time.monotonic() - self._at

    def run(self) -> None:
        while not self._stop_event.is_set():
            try:
                state = self.server.get_json("/api/state", timeout=2.0)
                with self._lock:
                    self._state, self._at = state, time.monotonic()
                self.error = None
            except Exception as exc:
                self.error = str(exc) or type(exc).__name__
            self._stop_event.wait(self.interval)
