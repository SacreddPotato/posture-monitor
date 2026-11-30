"""Laptop side of the ESP32-CAM cable link (protocol version 1).

The board (firmware/cable_link/cable_link.ino) talks over its UART0 through the ESP32-CAM-MB
adapter's USB-serial chip (on this project's adapter an FTDI-type chip, USB VID 0403 PID 6001, seen
as COM6). This module opens that COM port, waits for the board, raises the
link rate, keeps the link alive, decodes the board's frames and sends commands. cable_server.py
serves the control page on top of it.

Frame format, both directions (little-endian):
    A5 5A | type u8 | flags u8 | seq u16 | len u32 | hcrc u16 | payload (len bytes) | crc u32
    hcrc = zlib.crc32(bytes 2-9) & 0xFFFF     crc = zlib.crc32(bytes 2-9 + payload)

Every boot the board starts at 115200 baud. Once it answers, this side asks for faster rates
(fastest first) and keeps the first one that both ends confirm; the board falls back by itself if
the confirmation does not arrive. Nothing here records video or sensor data: frames are kept in
memory only (the newest one), as CLAUDE.md asks (privacy: no recording by default).
"""

from __future__ import annotations

import contextlib
import json
import socket
import struct
import threading
import time
import zlib
from collections import deque
from dataclasses import dataclass, field
from urllib.parse import urlencode

SYNC = b"\xa5\x5a"
HDR_LEN = 12
T_HELLO, T_STATUS, T_VIDEO, T_LOG, T_REPLY, T_PONG, T_SENSOR = 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07
T_CMD, T_PING = 0x81, 0x82
TYPE_NAMES = {T_HELLO: "hello", T_STATUS: "status", T_VIDEO: "video", T_LOG: "log", T_REPLY: "reply",
              T_PONG: "pong", T_SENSOR: "sensor", T_CMD: "cmd", T_PING: "ping"}
MAX_PAYLOAD = 256 * 1024        # board -> laptop; a VGA JPEG is roughly 15-40 KB
# USB vendor/product IDs of common USB-serial chips. This project's MB adapter is FTDI-type (0403:6001);
# the store listing said CH340, so the WCH IDs stay in, with Silicon Labs and Prolific for other adapters.
USB_SERIAL_IDS = {
    (0x0403, 0x6001), (0x0403, 0x6010), (0x0403, 0x6011), (0x0403, 0x6014), (0x0403, 0x6015),  # FTDI
    (0x1A86, 0x7523), (0x1A86, 0x7522), (0x1A86, 0x5523), (0x1A86, 0x55D4),  # WCH CH340/CH341/CH9102
    (0x10C4, 0xEA60),  # Silicon Labs CP210x
    (0x067B, 0x2303),  # Prolific PL2303
}


def encode_frame(ftype: int, payload: bytes, seq: int) -> bytes:
    """One frame as bytes (same layout as sendFrame() in the sketch)."""
    head = struct.pack("<BBHI", ftype, 0, seq & 0xFFFF, len(payload))
    crc_head = zlib.crc32(head)
    return SYNC + head + struct.pack("<H", crc_head & 0xFFFF) + payload + struct.pack("<I", zlib.crc32(payload, crc_head))


@dataclass
class Frame:
    type: int
    seq: int
    payload: bytes


class FrameDecoder:
    """Incremental decoder. feed() returns decoded Frames and complete lines of plain text found
    between frames (the board's boot banner, or a crash dump at the current rate).

    A header is trusted only after its own CRC checks out, so random bytes cannot make it wait for
    a huge payload; a frame whose CRC fails is skipped from its sync bytes and the hunt resumes."""

    def __init__(self, max_payload: int = MAX_PAYLOAD):
        self.max_payload = max_payload
        self.buf = bytearray()
        self.crc_errors = 0
        self.header_errors = 0
        self.noise_bytes = 0
        self.stalls = 0
        self._text = bytearray()
        self._pending_since: float | None = None
        self._quiet = 0  # bytes of a damaged frame still to skip without turning them into text

    def reset(self) -> None:
        """Forget partial data (after a rate change the old bytes are garbage)."""
        self.buf.clear()
        self._text.clear()
        self._pending_since = None
        self._quiet = 0

    def _junk(self, data: bytes, out: list) -> None:
        if self._quiet:
            n = min(self._quiet, len(data))
            self._quiet -= n
            self.noise_bytes += n
            data = data[n:]
        for b in data:
            if b == 0x0A:
                self._flush_text(out)
            elif b == 0x0D:
                continue
            elif 0x20 <= b <= 0x7E or b == 0x09:
                self._text.append(b)
                if len(self._text) > 300:
                    self._flush_text(out)
            else:
                self.noise_bytes += 1
                self._text.append(0x3F)  # '?': mostly-'?' lines are dropped as noise
                if len(self._text) > 300:
                    self._flush_text(out)

    def _flush_text(self, out: list) -> None:
        line = self._text.decode("ascii", "replace").strip()
        self._text.clear()
        # Real console text (boot banner, ROM messages, crash dumps) is clean ASCII without JSON; pieces
        # of damaged frames are mostly JSON with '?' for the broken bytes. Those count as noise only.
        if len(line) >= 4 and line.count("?") * 10 < len(line) and "{" not in line and '"' not in line:
            out.append(line)

    def feed(self, data: bytes, now: float | None = None) -> list:
        """Adds received bytes; returns a list of Frame objects and str lines, in arrival order."""
        out: list = []
        buf = self.buf
        buf += data
        while True:
            i = buf.find(SYNC)
            if i < 0:
                keep = 1 if buf.endswith(b"\xa5") else 0  # the A5 of a sync split across reads
                if len(buf) > keep:
                    self._junk(bytes(buf[: len(buf) - keep]), out)
                    del buf[: len(buf) - keep]
                break
            if i > 0:
                self._junk(bytes(buf[:i]), out)
                del buf[:i]
            if len(buf) < HDR_LEN:
                break
            ftype, _flags, seq, length, hcrc = struct.unpack_from("<BBHIH", buf, 2)
            crc_head = zlib.crc32(bytes(buf[2:10]))
            if (crc_head & 0xFFFF) != hcrc or length > self.max_payload:
                self.header_errors += 1
                self._junk(bytes(buf[:1]), out)
                del buf[:1]
                continue
            total = HDR_LEN + length + 4
            if len(buf) < total:
                if self._pending_since is None:
                    self._pending_since = now if now is not None else time.monotonic()
                break
            self._pending_since = None
            payload = bytes(buf[HDR_LEN: HDR_LEN + length])
            (crc,) = struct.unpack_from("<I", buf, HDR_LEN + length)
            if zlib.crc32(payload, crc_head) != crc:
                self.crc_errors += 1
                del buf[:2]  # skip this sync only: a real frame may start inside the bad one
                self._quiet = total - 2  # but the rest of it is noise, not console text
                continue
            del buf[:total]
            self._quiet = 0
            out.append(Frame(ftype, seq, payload))
        return out

    def check_stall(self, now: float, baud: int) -> bool:
        """Drops a partial frame that has waited far longer than its bytes need at this rate (the
        board rebooted mid-frame, for example). True if one was dropped."""
        if self._pending_since is None or len(self.buf) < HDR_LEN:
            return False
        (length,) = struct.unpack_from("<I", self.buf, 6)
        allowed = 1.0 + (HDR_LEN + length + 4) * 10 / max(baud, 1200) * 2
        if now - self._pending_since <= allowed:
            return False
        self.stalls += 1
        self._pending_since = None
        del self.buf[:2]
        return True


# ---------------------------------------------------------------------------------------------
# Ports: the adapter's COM port (pyserial), or a TCP socket to board_emulator.py for tests.

def find_adapter_ports() -> list[str]:
    """COM ports of USB-serial adapters, FTDI first (empty if pyserial is missing or none is plugged in)."""
    try:
        from serial.tools import list_ports
    except ImportError:
        return []
    ports = [p for p in list_ports.comports() if (p.vid, p.pid) in USB_SERIAL_IDS]
    ports.sort(key=lambda p: (p.vid != 0x0403, p.device))
    return [p.device for p in ports]


class SerialPort:
    """The adapter's COM port. DTR and RTS are released before opening: on the MB adapter they drive the
    auto-reset circuit (EN/IO0), so a stacked CAM is never reset or put in download mode by this."""

    def __init__(self, name: str, baud: int):
        try:
            import serial
        except ImportError as exc:
            raise RuntimeError("pyserial is not installed: py -m pip install -r laptop/requirements.txt") from exc
        s = serial.Serial()
        s.port = name
        s.baudrate = baud
        s.timeout = 0.05
        s.write_timeout = 3.0
        s.dtr = False
        s.rts = False
        s.open()
        if hasattr(s, "set_buffer_size"):  # Windows: ask the driver for a large receive buffer
            try:
                s.set_buffer_size(rx_size=1 << 20, tx_size=1 << 16)
            except Exception:
                pass
        self.s = s

    def read_some(self) -> bytes:
        s = self.s
        n = s.in_waiting
        if n:
            return s.read(n)
        first = s.read(1)  # waits up to s.timeout
        if not first:
            return b""
        n = s.in_waiting
        return first + (s.read(n) if n else b"")

    def write(self, data: bytes) -> None:
        self.s.write(data)

    def set_baud(self, baud: int) -> None:
        self.s.baudrate = baud

    def flush_input(self) -> None:
        self.s.reset_input_buffer()

    def close(self) -> None:
        with contextlib.suppress(Exception):
            self.s.close()


class SocketPort:
    """socket://host:port, for board_emulator.py (no rate: the emulator follows the protocol)."""

    def __init__(self, host: str, port: int):
        self.sock = socket.create_connection((host, port), timeout=2.0)
        self.sock.settimeout(0.05)

    def read_some(self) -> bytes:
        try:
            data = self.sock.recv(65536)
        except socket.timeout:
            return b""
        if not data:
            raise OSError("emulator closed the connection")
        return data

    def write(self, data: bytes) -> None:
        self.sock.sendall(data)

    def set_baud(self, baud: int) -> None:
        pass

    def flush_input(self) -> None:
        self.sock.setblocking(False)
        try:
            while self.sock.recv(65536):
                pass
        except (BlockingIOError, OSError):
            pass
        finally:
            self.sock.settimeout(0.05)

    def close(self) -> None:
        with contextlib.suppress(Exception):
            self.sock.close()


def open_port(name: str, baud: int):
    if name.startswith("socket://"):
        host, _, port = name[len("socket://"):].rpartition(":")
        return SocketPort(host or "127.0.0.1", int(port))
    return SerialPort(name, baud)


# ---------------------------------------------------------------------------------------------

@dataclass
class LinkConfig:
    port: str = "auto"                 # "auto" = first USB-serial adapter; or "COM6"; or "socket://127.0.0.1:7777"
    boot_baud: int = 115200            # the board's rate at every boot (LINK_BOOT_BAUD in the sketch)
    try_bauds: list[int] = field(default_factory=lambda: [2000000, 1500000, 921600, 460800])
    fps_cap: int = 0                   # 0 = as fast as the link allows


@dataclass
class VideoFrame:
    seq: int            # laptop-side counter
    frame_no: int       # board's frame number
    capture_ms: int     # board uptime when the frame started
    send_ms: int        # board uptime when its send started
    width: int
    height: int
    jpeg: bytes
    received: float     # time.time() on the laptop


class LinkManager(threading.Thread):
    """Owns the port: one thread reads, decodes and keeps the link alive; other threads call
    command(), wait_frame() and snapshot()."""

    PING_INTERVAL = 1.0      # keep-alive; the board drops the link after 5 s without frames
    SILENCE_TIMEOUT = 3.5    # s without any frame from the board = link lost (STATUS comes every 1 s)
    OTA_SILENCE_TIMEOUT = 8.0    # while the board reports a Wi-Fi upload: flash writes pause its sending,
                                 # and it reboots at 115200 seconds after the upload (120 s left the server
                                 # waiting two minutes after each upload, 2026-11-30)
    BOARD_CONFIRM_S = 3.0    # LINK_BAUD_CONFIRM_MS in the sketch: the board's wait for cmd=baud_ok
    STATES = ("starting", "no_port", "waiting", "linked", "negotiating", "ready")

    def __init__(self, cfg: LinkConfig):
        super().__init__(name="cable-link", daemon=True)
        self.cfg = cfg
        self._stop_event = threading.Event()
        self._lock = threading.RLock()
        self._write_lock = threading.Lock()
        self.port = None
        self.port_name: str | None = None
        self.baud = cfg.boot_baud
        self.state = "starting"
        self.decoder = FrameDecoder()
        self.started = time.time()
        self.hello: dict | None = None
        self.hello_at: float | None = None
        self.status: dict | None = None
        self.status_at: float | None = None
        self.sensor: dict | None = None
        self.sensor_at: float | None = None
        self._pending: dict[int, list] = {}
        self._next_id = 1
        self._tx_seq = 0
        self._last_rx = 0.0
        self._last_board_seq: int | None = None
        self._last_ping = 0.0
        self._ping_n = 0
        self._pongs = 0
        self.rtt_ms: float | None = None
        self.failed_bauds: set[int] = set()
        self._want_negotiate = False
        self._want_baud: int | None = None
        self._want_reconnect = False
        self._hello_asked = 0.0
        self._no_port_logged = 0.0
        self._frame_cond = threading.Condition()
        self._frame: VideoFrame | None = None
        self._frame_seq = 0
        self._consumers = 0
        self._video_requested: bool | None = None
        self._video_cmd_at = 0.0
        self.counters = {k: 0 for k in ("rx_bytes", "frames", "lost_frames", "video_frames", "bad_video",
                                         "port_opens", "link_losses", "replies_late")}
        self.rates = {"rx_kbit_s": 0.0, "frames_s": 0.0, "video_fps": 0.0, "video_kbit_s": 0.0}
        self._win_start = time.monotonic()
        self._win = {"bytes": 0, "frames": 0, "video": 0, "video_bytes": 0}
        self._err_hist: deque = deque(maxlen=5)  # (good frames, damaged frames) per second
        self._errs_seen = 0
        self.step_downs = 0
        self._log: deque = deque(maxlen=800)
        self._log_n = 0
        self._board_log_n = 0

    # ---- public API (any thread) ----

    def stop(self) -> None:
        self._stop_event.set()

    def log(self, src: str, text: str) -> None:
        with self._lock:
            self._log_n += 1
            self._log.append({"n": self._log_n, "t": time.time(), "src": src, "text": text})
        if src != "board":
            print(f"[{time.strftime('%H:%M:%S')}] {src}: {text}", flush=True)

    def log_since(self, after: int) -> tuple[int, list]:
        with self._lock:
            return self._log_n, [e for e in self._log if e["n"] > after]

    def request_renegotiate(self) -> None:
        self.failed_bauds.clear()
        self._want_negotiate = True

    def request_baud(self, rate: int) -> None:
        self._want_baud = int(rate)

    def request_reconnect(self) -> None:
        self._want_reconnect = True

    @contextlib.contextmanager
    def video_consumer(self):
        """While inside, the board is asked to send video (the MJPEG viewers and, later, the pose
        pipeline). The board stops it, and powers the camera down, when nobody wants it."""
        with self._lock:
            self._consumers += 1
        try:
            yield
        finally:
            with self._lock:
                self._consumers -= 1

    def wait_frame(self, after_seq: int | None, timeout: float) -> VideoFrame | None:
        with self._frame_cond:
            ok = self._frame_cond.wait_for(
                lambda: self._frame is not None and self._frame.seq != after_seq, timeout)
            return self._frame if ok else None

    def latest_frame(self) -> VideoFrame | None:
        return self._frame

    def command(self, params: dict, timeout: float = 3.0) -> dict:
        """Sends one command (cmd=... plus its fields) and waits for the board's REPLY."""
        if self.state != "ready":
            return {"ok": False, "msg": f"Link not ready ({self.state})."}
        ev = threading.Event()
        with self._lock:
            cid = self._next_id
            self._next_id += 1
            self._pending[cid] = [ev, None, time.monotonic()]
        try:
            self._write_frame(T_CMD, urlencode({"id": cid, **params}).encode())
        except Exception as exc:
            with self._lock:
                self._pending.pop(cid, None)
            return {"ok": False, "msg": f"Port error: {exc}"}
        if not ev.wait(timeout):
            with self._lock:
                self._pending.pop(cid, None)
            return {"ok": False, "msg": "No reply from the board (timeout)."}
        with self._lock:
            entry = self._pending.pop(cid, None)
        return entry[1] if entry and entry[1] is not None else {"ok": False, "msg": "No reply."}

    def snapshot(self) -> dict:
        now = time.time()
        frame = self._frame
        video = None
        if frame is not None:
            video = {"frame_no": frame.frame_no, "width": frame.width, "height": frame.height,
                     "bytes": len(frame.jpeg), "age_s": round(now - frame.received, 2),
                     "board_wait_ms": (frame.send_ms - frame.capture_ms) & 0xFFFFFFFF,
                     "transfer_ms": round((len(frame.jpeg) + 32) * 10 / self.baud * 1000, 1)}
        d = self.decoder
        return {
            "server": {
                "state": self.state, "port": self.port_name, "config_port": self.cfg.port,
                "baud": self.baud, "boot_baud": self.cfg.boot_baud, "try_bauds": self.cfg.try_bauds,
                "failed_bauds": sorted(self.failed_bauds), "rtt_ms": self.rtt_ms,
                "uptime_s": round(now - self.started), "viewers": self._consumers,
                "video_requested": self._video_requested,
                "counters": dict(self.counters, crc_errors=d.crc_errors, header_errors=d.header_errors,
                                 noise_bytes=d.noise_bytes, stalls=d.stalls, step_downs=self.step_downs),
                "rates": dict(self.rates),
                "last_rx_s": round(time.monotonic() - self._last_rx, 1) if self._last_rx else None,
            },
            "hello": self.hello,
            "status": self.status,
            "status_age_s": round(now - self.status_at, 1) if self.status_at else None,
            "sensor": self.sensor,
            "sensor_age_s": round(now - self.sensor_at, 2) if self.sensor_at else None,
            "video": video,
        }

    # ---- link thread ----

    def run(self) -> None:
        self.log("server", f"Cable link: port {self.cfg.port}, boot rate {self.cfg.boot_baud} baud, "
                           f"will try {', '.join(map(str, self.cfg.try_bauds))}")
        while not self._stop_event.is_set():
            if self.port is None:
                if not self._open():
                    self._stop_event.wait(1.0)
                    continue
            try:
                self._tick()
            except Exception as exc:  # port unplugged, emulator gone, driver error
                self.log("server", f"Port {self.port_name} failed: {exc}. Reopening.")
                self._close()
                self._stop_event.wait(1.0)
        self._close()

    def _open(self) -> bool:
        name = self.cfg.port
        if name == "auto":
            found = find_adapter_ports()
            if not found:
                self.state = "no_port"
                if time.monotonic() - self._no_port_logged > 30:
                    self._no_port_logged = time.monotonic()
                    try:
                        import serial  # noqa: F401
                        hint = ("Plug the adapter's USB cable into this PC (Device Manager > Ports should list "
                                "\"USB Serial Port (COM6)\"), or set port in cable_config.toml.")
                    except ImportError:
                        hint = "pyserial is not installed: py -m pip install -r laptop/requirements.txt"
                    self.log("server", f"No USB-serial adapter found. {hint}")
                return False
            name = found[0]
            if len(found) > 1:
                self.log("server", f"Several USB-serial adapters ({', '.join(found)}); using {name}. "
                                   "Set port in cable_config.toml to choose.")
        try:
            port = open_port(name, self.cfg.boot_baud)
        except Exception as exc:
            self.state = "no_port"
            if time.monotonic() - self._no_port_logged > 30:
                self._no_port_logged = time.monotonic()
                self.log("server", f"Cannot open {name}: {exc} (is the Arduino Serial Monitor or another program using it?)")
            return False
        with self._write_lock:
            self.port = port
            self.port_name = name
            self.baud = self.cfg.boot_baud
        self.decoder.reset()
        self.counters["port_opens"] += 1
        self._enter_waiting()
        self.log("server", f"Opened {name} at {self.baud} baud; waiting for the board")
        return True

    def _close(self) -> None:
        with self._write_lock:
            if self.port is not None:
                self.port.close()
            self.port = None
        self.state = "no_port"
        self.hello = None

    def _enter_waiting(self) -> None:
        self.state = "waiting"
        self.hello = None
        self._last_rx = 0.0
        self._last_board_seq = None
        self._video_requested = None
        self._hello_asked = 0.0

    def _write_frame(self, ftype: int, payload: bytes) -> None:
        with self._write_lock:
            if self.port is None:
                raise OSError("port not open")
            data = encode_frame(ftype, payload, self._tx_seq)
            self._tx_seq = (self._tx_seq + 1) & 0xFFFF
            self.port.write(data)

    def _send_ping(self) -> None:
        self._ping_n += 1
        self._write_frame(T_PING, struct.pack("<Id", self._ping_n, time.perf_counter()))
        self._last_ping = time.monotonic()

    def _send_async(self, params: dict) -> None:
        """A command whose reply is only logged if it reports a failure (sent by the link thread)."""
        with self._lock:
            cid = self._next_id
            self._next_id += 1
            self._pending[cid] = [None, None, time.monotonic()]
        self._write_frame(T_CMD, urlencode({"id": cid, **params}).encode())

    def _request_inline(self, params: dict, timeout: float) -> dict | None:
        """A command from the link thread itself: pumps the port while it waits for the reply."""
        ev = threading.Event()
        with self._lock:
            cid = self._next_id
            self._next_id += 1
            self._pending[cid] = [ev, None, time.monotonic()]
        self._write_frame(T_CMD, urlencode({"id": cid, **params}).encode())
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not ev.is_set():
            self._pump()
        with self._lock:
            entry = self._pending.pop(cid, None)
        return entry[1] if entry else None

    def _pump(self) -> None:
        data = self.port.read_some()
        now = time.monotonic()
        if data:
            self._feed(data, now)
        if self.decoder.check_stall(now, self.baud):
            pass  # counted in decoder.stalls

    def _set_baud(self, rate: int) -> None:
        with self._write_lock:
            self.port.set_baud(rate)
            self.baud = rate
        self.decoder.reset()
        self._last_board_seq = None
        # Damage statistics belong to one rate: start them again, so errors seen at a bad rate (or while
        # the board falls back) never make the next rate step down.
        self._err_hist.clear()
        self._errs_seen = self.decoder.crc_errors + self.decoder.header_errors
        self._win = {"bytes": 0, "frames": 0, "video": 0, "video_bytes": 0}
        self._win_start = time.monotonic()

    def _tick(self) -> None:
        if self._want_reconnect:
            self._want_reconnect = False
            self.log("server", "Reconnecting the port (requested)")
            self._close()
            return
        self._pump()
        now = time.monotonic()
        if now - self._last_ping >= self.PING_INTERVAL:
            self._send_ping()
        self._check_silence(now)
        if self.state == "linked":
            if self.hello is None:
                if now - self._hello_asked > 2.0:  # the board was already linked: ask it to introduce itself
                    self._hello_asked = now
                    self._send_async({"cmd": "hello"})
            else:
                self._negotiate(None)
        elif self.state == "ready":
            if self._want_baud is not None:
                rate, self._want_baud = self._want_baud, None
                self._negotiate(rate)
            elif self._want_negotiate:
                self._want_negotiate = False
                self._negotiate(None)
            self._manage_video(now)
        self._expire_pending(now)
        self._update_rates(now)

    def _check_silence(self, now: float) -> None:
        if self.state not in ("linked", "negotiating", "ready"):
            return
        ota = bool(self.status and self.status.get("ota_active"))
        limit = self.OTA_SILENCE_TIMEOUT if ota else self.SILENCE_TIMEOUT
        if self._last_rx and now - self._last_rx > limit:
            self.counters["link_losses"] += 1
            self.log("server", f"No frame from the board for {limit:.0f} s: link lost. Back to "
                               f"{self.cfg.boot_baud} baud, waiting for the board.")
            if self.baud != self.cfg.boot_baud:
                self._set_baud(self.cfg.boot_baud)
            self._enter_waiting()

    def _negotiate(self, target: int | None) -> None:
        """Raises the rate (fastest first), or moves to one chosen rate (target)."""
        self.state = "negotiating"
        self._want_negotiate = False
        if self._video_requested:  # never switch rates mid-stream
            self._send_async({"cmd": "stream", "on": 0})
            self._video_requested = None
        board_rates = set(self.hello.get("bauds", [])) if self.hello else set()
        if target is not None:
            candidates = [target]
        else:
            candidates = [b for b in self.cfg.try_bauds if b > self.baud]
        stepping_down = target is not None and target < self.baud
        moved = False
        for rate in candidates:
            if rate == self.baud or (board_rates and rate not in board_rates):
                continue
            if target is None and rate in self.failed_bauds:
                continue
            if self._try_baud(rate):
                moved = True
                break
        if stepping_down and not moved:
            self._reset_link(f"Could not step down to {target} baud")
            return
        self.state = "ready"
        self.log("server", f"Link ready at {self.baud} baud")

    def _flush_after_switch(self) -> None:
        """After a rate change: drop what arrived at the wrong rate, let a frame in flight finish, and
        start the decoder clean, so the rate test only sees traffic sent at the new rate."""
        with self._write_lock:
            with contextlib.suppress(Exception):
                self.port.flush_input()
        end = time.monotonic() + 0.12
        while time.monotonic() < end:
            self._pump()
        self.decoder.reset()
        self._last_board_seq = None

    def _rate_test(self, timeout: float = 2.5) -> bool:
        """The new rate must carry real traffic both ways without damage: 4 pings answered and one full
        STATUS frame (about 2.5 KB) received, with no damaged frame meanwhile. A single short ping was
        not enough: at 2,000,000 baud on the project's FTDI-type adapter one ping passed while about a
        third of the longer frames arrived damaged (2026-11-30)."""
        errors = self.decoder.crc_errors + self.decoder.header_errors
        pongs = self._pongs
        status_before = self.status_at
        asked_status = False
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self._pongs - pongs < 4:
                self._send_ping()
            if self._pongs > pongs and not asked_status:
                self._send_async({"cmd": "status"})
                asked_status = True
            end = time.monotonic() + 0.15
            while time.monotonic() < end:
                self._pump()
            if self.decoder.crc_errors + self.decoder.header_errors > errors:
                return False
            if self._pongs - pongs >= 4 and asked_status and self.status_at != status_before:
                return True
        return False

    def _try_baud(self, rate: int) -> bool:
        old = self.baud
        reply = self._request_inline({"cmd": "baud", "rate": rate}, 2.0)
        if reply is not None and not reply.get("ok"):
            self.log("server", f"Board refused {rate} baud: {reply.get('msg')}")
            return False
        if reply is not None and str(reply.get("msg", "")).startswith("Already"):
            return True
        # With no reply, the board may still have switched: on a damaged link the reply is what gets
        # lost (seen 2026-11-30), while the command got through. Try the new rate either way.
        time.sleep(0.05)  # the board switches once its reply has left at the old rate
        switched = time.monotonic()
        self._set_baud(rate)
        self._flush_after_switch()
        if self._rate_test():
            for _ in range(3):
                reply = self._request_inline({"cmd": "baud_ok"}, 1.0)
                if reply and reply.get("ok"):
                    rtt = f"{self.rtt_ms:.0f} ms" if self.rtt_ms is not None else "?"
                    self.log("server", f"{rate} baud works (pings and a full status frame undamaged, "
                                       f"round trip {rtt}); keeping it")
                    return True
        self.log("server", f"{rate} baud did not pass the test; back to {old}")
        self.failed_bauds.add(rate)
        self._set_baud(old)
        self._flush_after_switch()
        # The board goes back by itself LINK_BAUD_CONFIRM_MS (3 s) after its switch and refuses another
        # rate change until then: wait that out, then ping at the old rate until it answers.
        while time.monotonic() < switched + self.BOARD_CONFIRM_S + 0.4:
            self._pump()
        self._flush_after_switch()
        pongs = self._pongs
        deadline = time.monotonic() + 6.0
        while time.monotonic() < deadline and self._pongs == pongs:
            self._send_ping()
            end = time.monotonic() + 0.25
            while time.monotonic() < end and self._pongs == pongs:
                self._pump()
        return False

    def _reset_link(self, why: str) -> None:
        """Last resort when the current rate is too damaged to change it by command: send nothing for
        6 s, so the board's link watchdog (5 s) drops the link and returns to the boot rate, then start
        over from there. Rates already marked failed are skipped next time."""
        self.log("server", f"{why}: going quiet for 6 s so the board falls back to {self.cfg.boot_baud} baud")
        self.failed_bauds.add(self.baud)
        end = time.monotonic() + 6.0
        while time.monotonic() < end:
            self._pump()  # keep reading, send nothing
        self._set_baud(self.cfg.boot_baud)
        self._flush_after_switch()
        self._enter_waiting()

    def _manage_video(self, now: float) -> None:
        want = self._consumers > 0
        cam = (self.status or {}).get("camera", {})
        board_on = bool(cam.get("video"))
        # With the camera down (failed start) each request is a retry on the board: ask every 15 s, not 3 s.
        interval = 3.0 if cam.get("ok", True) else 15.0
        resend = (board_on != want and now - self._video_cmd_at > interval and self.status_at is not None
                  and time.time() - self.status_at < 1.5)
        if want != self._video_requested or resend:
            params = {"cmd": "stream", "on": 1 if want else 0}
            if want:
                params["fps"] = self.cfg.fps_cap
            self._send_async(params)
            self._video_requested = want
            self._video_cmd_at = now

    def _expire_pending(self, now: float) -> None:
        with self._lock:
            stale = [cid for cid, e in self._pending.items() if e[0] is None and now - e[2] > 10]
            for cid in stale:
                del self._pending[cid]

    def _update_rates(self, now: float) -> None:
        span = now - self._win_start
        if span < 1.0:
            return
        w = self._win
        self.rates = {"rx_kbit_s": round(w["bytes"] * 8 / span / 1000, 1),
                      "frames_s": round(w["frames"] / span, 1),
                      "video_fps": round(w["video"] / span, 1),
                      "video_kbit_s": round(w["video_bytes"] * 8 / span / 1000, 1)}
        errs = self.decoder.crc_errors + self.decoder.header_errors
        self._err_hist.append((w["frames"], errs - self._errs_seen))
        self._errs_seen = errs
        self._win = {"bytes": 0, "frames": 0, "video": 0, "video_bytes": 0}
        self._win_start = now
        self._step_down_if_damaged()

    def _step_down_if_damaged(self) -> None:
        """The rate test is a short ping; long video frames can still get damaged at a rate the USB-serial
        chip or the wiring cannot sustain. Over 10 % damaged frames for 5 s: go one rate lower."""
        if self.state != "ready" or len(self._err_hist) < self._err_hist.maxlen:
            return
        good = sum(g for g, _ in self._err_hist)
        bad = sum(b for _, b in self._err_hist)
        if bad < 5 or bad * 10 <= good + bad:
            return
        lower = sorted(b for b in {self.cfg.boot_baud, *self.cfg.try_bauds} if b < self.baud)
        if not lower:
            return
        self.failed_bauds.add(self.baud)
        self.step_downs += 1
        self.log("server", f"{bad} of {good + bad} frames damaged in 5 s at {self.baud} baud: "
                           f"stepping down to {lower[-1]}")
        self._err_hist.clear()
        self._want_baud = lower[-1]

    def _feed(self, data: bytes, now: float) -> None:
        self.counters["rx_bytes"] += len(data)
        self._win["bytes"] += len(data)
        for item in self.decoder.feed(data, now):
            if isinstance(item, str):
                self.log("console", item)
            else:
                self._dispatch(item, now)

    def _json(self, frame: Frame) -> dict | None:
        try:
            value = json.loads(frame.payload.decode("utf-8", "replace"))
            return value if isinstance(value, dict) else None
        except ValueError:
            self.log("server", f"Bad JSON in a {TYPE_NAMES.get(frame.type, frame.type)} frame")
            return None

    def _dispatch(self, frame: Frame, now: float) -> None:
        self._last_rx = now
        self.counters["frames"] += 1
        self._win["frames"] += 1
        if self._last_board_seq is not None:
            gap = (frame.seq - self._last_board_seq - 1) & 0xFFFF
            if 0 < gap < 1000:
                self.counters["lost_frames"] += gap
        self._last_board_seq = frame.seq
        if self.state == "waiting":
            self.state = "linked"
        t = frame.type
        if t == T_VIDEO:
            self._on_video(frame)
        elif t == T_SENSOR:
            value = self._json(frame)
            if value is not None:
                self.sensor, self.sensor_at = value, time.time()
        elif t == T_STATUS:
            value = self._json(frame)
            if value is not None:
                self.status, self.status_at = value, time.time()
        elif t == T_HELLO:
            value = self._json(frame)
            if value is None:
                return
            if int(value.get("log_seq", 0)) < self._board_log_n:  # the board restarted: new numbering
                self._board_log_n = 0
            self.hello, self.hello_at = value, time.time()
            self.log("server", f"Board: {value.get('sketch')} built {value.get('build')}, reset "
                               f"{value.get('reset_reason')}, partition {value.get('partition')}, "
                               f"at {value.get('baud')} baud")
            board_baud = int(value.get("baud", self.baud))
            if board_baud != self.baud and self.state in ("ready", "linked"):
                # The board restarted (it always boots at boot_baud): follow it, then raise the rate again.
                self.log("server", f"The board is at {board_baud} baud now (restarted?): following it")
                self._set_baud(board_baud)
                self._video_requested = None
                self.state = "linked"
        elif t == T_LOG:
            value = self._json(frame)
            if value is None:
                return
            n = int(value.get("n", 0))
            if n > self._board_log_n:
                self._board_log_n = n
                self.log("board", f"{float(value.get('t', 0)):9.3f}  {value.get('msg', '')}")
        elif t == T_REPLY:
            value = self._json(frame)
            if value is None:
                return
            with self._lock:
                entry = self._pending.get(int(value.get("id", 0)))
                if entry is not None:
                    entry[1] = value
                    if entry[0] is not None:
                        entry[0].set()
                    else:
                        self._pending.pop(int(value.get("id", 0)), None)
            if entry is None:
                self.counters["replies_late"] += 1
            if not value.get("ok") and (entry is None or entry[0] is None):
                self.log("server", f"Board refused a command: {value.get('msg')}")
        elif t == T_PONG:
            self._pongs += 1
            if len(frame.payload) >= 12:
                _n, sent = struct.unpack_from("<Id", frame.payload)
                self.rtt_ms = round((time.perf_counter() - sent) * 1000, 1)
        else:
            self.log("server", f"Unknown frame type 0x{t:02x} ({len(frame.payload)} bytes)")

    def _on_video(self, frame: Frame) -> None:
        p = frame.payload
        if len(p) < 18 or p[16:18] != b"\xff\xd8":
            self.counters["bad_video"] += 1
            return
        frame_no, cap_ms, send_ms, width, height = struct.unpack_from("<IIIHH", p)
        jpeg = p[16:]
        self.counters["video_frames"] += 1
        self._win["video"] += 1
        self._win["video_bytes"] += len(jpeg)
        with self._frame_cond:
            self._frame_seq += 1
            self._frame = VideoFrame(self._frame_seq, frame_no, cap_ms, send_ms, width, height, jpeg, time.time())
            self._frame_cond.notify_all()
