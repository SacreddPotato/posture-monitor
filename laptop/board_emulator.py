"""Board emulator: tests cable_server.py and the page without the ESP32-CAM.

    py laptop/board_emulator.py --max-baud 921600
    py laptop/cable_server.py --port socket://127.0.0.1:7777

It speaks link protocol version 1 over TCP the way firmware/cable_link/cable_link.ino does over the
UART: boot banner; HELLO and the log backlog when the laptop's first frame arrives; STATUS every
second; a SENSOR frame every 100 ms; VIDEO frames (a test pattern drawn with Pillow) while the laptop
wants video; REPLY and PONG. Output is paced to the simulated baud rate. Rates above --max-baud fail
the way a too-fast real link does: garbage both ways until the board falls back 3 s later.
--corrupt P damages one byte in a fraction P of the frames, to exercise the CRC and resync.
Nothing here is a measurement of the real board.
"""

from __future__ import annotations

import argparse
import io
import json
import math
import random
import socket
import struct
import sys
import time
from collections import deque
from pathlib import Path
from urllib.parse import parse_qs

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cable_link import (T_CMD, T_HELLO, T_LOG, T_PING, T_PONG, T_REPLY, T_SENSOR, T_STATUS,  # noqa: E402
                        T_VIDEO, Frame, FrameDecoder, encode_frame)

try:
    from PIL import Image, ImageDraw
except ImportError:  # video then stays off
    Image = ImageDraw = None

BOOT_BAUD = 115200
BAUDS = [115200, 230400, 460800, 921600, 1500000, 2000000]
SIZES = {"qvga": (320, 240), "cif": (400, 296), "hvga": (480, 320), "vga": (640, 480)}
QUALITIES = [10, 12, 15, 20, 25]


class Board:
    def __init__(self, conn: socket.socket, args):
        self.conn = conn
        self.args = args
        self.decoder = FrameDecoder(max_payload=512)
        self.boot("POWERON")

    # ---- state ----
    def boot(self, reason: str) -> None:
        self.t0 = time.monotonic()
        self.reset_reason = reason
        self.baud = BOOT_BAUD
        self.prev_baud = BOOT_BAUD
        self.baud_deadline = None
        self.garbled_until = 0.0
        self.linked = False
        self.last_pc = 0.0
        self.seq = 0
        self.logs: list = []
        self.video = False
        self.fps_cap = 0
        self.frame_no = 0
        self.size = "vga"
        self.quality = 12
        self.cam_power = "off"
        self.cam_idle_since = time.monotonic()
        self.lcd = ["PC: no link", "dist: no reading"]
        self.screen = "info"
        self.us_mode = "measure"
        self.cycles = 0
        self.window: deque = deque(maxlen=50)
        self.valid: deque = deque(maxlen=5)
        self.last_outcome = "none"
        self.last_us = 0
        self.beeps_total = 0
        self.buzz_until = 0.0
        self.wire_free = time.monotonic()
        self.reboot_at = None
        self.next_status = 0.0
        self.next_sensor = 0.0
        self.next_frame = 0.0
        self.rx = {"frames": 0, "crc": 0}
        self.tx = {"frames": 0, "bytes": 0}
        self.link_ups = 0
        self.fallbacks = 0
        self.fps_x10 = 0
        self.kbps = 0
        self._win = [time.monotonic(), 0, 0]
        self.decoder.reset()
        self.raw(b"\r\ncable_link (EMULATOR): binary link on this port (115200 baud at boot); use laptop/cable_server.py\r\n")
        self.log(f"cable_link start, reset reason {reason}, previous boot ended in: -")
        self.log("Camera ready: sensor PID 0x26, 640x480 JPEG q12, frame buffers in PSRAM; powered down until the laptop wants video")
        self.log("Wi-Fi up: 192.168.1.99, -60 dBm (EMULATED)")

    def ms(self) -> int:
        return int((time.monotonic() - self.t0) * 1000)

    # ---- output, paced to the simulated rate ----
    def raw(self, data: bytes) -> None:
        now = time.monotonic()
        if now < self.garbled_until:
            data = bytes(random.getrandbits(8) for _ in range(len(data)))
        start = max(now, self.wire_free)
        self.wire_free = start + len(data) * 10 / self.baud
        self.conn.sendall(data)
        wait = self.wire_free - time.monotonic()
        if wait > 0.001:
            time.sleep(min(wait, 3.0))

    def send(self, ftype: int, payload: bytes) -> None:
        data = bytearray(encode_frame(ftype, payload, self.seq))
        self.seq = (self.seq + 1) & 0xFFFF
        if self.args.corrupt and random.random() < self.args.corrupt and len(data) > 16:
            data[random.randrange(12, len(data))] ^= 0x5A
        elif self.lossy_now() and random.random() < self.args.lossy:
            data[random.randrange(2, len(data))] ^= 0x5A
        self.tx["frames"] += 1
        self.tx["bytes"] += len(data)
        self.raw(bytes(data))

    def send_json(self, ftype: int, value: dict) -> None:
        self.send(ftype, json.dumps(value, separators=(",", ":")).encode())

    def log(self, text: str) -> None:
        entry = (len(self.logs) + 1, self.ms(), text)
        self.logs.append(entry)
        self.logs = self.logs[-40:]
        if self.linked:
            self.send_log(entry)

    def send_log(self, entry) -> None:
        n, ms, text = entry
        self.send_json(T_LOG, {"n": n, "t": round(ms / 1000, 3), "msg": text})

    def lossy_now(self) -> bool:
        """--lossy-above: frames get damaged above that rate (like the FTDI adapter at 2,000,000 baud),
        optionally only after --lossy-after seconds of uptime."""
        a = self.args
        return bool(a.lossy_above) and self.baud > a.lossy_above and time.monotonic() - self.t0 >= a.lossy_after

    # ---- frames from the laptop ----
    def on_frame(self, f: Frame) -> None:
        if time.monotonic() < self.garbled_until:
            return  # at a rate it cannot follow, the board decodes nothing
        if self.args.lossy_rx and self.lossy_now() and random.random() < self.args.lossy:
            return  # damaged on the way in as well
        self.rx["frames"] += 1
        self.last_pc = time.monotonic()
        if not self.linked:
            self.hello()
            for e in self.logs:
                self.send_log(e)
            self.linked = True
            self.link_ups += 1
            self.log(f"Laptop link up at {self.baud} baud")
            self.next_status = 0
        if f.type == T_PING:
            self.send(T_PONG, f.payload[:64])
        elif f.type == T_CMD:
            q = {k: v[0] for k, v in parse_qs(f.payload.decode("utf-8", "replace"), keep_blank_values=True).items()}
            self.command(q)

    def hello(self) -> None:
        self.send_json(T_HELLO, {
            "proto": 1, "sketch": "cable_link", "build": "EMULATOR", "uptime_s": self.ms() // 1000,
            "reset_reason": self.reset_reason, "previous_step": "none", "brownout_streak": 0,
            "partition": "app0", "baud": self.baud, "boot_baud": BOOT_BAUD, "bauds": BAUDS,
            "rx_max_payload": 512, "ota_host": "posture-cam", "log_seq": len(self.logs) and self.logs[-1][0],
            "camera_ok": Image is not None, "frame_sizes": list(SIZES), "max_frame_size": "vga",
            "jpeg_qualities": QUALITIES, "fps_max": 30})

    def reply(self, q: dict, ok: bool, msg: str) -> None:
        self.send_json(T_REPLY, {"id": int(q.get("id", 0) or 0), "ok": ok, "msg": msg})

    def command(self, q: dict) -> None:
        cmd = q.get("cmd", "")
        if cmd == "hello":
            self.hello()
            for e in self.logs:
                self.send_log(e)
            return self.reply(q, True, "Hello and log sent.")
        if cmd == "status":
            self.next_status = 0
            return self.reply(q, True, "Status follows.")
        if cmd == "lcd":
            rows = [q.get("l1", ""), q.get("l2", "")]
            if any(len(r) > 16 for r in rows):
                return self.reply(q, False, "Not shown: each line holds at most 16 characters.")
            self.lcd, self.screen = rows, "text"
            msg = "Text shown on the LCD."
            if q.get("beep") == "1":
                self.beep(1)
            return self.reply(q, True, msg)
        if cmd == "screen":
            mode = q.get("mode", "")
            if mode not in ("info", "distance", "camera", "clear"):
                return self.reply(q, False, "Unknown screen mode.")
            self.screen = "text" if mode == "clear" else mode
            if mode == "clear":
                self.lcd = ["", ""]
            self.log(f"Laptop: screen -> {mode}")
            return self.reply(q, True, f"Screen: {mode}.")
        if cmd == "buzz":
            pattern = q.get("pattern", "")
            counts = {"beep": 1, "double": 2, "alert": 3, "stop": 0}
            if pattern == "custom":
                ms, count = int(q.get("ms", 0) or 0), int(q.get("count", 0) or 0)
                if not 20 <= ms <= 500 or not 1 <= count <= 5:
                    return self.reply(q, False, "Not buzzed: 20-500 ms, 1-5 beeps.")
                self.beep(count)
            elif pattern in counts:
                self.beep(counts[pattern])
            else:
                return self.reply(q, False, "Not buzzed: unknown pattern.")
            self.log(f"Laptop: buzz -> {pattern}")
            return self.reply(q, True, "Buzzer stopped." if pattern == "stop" else f"Buzzing: {pattern}")
        if cmd == "us":
            mode = q.get("mode", "")
            if mode not in ("measure", "trigger", "off"):
                return self.reply(q, False, "Unknown ultrasonic mode.")
            self.us_mode = {"trigger": "trigger_only"}.get(mode, mode)
            self.log(f"Laptop: us -> {mode}")
            return self.reply(q, True, f"Ultrasonic: {mode}.")
        if cmd == "camera":
            if "size" in q:
                if q["size"] not in SIZES:
                    return self.reply(q, False, "Not changed: unknown frame size.")
                self.size = q["size"]
                return self.reply(q, True, "Frame size set to %dx%d." % SIZES[self.size])
            if "q" in q:
                if int(q["q"] or 0) not in QUALITIES:
                    return self.reply(q, False, "Not changed: unknown JPEG quality.")
                self.quality = int(q["q"])
                return self.reply(q, True, f"JPEG quality set to {self.quality}.")
            return self.reply(q, False, "Not changed: give size or q.")
        if cmd == "stream":
            if "fps" in q:
                self.fps_cap = max(0, min(30, int(q["fps"] or 0)))
            if q.get("on") == "1":
                if Image is None:
                    return self.reply(q, False, "No video: Pillow is not installed for the emulator.")
                self.video, self.cam_power = True, "on"
                self.log(f"Video started ({SIZES[self.size][0]}x{SIZES[self.size][1]}, q{self.quality})")
                return self.reply(q, True, f"Video on (cap {self.fps_cap} fps, 0 = none).")
            if q.get("on") == "0":
                if self.video:
                    self.log(f"Video stopped ({self.frame_no} frames sent since boot)")
                self.video = False
                self.cam_idle_since = time.monotonic()
                return self.reply(q, True, "Video off.")
            return self.reply(q, True, f"Frame-rate cap {self.fps_cap} (0 = none).")
        if cmd == "baud":
            rate = int(q.get("rate", 0) or 0)
            if rate not in BAUDS:
                return self.reply(q, False, "Not changed: unsupported rate.")
            if self.baud_deadline is not None:
                return self.reply(q, False, "Not now: another rate change is running.")
            if rate == self.baud:
                return self.reply(q, True, f"Already at {rate} baud.")
            self.reply(q, True, f"Switching to {rate} baud: confirm with cmd=baud_ok within 3 s.")
            self.prev_baud, self.baud = self.baud, rate
            self.baud_deadline = time.monotonic() + 3.0
            if rate > self.args.max_baud:
                self.garbled_until = self.baud_deadline
            return None
        if cmd == "baud_ok":
            if self.baud_deadline is not None:
                self.baud_deadline = None
                self.log(f"Link rate {self.baud} baud confirmed")
                return self.reply(q, True, f"Keeping {self.baud} baud.")
            return self.reply(q, True, f"At {self.baud} baud (nothing to confirm).")
        if cmd == "reboot":
            self.reboot_at = time.monotonic() + 0.3
            return self.reply(q, True, "Rebooting.")
        return self.reply(q, False, "Unknown command.")

    def beep(self, count: int) -> None:
        if count:
            self.beeps_total += count
            self.buzz_until = time.monotonic() + 0.3 * count

    # ---- periodic work ----
    def measure(self) -> None:
        self.cycles += 1
        t = time.monotonic()
        if random.random() < 0.06:
            self.last_outcome, self.last_us = "timeout", 0
        else:
            cm = 62 + 6 * math.sin(t / 4) + random.uniform(-0.8, 0.8)
            self.last_outcome, self.last_us = "valid", int(cm * 58.3)
            self.valid.append((cm, t))
        self.window.append(self.last_outcome)
        fresh = [cm for cm, at in self.valid if t - at <= 1.0]
        med = sorted(fresh)[len(fresh) // 2] if fresh else None
        if self.linked:
            self.send_json(T_SENSOR, {
                "n": self.cycles, "t_ms": self.ms(), "outcome": self.last_outcome, "echo_us": self.last_us,
                "cm": round(self.last_us / 58.3, 1) if self.last_outcome == "valid" else None,
                "median_cm": round(med, 1) if med is not None else None, "fresh": med is not None,
                "window_valid": sum(1 for o in self.window if o == "valid"), "window_count": len(self.window)})
        if self.screen == "info":
            self.lcd = [f"PC link {self.baud}" if self.linked else "PC: no link",
                        f"dist {med:.1f} cm" if med is not None else "dist: no reading"]

    def status(self) -> None:
        valid = sum(1 for o in self.window if o == "valid")
        w, h = SIZES[self.size]
        self.send_json(T_STATUS, {
            "sketch": "cable_link", "uptime_ms": self.ms(), "reset_reason": self.reset_reason,
            "previous_step": "none", "brownout_streak": 0, "running_partition": "app0", "ota_active": False,
            "heap": {"internal_free": 151000, "internal_min": 140000, "psram_free": 3500000},
            "link": {"uart_ok": True, "baud": self.baud, "baud_pending": self.baud_deadline is not None,
                     "linked": self.linked, "last_rx_ms_ago": int((time.monotonic() - self.last_pc) * 1000),
                     "rx_frames": self.rx["frames"], "rx_crc_errors": self.rx["crc"], "rx_header_errors": 0,
                     "rx_noise_bytes": 0, "rx_overflows": 0, "rx_framing_errors": 0, "cmd_dropped": 0,
                     "tx_frames": self.tx["frames"], "tx_bytes": self.tx["bytes"], "tx_dropped": 0,
                     "tx_queue_free": 16000, "link_ups": self.link_ups, "baud_fallbacks": self.fallbacks},
            "wifi": {"state": "up", "fail": "", "ip": "192.168.1.99", "rssi_dbm": -60, "ota_ready": True,
                     "ota_host": "posture-cam", "power_save": 1},
            "camera": {"ok": Image is not None, "error": "0x0", "sensor_pid": "0x26", "psram": True,
                       "power": self.cam_power, "video": self.video, "fps_cap": self.fps_cap,
                       "frame_size": self.size, "quality": self.quality, "width": w, "height": h,
                       "fps_x10": self.fps_x10, "kbps": self.kbps, "last_jpeg_bytes": 0,
                       "frames_sent": self.frame_no, "fb_failures": 0, "old_dropped": 0,
                       "capture_ms": 12.0, "send_ms": 1.5, "xclk_mhz": 20},
            "ultrasonic": {"mode": self.us_mode, "interval_ms": 100, "cycles": self.cycles,
                           "fresh": bool(self.valid), "median_cm": None, "last_outcome": self.last_outcome,
                           "last_us": self.last_us, "echo_idle_high": False, "window_count": len(self.window),
                           "window_valid": valid, "window_timeout": len(self.window) - valid,
                           "window_range": 0, "window_busy": 0},
            "lcd": {"addr": "0x27", "ok": True, "screen": self.screen, "row1": self.lcd[0], "row2": self.lcd[1],
                    "i2c_ok": self.cycles * 3, "i2c_failed": 0, "i2c_last_error": "none"},
            "buzzer": {"state": "on" if time.monotonic() < self.buzz_until else "idle", "pulses_left": 0,
                       "beeps_total": self.beeps_total, "off_timer_ok": True}})

    def video_frame(self) -> None:
        w, h = SIZES[self.size]
        self.frame_no += 1
        cap_ms = self.ms()
        img = Image.new("L", (w, h), 40)
        d = ImageDraw.Draw(img)
        for x in range(0, w, 16):  # smooth bands: frame sizes near a real indoor scene, not a stress test
            d.rectangle([x, 0, x + 15, h], fill=40 + (x * 150) // w)
        t = time.monotonic()
        cx, cy = w / 2 + w / 3 * math.cos(t), h / 2 + h / 3 * math.sin(t * 1.3)
        d.ellipse([cx - 22, cy - 22, cx + 22, cy + 22], fill=235)
        d.rectangle([8, 8, 250, 52], fill=0)
        d.text((14, 12), f"EMULATOR frame {self.frame_no}", fill=255)
        d.text((14, 30), f"{w}x{h} q{self.quality} {self.baud} baud", fill=200)
        buf = io.BytesIO()
        img.save(buf, "JPEG", quality=max(20, 95 - (self.quality - 10) * 4))
        jpeg = buf.getvalue()
        meta = struct.pack("<IIIHH", self.frame_no, cap_ms, self.ms(), w, h)
        self.send(T_VIDEO, meta + jpeg)
        self._win[1] += 1
        self._win[2] += len(jpeg)
        span = time.monotonic() - self._win[0]
        if span >= 1.0:
            self.fps_x10 = int(self._win[1] * 10 / span)
            self.kbps = int(self._win[2] * 8 / span / 1000)
            self._win = [time.monotonic(), 0, 0]

    def tick(self) -> None:
        now = time.monotonic()
        if self.reboot_at and now >= self.reboot_at:
            return self.boot("SOFTWARE")
        if self.baud_deadline is not None and now >= self.baud_deadline:
            failed = self.baud
            self.baud, self.baud_deadline, self.garbled_until = self.prev_baud, None, 0.0
            self.fallbacks += 1
            self.decoder.reset()
            self.log(f"Laptop did not confirm {failed} baud within 3 s: back to {self.baud}")
        if self.linked and now - self.last_pc > 5.0:
            self.linked = False
            self.video = False
            self.baud, self.baud_deadline, self.garbled_until = BOOT_BAUD, None, 0.0
            self.decoder.reset()
            self.log("No frame from the laptop for 5 s: link down; back to 115200 baud")
        if not self.video and self.cam_power == "on" and now - self.cam_idle_since > 3.0:
            self.cam_power = "off"
            self.log("Camera powered down (no video wanted)")
        if self.us_mode == "measure" and now >= self.next_sensor:
            self.next_sensor = now + 0.1
            self.measure()
        if self.linked and now >= self.next_status:
            self.next_status = now + 1.0
            self.status()
        if self.linked and self.video and Image is not None and now >= self.next_frame:
            period = max(1 / 25, 1 / self.fps_cap if self.fps_cap else 0)  # sensor ~25 fps at most
            self.next_frame = now + period
            self.video_frame()


def serve(args) -> None:
    srv = socket.create_server(("127.0.0.1", args.port))
    print(f"Board emulator on socket://127.0.0.1:{args.port} (rates above {args.max_baud} fail)", flush=True)
    while True:
        conn, addr = srv.accept()
        print(f"Laptop connected from {addr}", flush=True)
        conn.settimeout(0.01)
        board = Board(conn, args)
        try:
            while True:
                try:
                    data = conn.recv(65536)
                    if not data:
                        break
                    for item in board.decoder.feed(data):
                        if isinstance(item, Frame):
                            board.on_frame(item)
                except socket.timeout:
                    pass
                board.rx["crc"] = board.decoder.crc_errors
                board.tick()
        except OSError as exc:
            print(f"Connection ended: {exc}", flush=True)
        finally:
            conn.close()
        print("Laptop disconnected; waiting for the next connection", flush=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", type=int, default=7777)
    ap.add_argument("--max-baud", type=int, default=921600, help="highest rate that works (simulated)")
    ap.add_argument("--corrupt", type=float, default=0.0, help="fraction of frames with one damaged byte")
    ap.add_argument("--lossy-above", type=int, default=0, help="damage frames only above this rate (0 = off)")
    ap.add_argument("--lossy", type=float, default=0.3, help="fraction damaged above --lossy-above")
    ap.add_argument("--lossy-after", type=float, default=0.0, help="start that damage after this many seconds")
    ap.add_argument("--lossy-rx", action="store_true", help="also drop frames from the laptop at those rates")
    serve(ap.parse_args())
