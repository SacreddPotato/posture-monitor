r"""Posture monitor: MediaPipe pose landmarks on the ESP32-CAM video, neck and trunk inclination, the
HC-SR04 front gap, and feedback on the board's LCD and buzzer, all through laptop/cable_server.py.

    laptop\.venv\Scripts\python.exe laptop\posture_monitor.py                  page: http://127.0.0.1:8001/
    laptop\.venv\Scripts\python.exe laptop\posture_monitor.py --no-buzzer --no-lcd    (watch only)

Needs: laptop/cable_server.py running (it owns the COM port); the virtual environment with MediaPipe
(laptop/requirements-posture.txt); the model file (laptop/get_pose_model.py). Settings live in
laptop/posture_config.toml, and every number there is a proposed starting value requiring calibration.

Per camera frame: JPEG from the cable server's /stream.mjpg -> MediaPipe Pose Landmarker (Tasks API,
VIDEO mode, on this PC; the ESP32-CAM does no inference) -> the visible side's ear, shoulder and hip in
pixels -> neck and trunk inclination (2D posture proxies, not spinal measurements) -> smoothing,
hysteresis and persistence -> good / bad / unknown. The HC-SR04 gap comes from the cable server's
/api/state. Results go back through /api/cmd as LCD text and short buzzer patterns; the board ends every
beep with its own timer. Missing, stale or low-confidence data gives "unknown", never a judgement.
Privacy: frames stay in memory; the only file written is the calibration (two angles).
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import threading
import time
import tomllib
from collections import deque
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
PAGE = HERE / "posture_panel.html"
CALIBRATION_FILE = HERE / "posture_calibration.json"

sys.path.insert(0, str(HERE))
from cable_client import CableServer, MjpegReader, StatePoller  # noqa: E402
from posture_logic import (BAD, CLOSE, OK, REASON_TEXT, AlertScheduler, Calibration, Calibrator,  # noqa: E402
                           DistanceJudge, LcdSync, PoseMeasurer, PostureJudge, Settings, buzz_command, lcd_rows,
                           sensor_reading, to_pixels)

# Colours for the overlay (BGR).
GREEN, RED, AMBER, GREY, WHITE, DARK = (70, 170, 60), (60, 60, 230), (0, 170, 255), (165, 165, 165), (255, 255, 255), (20, 20, 20)
BAD_TEXT = {"neck": "head forward", "trunk": "leaning forward", "both": "head and trunk forward"}
OVERLAY_REASON = {  # short forms of REASON_TEXT for the video banner
    "starting": "starting", "no_server": "no cable server", "link_down": "cable link not ready",
    "no_video": "no video", "no_person": "no person detected", "low_visibility": "ear/shoulder/hip unclear",
    "too_small": "person too far away", "not_side_on": "not a side view", "no_facing": "facing direction unclear",
}


# ---------------------------------------------------------------------------------------------
# Pose model

class PoseEngine:
    """MediaPipe Pose Landmarker (Tasks API) in VIDEO mode: one person, landmarks only."""

    def __init__(self, model_path: Path, conf: dict):
        import mediapipe as mp
        from mediapipe.tasks import python as mp_tasks
        from mediapipe.tasks.python import vision
        self._mp = mp
        options = vision.PoseLandmarkerOptions(
            base_options=mp_tasks.BaseOptions(model_asset_path=str(model_path)),
            running_mode=vision.RunningMode.VIDEO,
            num_poses=1,
            min_pose_detection_confidence=float(conf.get("min_detection_confidence", 0.5)),
            min_pose_presence_confidence=float(conf.get("min_presence_confidence", 0.5)),
            min_tracking_confidence=float(conf.get("min_tracking_confidence", 0.5)),
            output_segmentation_masks=False)
        self.landmarker = vision.PoseLandmarker.create_from_options(options)
        self.connections = [(c.start, c.end) for c in vision.PoseLandmarksConnections.POSE_LANDMARKS]
        self.model_name = model_path.name
        self._last_ts = -1

    def detect(self, rgb, t: float):
        """Landmarks of the first person (33 normalised points), or None. VIDEO mode needs strictly
        increasing timestamps in ms."""
        ts = max(self._last_ts + 1, int(t * 1000))
        self._last_ts = ts
        image = self._mp.Image(image_format=self._mp.ImageFormat.SRGB, data=rgb)
        result = self.landmarker.detect_for_video(image, ts)
        return result.pose_landmarks[0] if result.pose_landmarks else None

    def close(self) -> None:
        self.landmarker.close()


# ---------------------------------------------------------------------------------------------
# Overlay

def _put(cv2, img, text: str, org, scale: float, color, thick: int = 1) -> None:
    """Text with a dark edge for contrast. The edge is the same text shifted by a pixel, not a thicker
    stroke: OpenCV 5 draws thicker text wider, which left a ghost of the last letters."""
    x, y = org
    for dx, dy in ((-1, -1), (1, -1), (-1, 1), (1, 1), (2, 0), (0, 2)):
        cv2.putText(img, text, (x + dx, y + dy), cv2.FONT_HERSHEY_SIMPLEX, scale, DARK, thick, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, thick, cv2.LINE_AA)


def _dashed(cv2, img, p0, p1, color, dash: int = 7, gap: int = 6) -> None:
    length = math.dist(p0, p1)
    if length < 1:
        return
    ux, uy = (p1[0] - p0[0]) / length, (p1[1] - p0[1]) / length
    d = 0.0
    while d < length:
        e = min(d + dash, length)
        cv2.line(img, (int(p0[0] + ux * d), int(p0[1] + uy * d)), (int(p0[0] + ux * e), int(p0[1] + uy * e)),
                 color, 1, cv2.LINE_AA)
        d = e + gap


def draw_overlay(cv2, img, pts, m, pv, dv, connections, calibrating_s) -> None:
    """Landmarks and the measured ear-shoulder-hip chain on the frame (in place)."""
    h, w = img.shape[:2]
    k = max(0.6, w / 640)  # text and band scale with the frame size (640x480 by default)
    if pts:
        for a, b in connections:
            if pts[a].vis > 0.5 and pts[b].vis > 0.5:
                cv2.line(img, (int(pts[a].x), int(pts[a].y)), (int(pts[b].x), int(pts[b].y)), (200, 200, 200), 1,
                         cv2.LINE_AA)
        for p in pts:
            if p.vis > 0.5:
                cv2.circle(img, (int(p.x), int(p.y)), 2, (220, 220, 220), -1, cv2.LINE_AA)
    if pv.state == BAD:
        color = RED
    elif pv.state == OK:
        color = AMBER if pv.pending == BAD else GREEN
    else:
        color = AMBER if pv.reason == "checking" else GREY
    if m is not None and m.points and m.facing is not None:
        ear, sho, hip = m.points["ear"], m.points["shoulder"], m.points.get("hip")  # no hip in neck-only mode
        e, s = (int(ear.x), int(ear.y)), (int(sho.x), int(sho.y))
        _dashed(cv2, img, s, (s[0], s[1] - int(math.dist(s, e))), WHITE)  # vertical through the shoulder
        cv2.line(img, s, e, color, 4, cv2.LINE_AA)
        joints = [e, s]
        if hip is not None:
            hp = (int(hip.x), int(hip.y))
            _dashed(cv2, img, hp, (hp[0], hp[1] - int(math.dist(hp, s))), WHITE)  # and through the hip
            cv2.line(img, hp, s, color, 4, cv2.LINE_AA)
            joints.append(hp)
        for p in joints:
            cv2.circle(img, p, 7, color, -1, cv2.LINE_AA)
            cv2.circle(img, p, 7, WHITE, 1, cv2.LINE_AA)
        labels = []
        if m.neck_deg is not None:
            labels.append((f"neck {m.neck_deg:.0f} deg", ((e[0] + s[0]) // 2, (e[1] + s[1]) // 2)))
        if m.trunk_deg is not None and hip is not None:
            labels.append((f"trunk {m.trunk_deg:.0f} deg", ((s[0] + hp[0]) // 2, (s[1] + hp[1]) // 2)))
        elif m.mode == "neck_only":
            labels.append(("trunk: hip hidden", (s[0], s[1] + int(30 * k))))
        back = min(p[0] for p in joints) if m.facing > 0 else max(p[0] for p in joints)
        for text, (_, y) in labels:  # behind the person (clear of the face and the dashed verticals)
            (tw, _), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.55 * k, 2)
            x = back - tw - 14 if m.facing > 0 else back + 14
            _put(cv2, img, text, (max(4, min(w - tw - 4, x)), y), 0.55 * k, WHITE, 2)
    # Banner: the verdict on the left, the distance on the right.
    band = img[0:int(34 * k), :]
    band[:] = (band * 0.35).astype(band.dtype)
    if calibrating_s is not None:
        text, color = f"CALIBRATING {math.ceil(calibrating_s)} s: sit upright, side-on", AMBER
    elif pv.state == BAD:
        text = f"BAD POSTURE: {BAD_TEXT.get(pv.reason, pv.reason)}"
    elif pv.state == OK and pv.pending == BAD:
        text = f"OVER THE LIMIT: alert in {pv.pending_s:.0f} s"
    elif pv.state == OK:
        text = "NECK GOOD (hip hidden)" if pv.mode == "neck_only" else "POSTURE GOOD"
    elif pv.reason == "checking":
        text = "CHECKING POSTURE"
    else:
        text = f"UNKNOWN: {OVERLAY_REASON.get(pv.reason, pv.reason)}"
    _put(cv2, img, text, (10, int(23 * k)), 0.6 * k, color, 2)
    if dv.gap_cm is not None:
        dtext = f"TOO CLOSE {dv.gap_cm:.0f} cm" if dv.state == CLOSE else f"gap {dv.gap_cm:.0f} cm"
        dcolor = RED if dv.state == CLOSE else (AMBER if dv.pending == CLOSE else WHITE)
    else:
        dtext, dcolor = "gap: -", GREY
    (tw, _), _ = cv2.getTextSize(dtext, cv2.FONT_HERSHEY_SIMPLEX, 0.6 * k, 2)
    _put(cv2, img, dtext, (w - tw - 10, int(23 * k)), 0.6 * k, dcolor, 2)
    _put(cv2, img, "2D posture proxies, not a medical measurement", (10, h - 10), 0.4 * k, (210, 210, 210), 1)


# ---------------------------------------------------------------------------------------------
# Board output (LCD text and buzzer) through the cable server

class BoardOutput(threading.Thread):
    """Sends LCD text and buzzer patterns to the board off the inference thread: a command can wait up to
    3 s for the board's reply. Buzzer requests older than 2 s are dropped rather than sent late."""

    def __init__(self, server: CableServer, poller: StatePoller, s: Settings, event, lcd_on: bool):
        super().__init__(name="board-output", daemon=True)
        self.server, self.poller, self.s, self.event = server, poller, s, event
        self.lcd_on = lcd_on
        self._lock = threading.Lock()
        self._rows: tuple[str, str] | None = None
        self._buzz: tuple[str, dict, float] | None = None
        self._stop_event = threading.Event()
        self.sync = LcdSync(s.lcd_min_interval_s)
        self._handover = False   # give the LCD back to the board's info screen once
        self._last_lcd_msg: str | None = None
        self.last_buzz: dict | None = None

    def stop(self) -> None:
        self._stop_event.set()

    def set_rows(self, rows: tuple[str, str]) -> None:
        with self._lock:
            self._rows = rows

    def buzz(self, alert: str, params: dict) -> None:
        with self._lock:
            self._buzz = (alert, params, time.monotonic())

    def set_lcd(self, on: bool) -> None:
        self.lcd_on = on
        self.sync.forget()
        self._handover = not on

    def run(self) -> None:
        while not self._stop_event.wait(0.1):
            try:
                self._tick()
            except Exception as exc:  # never let one bad reply stop the output
                self.event(f"Board output error: {exc}")

    def _tick(self) -> None:
        state, age = self.poller.snapshot()
        ready = (state is not None and age is not None and age < 2.0
                 and (state.get("server") or {}).get("state") == "ready")
        with self._lock:
            buzz, self._buzz = self._buzz, None
            rows = self._rows
        now = time.monotonic()
        if buzz is not None:
            alert, params, at = buzz
            if not ready:
                self.event(f"{alert.capitalize()} alert: no beep, the cable link is not ready")
            elif now - at <= 2.0:
                reply = self.server.command(params)
                self.last_buzz = {"alert": alert, "ok": bool(reply.get("ok")), "msg": reply.get("msg"),
                                  "time": time.time()}
                self.event(f"{alert.capitalize()} alert -> buzzer: {reply.get('msg')}")
        if not ready:
            return
        if not self.lcd_on:
            if self._handover and self.server.command({"cmd": "screen", "mode": "info"}).get("ok"):
                self._handover = False
            return
        if rows is None:
            return
        lcd = (state.get("status") or {}).get("lcd") or {}
        board = (lcd.get("row1", ""), lcd.get("row2", "")) if lcd.get("screen") == "text" else ("", "\x00")
        if self.sync.due(now, rows, board):
            reply = self.server.command({"cmd": "lcd", "l1": rows[0], "l2": rows[1]})
            if reply.get("ok"):
                self.sync.mark_sent(now, rows)
                self._last_lcd_msg = None
            else:
                self.sync.sent_at = now  # retry after the minimum interval, not at once
                if reply.get("msg") != self._last_lcd_msg:
                    self._last_lcd_msg = reply.get("msg")
                    self.event(f"LCD update failed: {reply.get('msg')}")

    def farewell(self) -> None:
        """On exit: say so on the LCD, so it never keeps showing a stale verdict."""
        if self.lcd_on:
            reply = self.server.command({"cmd": "lcd", "l1": "Posture monitor", "l2": "stopped"}, timeout=4.0)
            if not reply.get("ok"):
                print(f"Could not update the LCD on exit: {reply.get('msg')}")


# ---------------------------------------------------------------------------------------------
# Monitor: the processing loop

def load_calibration(path: Path) -> tuple[Calibration | None, str]:
    if not path.exists():
        return None, "No calibration yet: the uncalibrated limits apply (page: Calibrate)."
    try:
        cal = Calibration.from_dict(json.loads(path.read_text("utf-8")))
    except Exception as exc:
        return None, f"Ignoring {path.name} ({exc}); the uncalibrated limits apply."
    return cal, (f"Calibration from {cal.created} loaded: neutral neck {cal.neck_deg:.1f} deg, "
                 f"trunk {cal.trunk_deg:.1f} deg.")


def _r(value, digits: int = 1):
    return None if value is None else round(value, digits)


class Monitor:
    def __init__(self, s: Settings, server: CableServer, engine: PoseEngine, buzzer_on: bool, lcd_on: bool):
        import cv2
        import numpy as np
        self.cv2, self.np = cv2, np
        self.s, self.server, self.engine = s, server, engine
        self.events: deque = deque(maxlen=80)
        self._event_n = 0
        self._events_lock = threading.Lock()
        self.reader = MjpegReader(server)
        self.poller = StatePoller(server)
        self.output = BoardOutput(server, self.poller, s, self.event, lcd_on)
        self.measurer = PoseMeasurer(s)
        cal, msg = load_calibration(CALIBRATION_FILE)
        self.event(msg)
        self.posture = PostureJudge(s, cal)
        self.distance = DistanceJudge(s)
        self.calibrator = Calibrator(s)
        self.alerts = AlertScheduler(s)
        self.buzzer_on = buzzer_on
        self._actions: deque = deque()
        self._stop_event = threading.Event()
        self._public: dict = {}
        self._public_lock = threading.Lock()
        self._view_cond = threading.Condition()
        self._view: tuple[int, bytes] | None = None
        self._view_seq = 0
        self.infer_ms: float | None = None
        self.infer_fps = 0.0
        self._last_infer: float | None = None
        self._frame_size: tuple[int, int] | None = None
        self._last_states = (None, None, None, None)

    # ---- called from other threads ----

    def event(self, text: str) -> None:
        with self._events_lock:
            self._event_n += 1
            self.events.append({"n": self._event_n, "t": time.time(), "text": text})
        print(f"[{time.strftime('%H:%M:%S')}] {text}", flush=True)

    def request(self, action: str, value=None) -> None:
        """Page actions run in the processing thread: calibrate, cancel, clear, buzzer, lcd."""
        self._actions.append((action, value))

    def public_state(self) -> dict:
        with self._public_lock:
            state = dict(self._public)
        with self._events_lock:
            state["events"] = list(self.events)[-40:]
        return state

    def wait_view(self, after: int | None, timeout: float) -> tuple[int, bytes] | None:
        with self._view_cond:
            ok = self._view_cond.wait_for(lambda: self._view is not None and self._view[0] != after, timeout)
            return self._view if ok else None

    def stop(self) -> None:
        self._stop_event.set()

    # ---- processing thread ----

    def run(self) -> None:
        self.reader.start()
        self.poller.start()
        self.output.start()
        last_seq = None
        while not self._stop_event.is_set():
            frame = self.reader.wait_frame(last_seq, timeout=0.2)
            t = time.monotonic()
            self._apply_actions(t)
            state, poll_age = self.poller.snapshot()
            m = pts = img = None
            if frame is not None:
                last_seq = frame.seq
                img = self.cv2.imdecode(self.np.frombuffer(frame.jpeg, self.np.uint8), self.cv2.IMREAD_COLOR)
                if img is None:
                    pv = self.posture.update(t, None, "no_video")
                else:
                    h, w = img.shape[:2]
                    self._frame_size = (w, h)
                    landmarks = self._detect(img, t)
                    pts = to_pixels(landmarks, w, h) if landmarks else None
                    m = self.measurer.measure(pts, w, h)
                    pv = self.posture.update(t, m)
            else:
                latest = self.reader.latest()
                if latest is None or t - latest.received > self.s.frame_stale_s:
                    pv = self.posture.update(t, None, self._video_reason(state, poll_age))
                else:
                    pv = self.posture.verdict(t)
            raw_cm, why = sensor_reading(state, poll_age, self.s)
            dv = self.distance.update(t, raw_cm, why)
            if self.calibrator.running:
                if frame is not None:
                    self.calibrator.add(m)
                done = self.calibrator.finish_if_due(t)
                if done is not None:
                    cal, msg = done
                    self.event(msg)
                    if cal is not None:
                        self.posture.set_calibration(cal, t)
                        self._save_calibration(cal)
                    pv = self.posture.verdict(t)
            calibrating_s = self.calibrator.remaining(t)
            quiet = calibrating_s is not None
            alert = self.alerts.update(t, {"posture": pv.state == BAD and not quiet,
                                           "distance": dv.state == CLOSE and not quiet}, muted=not self.buzzer_on)
            if alert is not None:
                pattern = self.s.posture_pattern if alert == "posture" else self.s.distance_pattern
                self.output.buzz(alert, buzz_command(pattern))
            rows = lcd_rows(t, pv, dv, calibrating_s, self.s.lcd_page_s)
            self.output.set_rows(rows)
            self._log_changes(pv, dv)
            if img is not None:
                self._publish_view(img, pts, m, pv, dv, calibrating_s)
            self._publish_state(t, frame, m, pv, dv, rows, state, poll_age, calibrating_s, landmarks_found=pts is not None)

    def shutdown(self) -> None:
        self.stop()
        self.output.stop()
        self.output.farewell()
        self.reader.stop()
        self.poller.stop()

    def _detect(self, img, t: float):
        start = time.perf_counter()
        try:
            landmarks = self.engine.detect(self.cv2.cvtColor(img, self.cv2.COLOR_BGR2RGB), t)
        except Exception as exc:
            self.event(f"Pose model error: {exc}")
            return None
        ms = (time.perf_counter() - start) * 1000
        self.infer_ms = ms if self.infer_ms is None else self.infer_ms + 0.1 * (ms - self.infer_ms)
        if self._last_infer is not None and t > self._last_infer:
            rate = 1.0 / (t - self._last_infer)
            self.infer_fps = rate if self.infer_fps == 0 else self.infer_fps + 0.1 * (rate - self.infer_fps)
        self._last_infer = t
        return landmarks

    def _video_reason(self, state: dict | None, poll_age: float | None) -> str:
        if state is None or poll_age is None or poll_age > 2.0:
            return "no_server"
        if (state.get("server") or {}).get("state") != "ready":
            return "link_down"
        return "no_video"

    def _apply_actions(self, t: float) -> None:
        while self._actions:
            action, value = self._actions.popleft()
            if action == "calibrate":
                self.calibrator.start(t)
                self.event(f"Calibration started: sit upright and side-on, in your own neutral posture, for "
                           f"{self.s.calibration_s:g} s.")
            elif action == "cancel" and self.calibrator.running:
                self.calibrator.cancel()
                self.event("Calibration cancelled.")
            elif action == "clear":
                self.calibrator.cancel()
                self.posture.set_calibration(None, t)
                try:
                    CALIBRATION_FILE.unlink(missing_ok=True)
                except OSError as exc:
                    self.event(f"Could not delete {CALIBRATION_FILE.name}: {exc}")
                self.event("Calibration cleared: the uncalibrated limits apply.")
            elif action == "buzzer":
                self.buzzer_on = bool(value)
                self.event(f"Buzzer alerts {'on' if self.buzzer_on else 'off'}.")
            elif action == "lcd":
                self.output.set_lcd(bool(value))
                self.event("LCD output on." if value else "LCD output off: the board shows its own info screen.")

    def _save_calibration(self, cal: Calibration) -> None:
        try:
            tmp = CALIBRATION_FILE.with_suffix(".tmp")
            tmp.write_text(json.dumps(cal.to_dict(), indent=2) + "\n", "utf-8")
            tmp.replace(CALIBRATION_FILE)
        except OSError as exc:
            self.event(f"Calibration not saved ({exc}); it applies until this program stops.")

    def _log_changes(self, pv, dv) -> None:
        bad_reason = pv.reason if pv.state == BAD else None
        mode = pv.mode if pv.state in (OK, BAD) else None
        states = (pv.state, bad_reason, mode, dv.state)
        if states == self._last_states:
            return
        old_p, old_bad, old_mode, old_d = self._last_states
        if (pv.state, bad_reason, mode) != (old_p, old_bad, old_mode):
            neck = "-" if pv.neck_deg is None else f"{pv.neck_deg:.0f}"
            trunk = ("unknown (hip hidden: neck only)" if pv.trunk_deg is None
                     else f"{pv.trunk_deg:.0f}/{pv.trunk_limit:.0f} deg")
            angles = f"neck {neck}/{pv.neck_limit:.0f} deg, trunk {trunk}"
            if pv.state == BAD:
                self.event(f"Posture: BAD ({BAD_TEXT.get(pv.reason, pv.reason)}; {angles})")
            elif pv.state == OK:
                self.event(f"Posture: good ({angles})")
            else:
                self.event(f"Posture: unknown ({REASON_TEXT.get(pv.reason, pv.reason)})")
        if dv.state != old_d:
            if dv.state == CLOSE:
                self.event(f"Distance: TOO CLOSE ({dv.gap_cm:.0f} cm < {dv.limit_cm:.0f} cm)")
            elif dv.state == OK and dv.pending == CLOSE:
                self.event(f"Distance: {dv.gap_cm:.0f} cm, under the {dv.limit_cm:.0f} cm limit (alert if it lasts "
                           f"{self.s.close_after_s:g} s)")
            elif dv.state == OK:
                self.event(f"Distance: ok ({dv.gap_cm:.0f} cm)")
            else:
                self.event(f"Distance: unknown ({REASON_TEXT.get(dv.reason, dv.reason)})")
        self._last_states = states

    def _publish_view(self, img, pts, m, pv, dv, calibrating_s) -> None:
        draw_overlay(self.cv2, img, pts, m, pv, dv, self.engine.connections, calibrating_s)
        ok, buf = self.cv2.imencode(".jpg", img, [int(self.cv2.IMWRITE_JPEG_QUALITY), 80])
        if ok:
            with self._view_cond:
                self._view_seq += 1
                self._view = (self._view_seq, buf.tobytes())
                self._view_cond.notify_all()

    def _publish_state(self, t, frame, m, pv, dv, rows, state, poll_age, calibrating_s, landmarks_found) -> None:
        server = (state or {}).get("server") or {}
        lcd = ((state or {}).get("status") or {}).get("lcd") or {}
        latest = self.reader.latest()
        cal = self.posture.calibration
        public = {
            "time": time.time(),
            "cable_server": {"url": self.server.base_url, "reachable": poll_age is not None and poll_age < 2.0,
                             "error": self.poller.error, "link_state": server.get("state"), "baud": server.get("baud")},
            "video": {"connected": self.reader.connected, "error": self.reader.error, "fps_in": round(self.reader.fps, 1),
                      "frame_age_s": _r(t - latest.received, 2) if latest else None,
                      "size": list(self._frame_size) if self._frame_size else None},
            "inference": {"model": self.engine.model_name, "fps": round(self.infer_fps, 1), "ms": _r(self.infer_ms),
                          "person": landmarks_found if frame is not None else None},
            "posture": {"state": pv.state, "reason": pv.reason, "text": REASON_TEXT.get(pv.reason, BAD_TEXT.get(pv.reason, pv.reason)),
                        "mode": pv.mode, "neck_deg": _r(pv.neck_deg), "trunk_deg": _r(pv.trunk_deg),
                        "neck_limit": _r(pv.neck_limit), "trunk_limit": _r(pv.trunk_limit),
                        "calibrated": pv.calibrated, "pending": pv.pending, "pending_s": _r(pv.pending_s),
                        "for_s": _r(t - pv.since, 0)},
            "distance": {"state": dv.state, "reason": dv.reason, "text": REASON_TEXT.get(dv.reason, dv.reason),
                         "raw_cm": _r(dv.raw_cm), "gap_cm": _r(dv.gap_cm), "limit_cm": dv.limit_cm,
                         "offset_cm": self.s.offset_cm, "pending": dv.pending, "pending_s": _r(dv.pending_s),
                         "for_s": _r(t - dv.since, 0)},
            "calibration": {"running": calibrating_s is not None, "remaining_s": _r(calibrating_s),
                            "frames": self.calibrator.frames if calibrating_s is not None else None,
                            "need": self.s.calibration_min_samples,
                            "extended": calibrating_s is not None and t - self.calibrator.started >= self.s.calibration_s,
                            "neutral": cal.to_dict() if cal else None, "seconds": self.s.calibration_s},
            "outputs": {"buzzer": self.buzzer_on, "lcd": self.output.lcd_on, "lcd_rows": list(rows),
                        "board_lcd": {"screen": lcd.get("screen"), "row1": lcd.get("row1"), "row2": lcd.get("row2"),
                                      "ok": lcd.get("ok")} if lcd else None,
                        "last_buzz": self.output.last_buzz},
            "settings": {"too_close_cm": self.s.too_close_cm, "offset_cm": self.s.offset_cm,
                         "neck_limit_deg": self.s.neck_limit_deg, "trunk_limit_deg": self.s.trunk_limit_deg,
                         "neck_margin_deg": self.s.neck_margin_deg, "trunk_margin_deg": self.s.trunk_margin_deg,
                         "bad_after_s": self.s.bad_after_s, "close_after_s": self.s.close_after_s,
                         "repeat_s": self.s.repeat_s},
        }
        if frame is not None:
            public["pose"] = None if m is None else {
                "ok": m.ok, "reason": m.reason, "text": REASON_TEXT.get(m.reason, m.reason) if not m.ok else "usable",
                "mode": m.mode, "side": m.side, "facing": {1: "right", -1: "left"}.get(m.facing),
                "neck_deg": _r(m.neck_deg), "trunk_deg": _r(m.trunk_deg), "min_vis": _r(m.min_vis, 2),
                "shoulder_spread": _r(m.shoulder_spread, 2) if m.shoulder_spread not in (None, math.inf) else None,
                "torso_frac": _r(m.torso_frac, 2)}
        with self._public_lock:
            if frame is None:  # no new frame this round: keep the last pose while the video is fresh
                fresh = latest is not None and t - latest.received <= self.s.frame_stale_s
                public["pose"] = self._public.get("pose") if fresh else None
            self._public = public


# ---------------------------------------------------------------------------------------------
# Page server (this PC only)

class PageServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = False  # on Windows reuse would let two servers share the port silently

    def __init__(self, addr, monitor: Monitor):
        super().__init__(addr, PageHandler)
        self.monitor = monitor
        self.allowed_hosts = {f"127.0.0.1:{addr[1]}", f"localhost:{addr[1]}", f"[::1]:{addr[1]}"}


class PageHandler(BaseHTTPRequestHandler):
    server_version = "posture_monitor/1"
    protocol_version = "HTTP/1.1"

    def log_message(self, fmt, *args):  # quiet: the page polls twice a second
        pass

    def _host_ok(self) -> bool:
        # Only requests addressed to this PC by name (no DNS-rebinding tricks from other web pages).
        if self.headers.get("Host", "") in self.server.allowed_hosts:
            return True
        self._send(HTTPStatus.FORBIDDEN, b"Forbidden host\n", "text/plain")
        return False

    def _send(self, code: int, body: bytes, ctype: str) -> None:
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _json(self, value, code: int = 200) -> None:
        self._send(code, json.dumps(value).encode(), "application/json")

    def do_GET(self):
        if not self._host_ok():
            return
        path = urlsplit(self.path).path
        mon: Monitor = self.server.monitor
        if path in ("/", "/index.html"):
            try:
                self._send(200, PAGE.read_bytes(), "text/html; charset=utf-8")
            except OSError as exc:
                self._send(500, f"posture_panel.html missing: {exc}\n".encode(), "text/plain")
        elif path == "/api/state":
            self._json(mon.public_state())
        elif path == "/frame.jpg":
            view = mon.wait_view(None, 0)
            if view is None:
                self._send(404, b"No frame yet\n", "text/plain")
            else:
                self._send(200, view[1], "image/jpeg")
        elif path == "/stream.mjpg":
            self._stream(mon)
        elif path == "/favicon.ico":
            self._send(204, b"", "image/x-icon")
        else:
            self._send(404, b"Not found\n", "text/plain")

    def _stream(self, mon: Monitor) -> None:
        self.close_connection = True
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        last = None
        try:
            while True:
                view = mon.wait_view(last, timeout=10.0)
                if view is None:
                    continue
                last = view[0]
                head = f"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: {len(view[1])}\r\n\r\n".encode()
                self.wfile.write(head + view[1] + b"\r\n")
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
            pass  # the viewer left

    def do_POST(self):
        if not self._host_ok():
            return
        if self.headers.get("Content-Type", "").split(";")[0].strip() != "application/json":
            self._json({"ok": False, "msg": "Use Content-Type: application/json"}, 415)
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if length > 4096:
                raise ValueError("too long")
            body = json.loads(self.rfile.read(length) or b"{}")
            if not isinstance(body, dict):
                raise ValueError("not an object")
        except ValueError as exc:
            self._json({"ok": False, "msg": f"Bad request: {exc}"}, 400)
            return
        mon: Monitor = self.server.monitor
        path = urlsplit(self.path).path
        if path == "/api/calibrate":
            action = body.get("action")
            if action == "start":
                mon.request("calibrate")
                self._json({"ok": True, "msg": f"Calibrating for {mon.s.calibration_s:g} s: sit upright, side-on."})
            elif action in ("cancel", "clear"):
                mon.request(action)
                self._json({"ok": True, "msg": "Calibration cancelled." if action == "cancel" else "Calibration cleared."})
            else:
                self._json({"ok": False, "msg": "Unknown action."}, 400)
        elif path == "/api/outputs":
            done = []
            for key in ("buzzer", "lcd"):
                if key in body:
                    if not isinstance(body[key], bool):
                        self._json({"ok": False, "msg": f"{key} must be true or false"}, 400)
                        return
                    mon.request(key, body[key])
                    done.append(f"{key} {'on' if body[key] else 'off'}")
            self._json({"ok": bool(done), "msg": ", ".join(done) or "Nothing to change."})
        else:
            self._send(404, b"Not found\n", "text/plain")


# ---------------------------------------------------------------------------------------------

def main() -> int:
    ap = argparse.ArgumentParser(description="Posture monitor: pose landmarks + HC-SR04 -> LCD and buzzer.")
    ap.add_argument("--config", default=str(HERE / "posture_config.toml"))
    ap.add_argument("--server", help="cable server URL (default from the config: http://127.0.0.1:8000)")
    ap.add_argument("--page-port", type=int, help="this program's page port (default from the config, 8001)")
    ap.add_argument("--model", help="pose model file (default from the config)")
    ap.add_argument("--no-buzzer", action="store_true", help="start with buzzer alerts off")
    ap.add_argument("--no-lcd", action="store_true", help="leave the board's LCD alone")
    args = ap.parse_args()

    try:
        with open(args.config, "rb") as f:
            conf = tomllib.load(f)
        s = Settings.from_config(conf)
    except (OSError, ValueError) as exc:
        print(f"Config problem in {args.config}: {exc}")
        return 2
    os.environ.setdefault("GLOG_minloglevel", "2")  # quieter MediaPipe start-up logs
    try:
        import cv2  # noqa: F401
        import mediapipe  # noqa: F401
        import numpy  # noqa: F401
    except ImportError as exc:
        print(f"{exc.name} is missing. Run this with the project's virtual environment:\n"
              r"    laptop\.venv\Scripts\python.exe laptop\posture_monitor.py" "\n(setup: laptop/README.md)")
        return 2
    model = Path(args.model or conf.get("model", {}).get("path", "models/pose_landmarker_full.task"))
    model = model if model.is_absolute() else ROOT / model
    if not model.exists():
        print(f"Model file missing: {model}\nDownload it with:  py laptop/get_pose_model.py full")
        return 2
    try:
        server = CableServer(args.server or conf.get("cable_server", {}).get("url", "http://127.0.0.1:8000"))
    except ValueError as exc:
        print(exc)
        return 2
    port = args.page_port or int(conf.get("page", {}).get("port", 8001))

    engine = PoseEngine(model, conf.get("model", {}))
    monitor = Monitor(s, server, engine, buzzer_on=s.buzzer and not args.no_buzzer, lcd_on=s.lcd and not args.no_lcd)
    try:
        page = PageServer(("127.0.0.1", port), monitor)
    except OSError as exc:
        print(f"Cannot listen on 127.0.0.1:{port}: {exc} (is posture_monitor.py already running?)")
        engine.close()
        return 1
    threading.Thread(target=page.serve_forever, kwargs={"poll_interval": 0.5}, name="page", daemon=True).start()
    print(f"Posture page: http://127.0.0.1:{port}/   (cable server {server.base_url}; Ctrl+C to stop)", flush=True)
    monitor.event(f"Model {engine.model_name}; buzzer {'on' if monitor.buzzer_on else 'off'}, "
                  f"LCD {'on' if monitor.output.lcd_on else 'off'}; too close below {s.too_close_cm:g} cm.")
    try:
        monitor.run()
    except KeyboardInterrupt:
        pass
    finally:
        monitor.shutdown()
        page.shutdown()
        page.server_close()
        engine.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
