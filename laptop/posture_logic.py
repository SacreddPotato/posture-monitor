"""Posture rules for laptop/posture_monitor.py.

Geometry (neck and trunk inclination from MediaPipe Pose landmarks), confidence checks, smoothing, the
posture and distance judgements with persistence and hysteresis, the buzzer schedule and the 16x2 LCD
text. Pure Python (no MediaPipe, OpenCV or NumPy), so laptop/test_posture_logic.py tests it on its own.

Read this before changing a number:
* Every threshold, margin, delay and smoothing constant comes from Settings (laptop/posture_config.toml)
  and is a PROPOSED STARTING VALUE that needs calibration with the real camera position, chair, desk and
  person. None has been validated.
* The angles are 2D posture proxies measured in the image: the ear-shoulder and shoulder-hip lines against
  the image vertical. They are not measurements of vertebrae, spinal curvature or anatomical neck
  alignment, and they change with camera tilt, perspective, body rotation, occlusion and clothing.
* The HC-SR04 reading is the sensor-to-reflector gap, not a guaranteed torso distance; offset_cm moves it
  to another reference point.
* Missing, stale or low-confidence data gives the "unknown" state, never a posture judgement. With the hip
  hidden (desk, armrest, frame edge) but the ear and shoulder clear, only the neck is judged and the trunk is
  reported unknown ("neck only"; neck_only_fallback in the config).
"""

from __future__ import annotations

import math
import statistics
import time
from dataclasses import dataclass, field, fields

# MediaPipe Pose landmark indices (33-point model).
NOSE = 0
LEFT_EAR, RIGHT_EAR = 7, 8
LEFT_SHOULDER, RIGHT_SHOULDER = 11, 12
LEFT_HIP, RIGHT_HIP = 23, 24
SIDES = {"left": (LEFT_EAR, LEFT_SHOULDER, LEFT_HIP), "right": (RIGHT_EAR, RIGHT_SHOULDER, RIGHT_HIP)}

UNKNOWN, OK, BAD, CLOSE = "unknown", "ok", "bad", "close"
LCD_COLS = 16
BUZZ_PRESETS = ("beep", "double", "alert")  # runBuzz() in firmware/cable_link/cable_link.ino
SENSOR_MIN_CM, SENSOR_MAX_CM = 2.0, 400.0   # HC-SR04 range, as US_MIN_ECHO_US / US_MAX_ECHO_US in the sketch
SETTING_SECTIONS = ("quality", "smoothing", "posture", "distance", "alerts")

# Why a judgement is unknown, for the page (the LCD texts are in lcd_rows()).
REASON_TEXT = {
    "starting": "Starting",
    "no_server": "Cable server not reachable (is laptop/cable_server.py running?)",
    "link_down": "Cable link to the board not ready",
    "no_video": "No video from the board",
    "no_person": "No person detected",
    "low_visibility": "Ear, shoulder or hip not clearly visible",
    "too_small": "Person too small in the image (too far from the camera)",
    "not_side_on": "Not a side view: both shoulders far apart in the image",
    "no_facing": "Facing direction unclear (nose not visible)",
    "checking": "Checking posture",
    "no_data": "No recent HC-SR04 data from the board",
    "sensor_off": "HC-SR04 switched off on the board (cable page: Sensor > Measure)",
    "no_reading": "No valid echo in the last second (nothing in range, or a sensor fault)",
}


# ---------------------------------------------------------------------------------------------
# Settings

@dataclass
class Settings:
    """Every value is a proposed starting value requiring calibration (see laptop/posture_config.toml)."""
    # [quality]
    min_visibility: float = 0.5        # ear, shoulder and hip of the chosen side must all reach this
    max_shoulder_spread: float = 0.5   # horizontal shoulder distance / torso length; above = not side-on
    min_torso_frac: float = 0.12       # shoulder-hip length / image height; below = too far away
    min_facing_frac: float = 0.1       # nose ahead of the ear by this x torso length to set the facing side
    side_switch_margin: float = 0.1    # visibility lead the other side needs before the chosen side changes
    neck_only_fallback: bool = True    # hip hidden but ear and shoulder clear: judge the neck alone (trunk unknown)
    hip_hysteresis: float = 0.1        # once seen, the hip counts as visible down to min_visibility - this
    torso_per_neck: float = 2.5        # approx. shoulder-hip / ear-shoulder length: scales the side-view, size and
                                       # facing checks when the hip is hidden
    frame_stale_s: float = 1.5         # no new frame for this long = video unavailable
    sensor_stale_s: float = 1.0        # SENSOR data older than this = distance unavailable
    unknown_grace_s: float = 1.0       # gaps in usable data shorter than this keep the current state
    # [smoothing]
    tau_s: float = 0.6                 # time constant of the exponential smoothing of both angles
    # [posture]
    neck_limit_deg: float = 25.0       # uncalibrated limits (forward inclination from vertical)
    trunk_limit_deg: float = 15.0
    neck_margin_deg: float = 12.0      # calibrated limits = neutral angle + margin
    trunk_margin_deg: float = 10.0
    hysteresis_deg: float = 3.0        # an angle over its limit counts as over until limit - this
    bad_after_s: float = 5.0           # bad posture must last this long before the alert
    good_after_s: float = 2.0          # good posture must last this long to end it
    calibration_s: float = 5.0         # length of the neutral-posture calibration
    calibration_min_samples: int = 15  # usable frames the calibration needs
    calibration_max_s: float = 10.0    # too few usable frames after calibration_s (slow video): keep collecting up to this
    # [distance]
    too_close_cm: float = 40.0         # gap below this = too close (user's starting value, 2026-12-01)
    offset_cm: float = 0.0             # gap = sensor reading - offset_cm (mounting offset)
    hysteresis_cm: float = 3.0         # too close until the gap exceeds too_close_cm + this
    close_after_s: float = 3.0         # too close must last this long before the alert
    clear_after_s: float = 2.0         # and must be over for this long to end it
    # [alerts]
    buzzer: bool = True                # buzzer alerts at start (the page can switch them off)
    lcd: bool = True                   # posture text on the board's LCD at start
    posture_pattern: str = "double"    # firmware preset (beep, double, alert) or custom:<ms>:<count>
    distance_pattern: str = "custom:60:3"
    repeat_s: float = 30.0             # beep again while the alert lasts; 0 = once per alert
    min_gap_s: float = 3.0             # no two buzzer patterns closer together than this
    lcd_min_interval_s: float = 1.0    # at most one LCD update per this many seconds
    lcd_page_s: float = 3.0            # page time when two alerts share the LCD

    @classmethod
    def from_config(cls, conf: dict) -> Settings:
        """Settings from the parsed TOML; unknown keys are errors, so a typo cannot pass silently."""
        names = {f.name for f in fields(cls)}
        values = {}
        for section in SETTING_SECTIONS:
            table = conf.get(section, {})
            if not isinstance(table, dict):
                raise ValueError(f"[{section}] must be a table")
            for key, value in table.items():
                if key not in names:
                    raise ValueError(f"Unknown setting [{section}] {key}")
                values[key] = value
        settings = cls(**values)
        settings.validate()
        return settings

    def validate(self) -> None:
        for f in fields(self):
            value, default = getattr(self, f.name), f.default
            if isinstance(default, bool):
                if not isinstance(value, bool):
                    raise ValueError(f"{f.name} must be true or false")
            elif isinstance(default, (int, float)):
                if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                    raise ValueError(f"{f.name} must be a number")
                if value < 0 and f.name != "offset_cm":
                    raise ValueError(f"{f.name} must not be negative")
            elif isinstance(default, str) and not isinstance(value, str):
                raise ValueError(f"{f.name} must be text")
        if not 0 <= self.min_visibility <= 1:
            raise ValueError("min_visibility must be between 0 and 1")
        if not 0 <= self.hip_hysteresis <= self.min_visibility:
            raise ValueError("hip_hysteresis must be between 0 and min_visibility")
        if self.torso_per_neck <= 0:
            raise ValueError("torso_per_neck must be above 0")
        if self.calibration_max_s < self.calibration_s:
            raise ValueError("calibration_max_s must not be shorter than calibration_s")
        if self.lcd_page_s <= 0 or self.lcd_min_interval_s <= 0:
            raise ValueError("lcd_page_s and lcd_min_interval_s must be above 0")
        if self.too_close_cm < SENSOR_MIN_CM:
            raise ValueError("too_close_cm is below the HC-SR04's 2 cm minimum")
        buzz_command(self.posture_pattern)
        buzz_command(self.distance_pattern)


def buzz_command(pattern: str) -> dict:
    """A buzzer pattern from the config as /api/cmd fields: a firmware preset (beep = 1 x 150 ms,
    double = 2 x 100 ms, alert = 3 x 250 ms) or custom:<ms>:<count> within the firmware's limits."""
    if pattern in BUZZ_PRESETS:
        return {"cmd": "buzz", "pattern": pattern}
    parts = pattern.split(":")
    if len(parts) == 3 and parts[0] == "custom" and parts[1].isdigit() and parts[2].isdigit():
        ms, count = int(parts[1]), int(parts[2])
        if 20 <= ms <= 500 and 1 <= count <= 5:
            return {"cmd": "buzz", "pattern": "custom", "ms": ms, "count": count}
    raise ValueError(f"Buzzer pattern {pattern!r}: use beep, double, alert or custom:<20-500 ms>:<1-5>")


# ---------------------------------------------------------------------------------------------
# Geometry

@dataclass(frozen=True)
class Pt:
    """One landmark in pixels (x to the right, y downwards) with MediaPipe's visibility score (0-1)."""
    x: float
    y: float
    vis: float


def to_pixels(landmarks, width: int, height: int) -> list[Pt]:
    """MediaPipe's normalised landmarks (fractions of the image width and height) in pixels. Each axis is
    scaled by its own size, so angles stay right on a 4:3 frame (normalised x and y are not equal units)."""
    pts = []
    for lm in landmarks:
        vis = getattr(lm, "visibility", None)
        pts.append(Pt(float(lm.x) * width, float(lm.y) * height, float(vis) if vis is not None else 0.0))
    return pts


def inclination_deg(lower: Pt, upper: Pt, facing: int) -> float:
    """Angle of the line lower -> upper from the image vertical, in degrees: 0 = the upper point straight
    above the lower one, positive = ahead of it in the facing direction (leaning forward), negative = behind
    it (leaning back). facing is +1 when the person faces image right, -1 when they face image left."""
    dx = (upper.x - lower.x) * facing
    dy = lower.y - upper.y  # image y grows downwards
    return math.degrees(math.atan2(dx, dy))


@dataclass
class Measurement:
    """One frame's posture proxies. ok = usable for a judgement; otherwise reason says why not."""
    ok: bool
    reason: str
    side: str | None = None             # "left" or "right": the side whose ear, shoulder and hip are used
    mode: str | None = None             # "full" (ear, shoulder, hip) or "neck_only" (hip hidden: no trunk angle)
    facing: int | None = None           # +1 = facing image right, -1 = image left
    neck_deg: float | None = None       # ear-shoulder line vs vertical (2D proxy)
    trunk_deg: float | None = None      # shoulder-hip line vs vertical (2D proxy); None in neck-only mode
    min_vis: float | None = None        # lowest visibility of the landmarks used
    shoulder_spread: float | None = None
    torso_frac: float | None = None     # torso length / image height (estimated from the neck when the hip is hidden)
    points: dict = field(default_factory=dict)  # ear, shoulder, nose and (full mode) hip (Pt), for drawing


class PoseMeasurer:
    """Turns one frame's landmarks into neck and trunk inclination. The chosen side, the facing direction
    and whether the hip counts as visible carry over from frame to frame, so noise cannot flip them."""

    def __init__(self, s: Settings):
        self.s = s
        self.side: str | None = None
        self.facing: int | None = None
        self._hip_seen = False

    def _choose_side(self, pts: list[Pt]) -> str:
        score = {side: sum(pts[i].vis for i in idx) / 3 for side, idx in SIDES.items()}
        best = max(score, key=score.get)
        if self.side is None or score[best] > score[self.side] + self.s.side_switch_margin:
            self.side = best
        return self.side

    def _update_facing(self, nose: Pt, ear: Pt, torso: float) -> int | None:
        dx = nose.x - ear.x  # the nose is ahead of the ear in a side view
        if nose.vis >= self.s.min_visibility and abs(dx) >= self.s.min_facing_frac * torso:
            self.facing = 1 if dx > 0 else -1
        return self.facing

    def _hip_visible(self, hip: Pt, width: int, height: int) -> bool:
        """Visible enough and inside the frame; once seen it stays visible down to min_visibility - hip_hysteresis,
        so a hip at the edge of the threshold does not flip between full and neck-only mode every frame."""
        need = self.s.min_visibility - (self.s.hip_hysteresis if self._hip_seen else 0.0)
        self._hip_seen = hip.vis >= need and 0.0 <= hip.x <= width and 0.0 <= hip.y <= height
        return self._hip_seen

    def measure(self, pts: list[Pt] | None, width: int, height: int) -> Measurement:
        if not pts or len(pts) <= max(RIGHT_HIP, LEFT_HIP):
            return Measurement(False, "no_person")
        side = self._choose_side(pts)
        ear, shoulder, hip = (pts[i] for i in SIDES[side])
        nose = pts[NOSE]
        full = self._hip_visible(hip, width, height)
        if full:
            torso = math.hypot(shoulder.x - hip.x, shoulder.y - hip.y)
        else:  # hip hidden (desk, armrest, frame edge): estimate the torso length from the ear-shoulder length
            torso = math.hypot(ear.x - shoulder.x, ear.y - shoulder.y) * self.s.torso_per_neck
        used = (ear, shoulder, hip) if full else (ear, shoulder)
        m = Measurement(False, "ok", side=side, mode="full" if full else "neck_only",
                        min_vis=min(p.vis for p in used), torso_frac=torso / height if height else 0.0,
                        points={"ear": ear, "shoulder": shoulder, "nose": nose, **({"hip": hip} if full else {})})
        m.shoulder_spread = (abs(pts[LEFT_SHOULDER].x - pts[RIGHT_SHOULDER].x) / torso) if torso > 0 else math.inf
        m.facing = self._update_facing(nose, ear, torso)
        if m.facing is not None:  # angles for the page even when the frame is not usable
            m.neck_deg = inclination_deg(shoulder, ear, m.facing)
            if full:
                m.trunk_deg = inclination_deg(hip, shoulder, m.facing)
        if min(ear.vis, shoulder.vis) < self.s.min_visibility or not (full or self.s.neck_only_fallback):
            m.reason = "low_visibility"
        elif m.torso_frac < self.s.min_torso_frac:
            m.reason = "too_small"
        elif m.shoulder_spread > self.s.max_shoulder_spread:
            m.reason = "not_side_on"
        elif m.facing is None:
            m.reason = "no_facing"
        else:
            m.ok = True
        return m


class Smoother:
    """Exponential smoothing with a time constant, so the result does not depend on the frame rate."""

    def __init__(self, tau_s: float):
        self.tau = tau_s
        self.value: float | None = None
        self.t: float | None = None

    def reset(self) -> None:
        self.value = self.t = None

    def update(self, value: float, t: float) -> float:
        if self.value is None or self.tau <= 0:
            self.value = value
        else:
            alpha = 1.0 - math.exp(-max(0.0, t - self.t) / self.tau)
            self.value += alpha * (value - self.value)
        self.t = t
        return self.value


# ---------------------------------------------------------------------------------------------
# Calibration

@dataclass
class Calibration:
    """The person's own neutral angles; the limits become neutral + margin. trunk_deg is None when the hip
    was hidden during calibration: the uncalibrated trunk limit then applies."""
    neck_deg: float
    trunk_deg: float | None
    samples: int
    created: str  # local date and time

    def to_dict(self) -> dict:
        return {"neck_deg": round(self.neck_deg, 2),
                "trunk_deg": None if self.trunk_deg is None else round(self.trunk_deg, 2),
                "samples": self.samples, "created": self.created}

    @classmethod
    def from_dict(cls, d: dict) -> Calibration:
        trunk = d.get("trunk_deg")
        cal = cls(float(d["neck_deg"]), None if trunk is None else float(trunk), int(d["samples"]), str(d["created"]))
        if not math.isfinite(cal.neck_deg) or (cal.trunk_deg is not None and not math.isfinite(cal.trunk_deg)):
            raise ValueError("calibration angles must be numbers")
        return cal


class Calibrator:
    """Collects the per-frame angles for calibration_s while the person sits upright, side-on, in their own
    comfortable neutral posture; the medians become the neutral reference. With too few usable frames by
    then (slow video, or frames lost to low visibility) it keeps collecting up to calibration_max_s.
    Neck-only frames count for the neck; the trunk needs frames with the hip visible."""

    def __init__(self, s: Settings):
        self.s = s
        self.started: float | None = None
        self._neck: list[float] = []
        self._trunk: list[float] = []

    @property
    def running(self) -> bool:
        return self.started is not None

    def start(self, t: float) -> None:
        self.started = t
        self._neck.clear()
        self._trunk.clear()

    def cancel(self) -> None:
        self.started = None

    @property
    def frames(self) -> int:
        return len(self._neck)

    def remaining(self, t: float) -> float | None:
        """Seconds left: to calibration_s, then (while frames are still short) to calibration_max_s."""
        if self.started is None:
            return None
        end = self.s.calibration_s if t - self.started < self.s.calibration_s else self.s.calibration_max_s
        return max(0.0, self.started + end - t)

    def add(self, m: Measurement | None) -> None:
        if self.running and m is not None and m.ok:
            self._neck.append(m.neck_deg)
            if m.trunk_deg is not None:
                self._trunk.append(m.trunk_deg)

    def finish_if_due(self, t: float) -> tuple[Calibration | None, str] | None:
        """None while running or idle; at the end (calibration or None, message)."""
        if self.started is None:
            return None
        elapsed = t - self.started
        n, need = len(self._neck), self.s.calibration_min_samples
        if elapsed < self.s.calibration_s or (n < need and elapsed < self.s.calibration_max_s):
            return None
        self.started = None
        if n < need:
            return None, (f"Calibration failed: only {n} usable frames in {elapsed:.0f} s (needs {need}). Sit "
                          f"side-on to the camera with your ear and shoulder clearly in view, and retry.")
        trunk = statistics.median(self._trunk) if len(self._trunk) >= need else None
        cal = Calibration(statistics.median(self._neck), trunk, n, time.strftime("%Y-%m-%d %H:%M"))
        neck_lim = cal.neck_deg + self.s.neck_margin_deg
        if trunk is None:
            msg = (f"Calibrated the neck from {n} frames: neutral {cal.neck_deg:.1f} deg, limit now {neck_lim:.1f} deg. "
                   f"Trunk not calibrated (hip visible in only {len(self._trunk)} frames): its default limit of "
                   f"{self.s.trunk_limit_deg:g} deg applies.")
        else:
            msg = (f"Calibrated from {n} frames: neutral neck {cal.neck_deg:.1f} deg, trunk {trunk:.1f} deg; limits "
                   f"now {neck_lim:.1f} and {trunk + self.s.trunk_margin_deg:.1f} deg.")
        if cal.neck_deg > self.s.neck_limit_deg or (trunk is not None and trunk > self.s.trunk_limit_deg):
            msg += (" Note: this neutral posture is already past the uncalibrated limits; check that you sat "
                    "upright and that the camera is level, then calibrate again.")
        return cal, msg


# ---------------------------------------------------------------------------------------------
# Judgements

@dataclass
class PostureVerdict:
    state: str                    # unknown | ok | bad
    reason: str                   # unknown: why; ok: "ok"; bad: "neck" | "trunk" | "both"
    neck_deg: float | None        # smoothed angles (None while unknown)
    trunk_deg: float | None
    neck_limit: float
    trunk_limit: float
    calibrated: bool
    pending: str | None           # the state a running persistence timer leads to ("bad" or "ok")
    pending_s: float | None       # seconds until that change
    since: float                  # when the current state began
    mode: str | None = None       # "full" or "neck_only" (hip hidden: only the neck is judged); None while unknown


class PostureJudge:
    """Good/bad posture from the smoothed angles, with hysteresis on the limits and persistence in time.
    Unusable or missing frames for longer than unknown_grace_s give the unknown state and reset everything,
    so an alert can never come from stale or low-confidence data. In neck-only frames (hip hidden) the trunk
    is unknown: it is not judged and its smoothing starts again when the hip comes back."""

    def __init__(self, s: Settings, calibration: Calibration | None = None):
        self.s = s
        self.calibration = calibration
        self._neck = Smoother(s.tau_s)
        self._trunk = Smoother(s.tau_s)
        self.state, self.reason = UNKNOWN, "starting"
        self.since: float | None = None  # set by the first update
        self._invalid_since: float | None = None
        self._reset_tracking()

    def _reset_tracking(self) -> None:
        self._neck.reset()
        self._trunk.reset()
        self.neck_over = self.trunk_over = False
        self._bad_since: float | None = None
        self._good_since: float | None = None
        self._bad_reason = "both"
        self.mode: str | None = None

    def _set(self, state: str, reason: str, t: float) -> None:
        if state != self.state or self.since is None:
            self.since = t
        self.state, self.reason = state, reason

    def set_calibration(self, cal: Calibration | None, t: float) -> None:
        """New or cleared calibration: the limits change, so the judgement starts again."""
        self.calibration = cal
        self._reset_tracking()
        self._set(UNKNOWN, "checking", t)

    def limits(self) -> tuple[float, float]:
        cal = self.calibration
        neck = self.s.neck_limit_deg if cal is None else cal.neck_deg + self.s.neck_margin_deg
        trunk = (self.s.trunk_limit_deg if cal is None or cal.trunk_deg is None
                 else cal.trunk_deg + self.s.trunk_margin_deg)
        return neck, trunk

    def update(self, t: float, m: Measurement | None, reason: str | None = None) -> PostureVerdict:
        """m: this frame's measurement, or None (with reason) when there is no usable frame at all."""
        if m is None or not m.ok:
            why = reason or (m.reason if m is not None else "no_video")
            if self._invalid_since is None:
                self._invalid_since = t
            if self._neck.value is None or t - self._invalid_since >= self.s.unknown_grace_s:
                self._reset_tracking()
                self._set(UNKNOWN, why, t)
            return self.verdict(t)
        self._invalid_since = None
        self.mode = m.mode or "full"
        neck = self._neck.update(m.neck_deg, t)
        if m.trunk_deg is None:  # neck-only frame: the trunk is unknown, not judged
            self._trunk.reset()
            trunk = None
        else:
            trunk = self._trunk.update(m.trunk_deg, t)
        neck_lim, trunk_lim = self.limits()
        h = self.s.hysteresis_deg
        self.neck_over = neck > (neck_lim - h if self.neck_over else neck_lim)
        self.trunk_over = trunk is not None and trunk > (trunk_lim - h if self.trunk_over else trunk_lim)
        if self.neck_over or self.trunk_over:
            self._bad_reason = ("both" if self.neck_over and self.trunk_over
                                else "neck" if self.neck_over else "trunk")
            self._good_since = None
            if self._bad_since is None:
                self._bad_since = t
            if self.state == BAD or t - self._bad_since >= self.s.bad_after_s:
                self._set(BAD, self._bad_reason, t)
            elif self.state == UNKNOWN:
                self._set(UNKNOWN, "checking", t)
        else:
            self._bad_since = None
            if self._good_since is None:
                self._good_since = t
            if self.state == OK or t - self._good_since >= self.s.good_after_s:
                self._set(OK, "ok", t)
            elif self.state == UNKNOWN:
                self._set(UNKNOWN, "checking", t)
        return self.verdict(t)

    def verdict(self, t: float) -> PostureVerdict:
        neck_lim, trunk_lim = self.limits()
        pending = pending_s = None
        if self._neck.value is not None:
            if self._bad_since is not None and self.state != BAD:
                pending, pending_s = BAD, max(0.0, self._bad_since + self.s.bad_after_s - t)
            elif self._good_since is not None and self.state != OK:
                pending, pending_s = OK, max(0.0, self._good_since + self.s.good_after_s - t)
        return PostureVerdict(self.state, self.reason, self._neck.value, self._trunk.value, neck_lim, trunk_lim,
                              self.calibration is not None, pending, pending_s, t if self.since is None else self.since,
                              self.mode)


def sensor_reading(state: dict | None, poll_age_s: float | None, s: Settings) -> tuple[float | None, str]:
    """The HC-SR04 gap the board reported through the cable server's /api/state, or None and the reason.
    The board's median_cm is the median of its valid readings from the last second; timeouts and
    out-of-range echoes never become a distance (CLAUDE.md)."""
    if state is None or poll_age_s is None or poll_age_s > 2.0:
        return None, "no_data"
    server = state.get("server") or {}
    if server.get("state") not in ("ready", "linked", "negotiating"):
        return None, "no_data"
    mode = ((state.get("status") or {}).get("ultrasonic") or {}).get("mode")
    if mode in ("off", "trigger_only"):
        return None, "sensor_off"
    sensor, age = state.get("sensor"), state.get("sensor_age_s")
    if not isinstance(sensor, dict) or age is None or age + poll_age_s > s.sensor_stale_s:
        return None, "no_data"
    median = sensor.get("median_cm")
    if not sensor.get("fresh") or median is None:
        return None, "no_reading"
    try:
        cm = float(median)
    except (TypeError, ValueError):
        return None, "no_reading"
    if not SENSOR_MIN_CM <= cm <= SENSOR_MAX_CM:
        return None, "no_reading"
    return cm, "ok"


@dataclass
class DistanceVerdict:
    state: str                 # unknown | ok | close
    reason: str                # unknown: no_data | sensor_off | no_reading; ok: "ok"; close: "close"
    raw_cm: float | None       # the board's median sensor-to-reflector gap
    gap_cm: float | None       # raw_cm - offset_cm: what the limit is compared with
    limit_cm: float
    pending: str | None        # "close" or "ok" while a persistence timer runs
    pending_s: float | None
    since: float


class DistanceJudge:
    """Too close / ok from the HC-SR04 gap, with hysteresis and persistence. No reading = unknown."""

    def __init__(self, s: Settings):
        self.s = s
        self.state, self.reason = UNKNOWN, "starting"
        self.since: float | None = None  # set by the first update
        self._raw: float | None = None
        self._gap: float | None = None
        self._invalid_since: float | None = None
        self._reset_tracking()

    def _reset_tracking(self) -> None:
        self._raw = self._gap = None
        self.close_flag = False
        self._close_since: float | None = None
        self._clear_since: float | None = None

    def _set(self, state: str, reason: str, t: float) -> None:
        if state != self.state or self.since is None:
            self.since = t
        self.state, self.reason = state, reason

    def update(self, t: float, raw_cm: float | None, reason: str = "no_reading") -> DistanceVerdict:
        if raw_cm is None:
            if self._invalid_since is None:
                self._invalid_since = t
            if self._gap is None or t - self._invalid_since >= self.s.unknown_grace_s:
                self._reset_tracking()
                self._set(UNKNOWN, reason, t)
            return self.verdict(t)
        self._invalid_since = None
        self._raw, self._gap = raw_cm, raw_cm - self.s.offset_cm
        limit = self.s.too_close_cm
        self.close_flag = self._gap < (limit + self.s.hysteresis_cm if self.close_flag else limit)
        if self.close_flag:
            self._clear_since = None
            if self._close_since is None:
                self._close_since = t
            if self.state == CLOSE or t - self._close_since >= self.s.close_after_s:
                self._set(CLOSE, "close", t)
            elif self.state == UNKNOWN:
                self._set(OK, "ok", t)
        else:
            self._close_since = None
            if self._clear_since is None:
                self._clear_since = t
            if self.state != CLOSE or t - self._clear_since >= self.s.clear_after_s:
                self._set(OK, "ok", t)
        return self.verdict(t)

    def verdict(self, t: float) -> DistanceVerdict:
        pending = pending_s = None
        if self._close_since is not None and self.state != CLOSE:
            pending, pending_s = CLOSE, max(0.0, self._close_since + self.s.close_after_s - t)
        elif self._clear_since is not None and self.state == CLOSE:
            pending, pending_s = OK, max(0.0, self._clear_since + self.s.clear_after_s - t)
        return DistanceVerdict(self.state, self.reason, self._raw, self._gap, self.s.too_close_cm, pending,
                               pending_s, t if self.since is None else self.since)


# ---------------------------------------------------------------------------------------------
# Feedback: buzzer schedule and LCD text

class AlertScheduler:
    """Decides when a buzzer pattern starts: at the start of an alert, then every repeat_s while it
    lasts, never two patterns closer than min_gap_s (the board refuses a pattern while one runs)."""

    NAMES = ("posture", "distance")

    def __init__(self, s: Settings):
        self.s = s
        self.next_due: dict[str, float | None] = {name: None for name in self.NAMES}
        self.last_buzz = -math.inf

    def update(self, t: float, active: dict[str, bool], muted: bool) -> str | None:
        """active: alert name -> condition on. Returns the alert whose pattern should start now, or None."""
        for name in self.NAMES:
            if not active.get(name):
                self.next_due[name] = None
            elif self.next_due[name] is None:
                self.next_due[name] = t  # a new alert: due at once
        if muted or t - self.last_buzz < self.s.min_gap_s:
            return None
        due = [(when, name) for name, when in self.next_due.items() if when is not None and when <= t]
        if not due:
            return None
        _, name = min(due)
        self.next_due[name] = t + self.s.repeat_s if self.s.repeat_s > 0 else math.inf
        self.last_buzz = t
        return name


def fit_lcd(text: str) -> str:
    """Printable ASCII, at most 16 characters (the LCD1602 row)."""
    clean = "".join(c if " " <= c <= "~" else "?" for c in text).rstrip()
    return clean[:LCD_COLS]


def _deg(value: float | None) -> str:
    return "--" if value is None else str(int(round(max(-99.0, min(99.0, value)))))


def _cm(value: float | None) -> str:
    return "--" if value is None else str(int(round(max(0.0, min(999.0, value)))))


POSTURE_ROW = {  # line 1 while no alert is shown (unknown reasons and ok)
    "ok": "Posture good",
    "checking": "Checking posture",
    "starting": "Starting...",
    "no_server": "No cable server",
    "link_down": "Link not ready",
    "no_video": "No video",
    "no_person": "No person seen",
    "low_visibility": "Pose unclear",
    "no_facing": "Pose unclear",
    "too_small": "Too far from cam",
    "not_side_on": "Not a side view",
}
BAD_ROW = {"neck": "Head forward!", "trunk": "Leaning forward!", "both": "Sit up straight!"}
DIST_ROW = {"sensor_off": "Dist: sensor off", "no_reading": "Dist: no reading", "no_data": "Dist: no data",
            "starting": "Dist: no data"}


def lcd_rows(t: float, posture: PostureVerdict, distance: DistanceVerdict,
             calibrating_s: float | None, page_s: float) -> tuple[str, str]:
    """The two LCD rows (16 characters each). Alerts show advice plus the measurement behind it; two alerts
    take turns every page_s. Otherwise: line 1 = posture state ("Neck good" when the hip is hidden), line 2 =
    N<neck> T<trunk> <gap>cm (degrees and cm, "--" = unknown), or the distance alone when there are no angles."""
    row1, row2 = compose_rows(t, posture, distance, calibrating_s, page_s)
    return fit_lcd(row1), fit_lcd(row2)


def compose_rows(t: float, posture: PostureVerdict, distance: DistanceVerdict,
                 calibrating_s: float | None, page_s: float) -> tuple[str, str]:
    """lcd_rows() before fit_lcd(); the tests check that every row fits without being cut."""
    if calibrating_s is not None:
        return f"Calibrating {math.ceil(calibrating_s)}s", "Sit upright"
    pages = []
    if posture.state == BAD:
        reason = posture.reason if posture.reason in BAD_ROW else "both"
        if reason == "neck":
            row2 = f"Neck {_deg(posture.neck_deg)} > {_deg(posture.neck_limit)}"
        elif reason == "trunk":
            row2 = f"Trunk {_deg(posture.trunk_deg)} > {_deg(posture.trunk_limit)}"
        else:
            row2 = f"N{_deg(posture.neck_deg)} T{_deg(posture.trunk_deg)} {_cm(distance.gap_cm)}cm"
        pages.append((BAD_ROW[reason], row2))
    if distance.state == CLOSE:
        pages.append(("Too close!", f"Gap {_cm(distance.gap_cm)} < {_cm(distance.limit_cm)}cm"))
    if pages:
        return pages[int(t // page_s) % len(pages)]
    row1 = POSTURE_ROW.get("ok" if posture.state == OK else posture.reason, "Pose unclear")
    if posture.state == OK and posture.mode == "neck_only":
        row1 = "Neck good"  # hip hidden: only the neck was judged
    if posture.neck_deg is not None:  # T-- = trunk unknown (hip hidden)
        row2 = f"N{_deg(posture.neck_deg)} T{_deg(posture.trunk_deg)} {_cm(distance.gap_cm)}cm"
    elif distance.gap_cm is not None:
        row2 = f"Dist {_cm(distance.gap_cm)} cm"
    else:
        row2 = DIST_ROW.get(distance.reason, "Dist: no data")
    return row1, row2


class LcdSync:
    """When to send the LCD text: when it changes (at most every min_interval_s), and again when the
    board's STATUS shows other text (it rebooted, or the cable page wrote the LCD)."""

    def __init__(self, min_interval_s: float, resend_s: float = 2.0):
        self.min_interval_s = min_interval_s
        self.resend_s = resend_s
        self.sent: tuple[str, str] | None = None
        self.sent_at = -math.inf

    def due(self, t: float, wanted: tuple[str, str], board: tuple[str, str] | None) -> bool:
        if t - self.sent_at < self.min_interval_s:
            return False
        if wanted != self.sent:
            return True
        return board is not None and board != wanted and t - self.sent_at >= self.resend_s

    def mark_sent(self, t: float, rows: tuple[str, str]) -> None:
        self.sent, self.sent_at = rows, t

    def forget(self) -> None:
        self.sent, self.sent_at = None, -math.inf
