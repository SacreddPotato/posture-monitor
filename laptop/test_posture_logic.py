"""Unit tests for laptop/posture_logic.py (no MediaPipe, camera or board needed).

    py -m unittest laptop/test_posture_logic.py

The numbers below exercise the logic; they are not calibrated thresholds or measurements.
"""

import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from posture_logic import (BAD, CLOSE, LCD_COLS, NOSE, OK, SIDES, UNKNOWN, AlertScheduler,  # noqa: E402
                           Calibration, Calibrator, DistanceJudge, DistanceVerdict, LcdSync, Measurement,
                           PoseMeasurer, PostureJudge, PostureVerdict, Pt, Settings, Smoother, buzz_command,
                           compose_rows, fit_lcd, inclination_deg, lcd_rows, sensor_reading, to_pixels)

W, H = 640, 480


class LM:
    """Stand-in for MediaPipe's NormalizedLandmark."""

    def __init__(self, x, y, visibility):
        self.x, self.y, self.visibility = x, y, visibility


def side_view(ear=(330, 150), shoulder=(300, 220), hip=(290, 380), nose=(352, 150), near="left",
              vis=0.95, far_vis=0.3, spread=12.0):
    """33 landmarks in pixels for a seated person seen from the side: the near side's ear, shoulder and
    hip as given, the far side's a few pixels behind with low visibility, everything else invisible."""
    pts = [Pt(W / 2, H / 2, 0.0)] * 33
    far = "right" if near == "left" else "left"
    for i, p in zip(SIDES[near], (ear, shoulder, hip)):
        pts[i] = Pt(p[0], p[1], vis)
    for i, p in zip(SIDES[far], (ear, shoulder, hip)):
        pts[i] = Pt(p[0] + spread, p[1], far_vis)
    pts[NOSE] = Pt(nose[0], nose[1], vis)
    return pts


def good(neck=10.0, trunk=3.0):
    return Measurement(True, "ok", side="left", mode="full", facing=1, neck_deg=neck, trunk_deg=trunk)


def neck_only(neck=10.0):
    """A usable frame with the hip hidden: neck angle only."""
    return Measurement(True, "ok", side="left", mode="neck_only", facing=1, neck_deg=neck, trunk_deg=None)


def hip_hidden(vis=0.2, **kw):
    """side_view() with the near (left) hip's visibility lowered."""
    pts = side_view(**kw)
    i = SIDES["left"][2]
    pts[i] = Pt(pts[i].x, pts[i].y, vis)
    return pts


def feed(judge, t0, seconds, m, dt=0.1):
    """Feeds the same measurement at 10 Hz from t0 for `seconds`; returns (last verdict, next t)."""
    verdict = None
    steps = int(round(seconds / dt))
    for i in range(steps):
        verdict = judge.update(t0 + i * dt, m)
    return verdict, t0 + steps * dt


class Geometry(unittest.TestCase):
    def test_inclination(self):
        self.assertAlmostEqual(inclination_deg(Pt(100, 200, 1), Pt(100, 100, 1), 1), 0.0)
        self.assertAlmostEqual(inclination_deg(Pt(100, 200, 1), Pt(150, 150, 1), 1), 45.0)
        self.assertAlmostEqual(inclination_deg(Pt(100, 200, 1), Pt(150, 150, 1), -1), -45.0)  # behind
        self.assertAlmostEqual(inclination_deg(Pt(100, 200, 1), Pt(50, 150, 1), -1), 45.0)    # facing left

    def test_pixels_use_width_and_height(self):
        # 0.1 of the width (64 px) and 0.1333 of the height (64 px): 45 deg in the image; treating the
        # normalised numbers as equal units would give about 36.9 deg.
        lower, upper = to_pixels([LM(0.5, 0.5, 1.0), LM(0.6, 0.5 - 64 / 480, 0.9)], W, H)
        self.assertAlmostEqual(inclination_deg(lower, upper, 1), 45.0, places=6)
        self.assertEqual(upper.vis, 0.9)

    def test_missing_visibility_counts_as_zero(self):
        class Bare:
            x, y = 0.5, 0.5
        self.assertEqual(to_pixels([Bare()], W, H)[0].vis, 0.0)


class Measuring(unittest.TestCase):
    def setUp(self):
        self.s = Settings()
        self.meas = PoseMeasurer(self.s)

    def test_side_view_facing_right(self):
        m = self.meas.measure(side_view(), W, H)
        self.assertTrue(m.ok, m.reason)
        self.assertEqual((m.side, m.facing), ("left", 1))
        self.assertAlmostEqual(m.neck_deg, math.degrees(math.atan2(30, 70)), places=6)   # about 23.2
        self.assertAlmostEqual(m.trunk_deg, math.degrees(math.atan2(10, 160)), places=6)  # about 3.6

    def test_mirrored_person_gives_the_same_angles(self):
        m = self.meas.measure(side_view(ear=(310, 150), shoulder=(340, 220), hip=(350, 380), nose=(288, 150),
                                        near="right", spread=-12), W, H)
        self.assertTrue(m.ok, m.reason)
        self.assertEqual((m.side, m.facing), ("right", -1))
        self.assertAlmostEqual(m.neck_deg, math.degrees(math.atan2(30, 70)), places=6)
        self.assertAlmostEqual(m.trunk_deg, math.degrees(math.atan2(10, 160)), places=6)

    def test_leaning_back_is_negative(self):
        m = self.meas.measure(side_view(shoulder=(270, 220), ear=(280, 150), nose=(302, 150)), W, H)
        self.assertLess(m.trunk_deg, 0)

    def test_no_person(self):
        self.assertEqual(self.meas.measure(None, W, H).reason, "no_person")
        self.assertEqual(self.meas.measure([], W, H).reason, "no_person")

    def test_low_visibility(self):
        m = self.meas.measure(side_view(vis=0.4, far_vis=0.2), W, H)
        self.assertFalse(m.ok)
        self.assertEqual(m.reason, "low_visibility")

    def test_facing_the_camera_is_not_a_side_view(self):
        m = self.meas.measure(side_view(spread=120), W, H)  # shoulders 120 px apart, torso about 160 px
        self.assertEqual(m.reason, "not_side_on")

    def test_too_far_away(self):
        m = self.meas.measure(side_view(ear=(322, 200), shoulder=(320, 215), hip=(318, 250), nose=(330, 200)), W, H)
        self.assertEqual(m.reason, "too_small")

    def test_facing_unknown_until_the_nose_is_seen(self):
        pts = side_view()
        pts[NOSE] = Pt(330, 150, 0.1)  # nose not visible
        self.assertEqual(self.meas.measure(pts, W, H).reason, "no_facing")
        self.assertTrue(self.meas.measure(side_view(), W, H).ok)  # nose visible: facing learned
        self.assertTrue(self.meas.measure(pts, W, H).ok)          # and remembered

    def test_hip_hidden_gives_neck_only(self):
        m = self.meas.measure(hip_hidden(), W, H)
        self.assertTrue(m.ok, m.reason)
        self.assertEqual((m.mode, m.side, m.facing), ("neck_only", "left", 1))
        self.assertAlmostEqual(m.neck_deg, math.degrees(math.atan2(30, 70)), places=6)
        self.assertIsNone(m.trunk_deg)
        self.assertNotIn("hip", m.points)

    def test_hip_outside_the_frame_gives_neck_only(self):
        m = self.meas.measure(side_view(hip=(290, 520)), W, H)  # below the 480-pixel frame
        self.assertEqual((m.ok, m.mode), (True, "neck_only"))

    def test_neck_only_can_be_switched_off(self):
        m = PoseMeasurer(Settings(neck_only_fallback=False)).measure(hip_hidden(), W, H)
        self.assertEqual((m.ok, m.reason), (False, "low_visibility"))

    def test_hip_visibility_hysteresis(self):
        self.assertEqual(self.meas.measure(side_view(), W, H).mode, "full")
        self.assertEqual(self.meas.measure(hip_hidden(0.45), W, H).mode, "full")       # once seen: down to 0.4
        self.assertEqual(self.meas.measure(hip_hidden(0.35), W, H).mode, "neck_only")
        self.assertEqual(self.meas.measure(hip_hidden(0.45), W, H).mode, "neck_only")  # needs 0.5 again
        self.assertEqual(self.meas.measure(hip_hidden(0.55), W, H).mode, "full")

    def test_neck_only_checks_still_apply(self):
        self.assertEqual(self.meas.measure(hip_hidden(spread=120), W, H).reason, "not_side_on")
        self.assertEqual(self.meas.measure(hip_hidden(ear=(322, 200), shoulder=(320, 215), nose=(330, 200)), W, H).reason,
                         "too_small")
        pts = hip_hidden()
        e = SIDES["left"][0]
        pts[e] = Pt(pts[e].x, pts[e].y, 0.3)  # ear unclear too: nothing to judge
        self.assertEqual(self.meas.measure(pts, W, H).reason, "low_visibility")

    def test_side_does_not_flip_on_a_small_lead(self):
        self.meas.measure(side_view(vis=0.9, far_vis=0.3), W, H)
        pts = side_view(vis=0.9, far_vis=0.3)
        for i in SIDES["right"]:
            pts[i] = Pt(pts[i].x, pts[i].y, 0.95)  # the other side now slightly ahead (by 0.05)
        self.assertEqual(self.meas.measure(pts, W, H).side, "left")
        for i in SIDES["right"]:
            pts[i] = Pt(pts[i].x, pts[i].y, 1.0)
        for i in SIDES["left"]:
            pts[i] = Pt(pts[i].x, pts[i].y, 0.6)  # well ahead: switch
        self.assertEqual(self.meas.measure(pts, W, H).side, "right")


class Smoothing(unittest.TestCase):
    def test_time_constant(self):
        sm = Smoother(1.0)
        self.assertEqual(sm.update(0.0, 0.0), 0.0)
        self.assertAlmostEqual(sm.update(10.0, 1.0), 10 * (1 - math.exp(-1)), places=6)

    def test_rate_independent(self):
        a, b = Smoother(0.5), Smoother(0.5)
        a.update(0.0, 0.0)
        b.update(0.0, 0.0)
        for i in range(1, 11):
            a.update(10.0, i * 0.1)
        for i in range(1, 3):
            b.update(10.0, i * 0.5)
        self.assertAlmostEqual(a.value, b.value, places=6)

    def test_zero_tau_passes_through(self):
        sm = Smoother(0)
        sm.update(5.0, 0.0)
        self.assertEqual(sm.update(7.0, 0.1), 7.0)


class Posture(unittest.TestCase):
    def setUp(self):
        self.s = Settings(tau_s=0, unknown_grace_s=1.0, bad_after_s=5.0, good_after_s=2.0)
        self.judge = PostureJudge(self.s)

    def test_good_posture_after_settling(self):
        v, t = feed(self.judge, 0.0, 1.0, good())
        self.assertEqual((v.state, v.reason), (UNKNOWN, "checking"))
        self.assertEqual(v.pending, OK)
        v, t = feed(self.judge, t, 1.5, good())
        self.assertEqual(v.state, OK)

    def test_bad_posture_needs_persistence(self):
        v, t = feed(self.judge, 0.0, 3.0, good())
        self.assertEqual(v.state, OK)
        v, t = feed(self.judge, t, 4.0, good(neck=40))
        self.assertEqual(v.state, OK)  # 4 s of bad: not yet
        self.assertEqual(v.pending, BAD)
        self.assertAlmostEqual(v.pending_s, 1.1, places=6)
        v, t = feed(self.judge, t, 1.5, good(neck=40))
        self.assertEqual((v.state, v.reason), (BAD, "neck"))

    def test_short_bad_spells_never_alert(self):
        t = 0.0
        for _ in range(5):
            _, t = feed(self.judge, t, 3.0, good(neck=40))
            v, t = feed(self.judge, t, 0.5, good())
            self.assertNotEqual(v.state, BAD)

    def test_hysteresis_and_recovery(self):
        _, t = feed(self.judge, 0.0, 3.0, good())
        v, t = feed(self.judge, t, 6.0, good(trunk=20))
        self.assertEqual((v.state, v.reason), (BAD, "trunk"))
        v, t = feed(self.judge, t, 10.0, good(trunk=13.5))  # under the 15 deg limit, above 15 - 3
        self.assertEqual(v.state, BAD)
        v, t = feed(self.judge, t, 1.5, good(trunk=11.0))
        self.assertEqual(v.state, BAD)  # good for 1.5 s only
        v, t = feed(self.judge, t, 1.0, good(trunk=11.0))
        self.assertEqual(v.state, OK)

    def test_both_limits(self):
        _, t = feed(self.judge, 0.0, 3.0, good())
        v, _ = feed(self.judge, t, 6.0, good(neck=40, trunk=30))
        self.assertEqual((v.state, v.reason), (BAD, "both"))

    def test_short_gap_keeps_the_state(self):
        _, t = feed(self.judge, 0.0, 3.0, good())
        v, t = feed(self.judge, t, 0.5, Measurement(False, "low_visibility"))
        self.assertEqual(v.state, OK)

    def test_long_gap_gives_unknown_and_resets_the_timers(self):
        _, t = feed(self.judge, 0.0, 3.0, good())
        _, t = feed(self.judge, t, 4.0, good(neck=40))  # 4 s of bad posture
        v, t = feed(self.judge, t, 1.5, Measurement(False, "no_person"))
        self.assertEqual((v.state, v.reason), (UNKNOWN, "no_person"))
        self.assertIsNone(v.neck_deg)
        v, t = feed(self.judge, t, 2.0, good(neck=40))  # bad again, but the old 4 s do not count
        self.assertEqual((v.state, v.reason), (UNKNOWN, "checking"))
        self.assertEqual(v.pending, BAD)

    def test_missing_frames(self):
        v = self.judge.update(0.0, None, "no_video")
        self.assertEqual((v.state, v.reason), (UNKNOWN, "no_video"))

    def test_calibrated_limits(self):
        cal = Calibration(neck_deg=20.0, trunk_deg=-5.0, samples=50, created="x")
        self.judge.set_calibration(cal, 0.0)
        self.assertEqual(self.judge.limits(), (32.0, 5.0))
        _, t = feed(self.judge, 0.0, 3.0, good(neck=30, trunk=0))
        v, _ = feed(self.judge, t, 6.0, good(neck=30, trunk=0))
        self.assertEqual(v.state, OK)  # 30 deg is under this person's 32 deg limit
        self.assertTrue(v.calibrated)

    def test_neck_only_judgement(self):
        v, t = feed(self.judge, 0.0, 3.0, neck_only())
        self.assertEqual((v.state, v.mode, v.trunk_deg), (OK, "neck_only", None))
        v, _ = feed(self.judge, t, 6.0, neck_only(neck=40))
        self.assertEqual((v.state, v.reason), (BAD, "neck"))

    def test_hip_hidden_ends_a_trunk_alert(self):
        _, t = feed(self.judge, 0.0, 3.0, good())
        v, t = feed(self.judge, t, 6.0, good(trunk=25))
        self.assertEqual((v.state, v.reason), (BAD, "trunk"))
        v, t = feed(self.judge, t, 1.0, neck_only())
        self.assertEqual(v.state, BAD)  # clearing still takes good_after_s
        self.assertIsNone(v.trunk_deg)
        v, t = feed(self.judge, t, 1.5, neck_only())
        self.assertEqual((v.state, v.mode), (OK, "neck_only"))
        v, _ = feed(self.judge, t, 0.5, good())
        self.assertEqual((v.state, v.mode), (OK, "full"))

    def test_trunk_smoothing_restarts_when_the_hip_returns(self):
        judge = PostureJudge(Settings(tau_s=5.0))
        feed(judge, 0.0, 2.0, good(trunk=30))
        judge.update(2.0, neck_only())
        self.assertEqual(judge.update(2.1, good(trunk=0.0)).trunk_deg, 0.0)  # not blended with the old 30 deg

    def test_neck_only_calibration_keeps_the_default_trunk_limit(self):
        self.judge.set_calibration(Calibration(20.0, None, 30, "x"), 0.0)
        self.assertEqual(self.judge.limits(), (32.0, 15.0))

    def test_new_calibration_restarts_the_judgement(self):
        _, t = feed(self.judge, 0.0, 9.0, good(neck=40))
        self.assertEqual(self.judge.state, BAD)
        self.judge.set_calibration(Calibration(35.0, 0.0, 50, "x"), t)
        self.assertEqual((self.judge.state, self.judge.reason), (UNKNOWN, "checking"))


class Calibrating(unittest.TestCase):
    def test_median_of_usable_frames(self):
        s = Settings(calibration_s=5.0, calibration_min_samples=10)
        cal = Calibrator(s)
        cal.start(0.0)
        for i in range(50):
            cal.add(good(neck=12 + (i % 3), trunk=2.0))
            cal.add(Measurement(False, "low_visibility"))  # never counted
        self.assertIsNone(cal.finish_if_due(4.9))
        result, msg = cal.finish_if_due(5.0)
        self.assertEqual((result.neck_deg, result.trunk_deg, result.samples), (13.0, 2.0, 50))
        self.assertFalse(cal.running)
        self.assertNotIn("Note", msg)

    def test_too_few_frames_fail(self):
        cal = Calibrator(Settings(calibration_min_samples=10))
        cal.start(0.0)
        for _ in range(5):
            cal.add(good())
        result, msg = cal.finish_if_due(10.0)
        self.assertIsNone(result)
        self.assertIn("failed", msg)

    def test_warns_when_neutral_is_past_the_default_limits(self):
        cal = Calibrator(Settings(calibration_min_samples=1))
        cal.start(0.0)
        cal.add(good(neck=35))
        result, msg = cal.finish_if_due(10.0)
        self.assertEqual(result.neck_deg, 35)
        self.assertIn("Note", msg)

    def test_neck_only_frames_calibrate_the_neck(self):
        cal = Calibrator(Settings(calibration_min_samples=10))
        cal.start(0.0)
        for _ in range(30):
            cal.add(neck_only(neck=14))
        for _ in range(5):
            cal.add(good(neck=14, trunk=3))  # hip seen in 5 frames only: too few for the trunk
        result, msg = cal.finish_if_due(5.0)
        self.assertEqual((result.neck_deg, result.trunk_deg, result.samples), (14, None, 35))
        self.assertIn("Trunk not calibrated", msg)

    def test_slow_video_extends_calibration(self):
        cal = Calibrator(Settings(calibration_s=5.0, calibration_max_s=10.0, calibration_min_samples=15))
        cal.start(0.0)
        for _ in range(10):
            cal.add(good())
        self.assertIsNone(cal.finish_if_due(5.0))  # 10 of 15 frames: keeps collecting
        self.assertTrue(cal.running)
        self.assertAlmostEqual(cal.remaining(6.0), 4.0)
        for _ in range(5):
            cal.add(good())
        result, _ = cal.finish_if_due(7.0)
        self.assertEqual(result.samples, 15)

    def test_slow_video_still_fails_at_the_maximum(self):
        cal = Calibrator(Settings(calibration_s=5.0, calibration_max_s=10.0, calibration_min_samples=15))
        cal.start(0.0)
        for _ in range(10):
            cal.add(good())
        self.assertIsNone(cal.finish_if_due(9.9))
        result, msg = cal.finish_if_due(10.0)
        self.assertIsNone(result)
        self.assertIn("failed", msg)

    def test_round_trip(self):
        cal = Calibration(12.345, -3.21, 40, "2026-12-01 10:00")
        self.assertEqual(Calibration.from_dict(cal.to_dict()).trunk_deg, -3.21)
        self.assertIsNone(Calibration.from_dict(Calibration(10.0, None, 20, "x").to_dict()).trunk_deg)
        with self.assertRaises((ValueError, KeyError)):
            Calibration.from_dict({"neck_deg": "nan", "trunk_deg": 1, "samples": 1, "created": ""})


def api_state(median=55.0, fresh=True, age=0.1, link="ready", mode="measure"):
    return {"server": {"state": link}, "status": {"ultrasonic": {"mode": mode}},
            "sensor": {"median_cm": median, "fresh": fresh}, "sensor_age_s": age}


class Sensor(unittest.TestCase):
    def setUp(self):
        self.s = Settings(sensor_stale_s=1.0)

    def test_reading(self):
        self.assertEqual(sensor_reading(api_state(), 0.1, self.s), (55.0, "ok"))

    def test_unavailable_cases(self):
        cases = {
            "no server": (None, None, "no_data"),
            "old poll": (api_state(), 3.0, "no_data"),
            "link down": (api_state(link="waiting"), 0.1, "no_data"),
            "sensor off": (api_state(mode="off"), 0.1, "sensor_off"),
            "trigger only": (api_state(mode="trigger_only"), 0.1, "sensor_off"),
            "stale": (api_state(age=0.95), 0.1, "no_data"),
            "no echo": (api_state(median=None, fresh=False), 0.1, "no_reading"),
            "out of range": (api_state(median=500.0), 0.1, "no_reading"),
        }
        for name, (state, age, reason) in cases.items():
            with self.subTest(name):
                self.assertEqual(sensor_reading(state, age, self.s), (None, reason))


class Distance(unittest.TestCase):
    def setUp(self):
        self.s = Settings(too_close_cm=40, hysteresis_cm=3, close_after_s=3, clear_after_s=2, unknown_grace_s=1)
        self.judge = DistanceJudge(self.s)

    def run_for(self, t0, seconds, cm, reason="no_reading"):
        v = None
        for i in range(int(round(seconds / 0.1))):
            v = self.judge.update(t0 + i * 0.1, cm, reason)
        return v, t0 + int(round(seconds / 0.1)) * 0.1

    def test_ok_at_once(self):
        v, _ = self.run_for(0.0, 0.1, 60.0)
        self.assertEqual((v.state, v.gap_cm), (OK, 60.0))

    def test_too_close_needs_persistence_and_hysteresis(self):
        _, t = self.run_for(0.0, 1.0, 60.0)
        v, t = self.run_for(t, 2.5, 35.0)
        self.assertEqual(v.state, OK)
        self.assertEqual(v.pending, CLOSE)
        v, t = self.run_for(t, 1.0, 35.0)
        self.assertEqual(v.state, CLOSE)
        v, t = self.run_for(t, 5.0, 42.0)  # above 40, below 40 + 3: still close
        self.assertEqual(v.state, CLOSE)
        v, t = self.run_for(t, 1.5, 50.0)
        self.assertEqual(v.state, CLOSE)
        v, t = self.run_for(t, 1.0, 50.0)
        self.assertEqual(v.state, OK)

    def test_offset(self):
        judge = DistanceJudge(Settings(too_close_cm=40, offset_cm=10, close_after_s=0))
        v = judge.update(0.0, 45.0)
        self.assertEqual((v.raw_cm, v.gap_cm, v.state), (45.0, 35.0, CLOSE))

    def test_missing_readings(self):
        _, t = self.run_for(0.0, 4.0, 30.0)
        self.assertEqual(self.judge.state, CLOSE)
        v, t = self.run_for(t, 0.5, None)
        self.assertEqual(v.state, CLOSE)  # short gap: held
        v, t = self.run_for(t, 1.0, None, "sensor_off")
        self.assertEqual((v.state, v.reason, v.gap_cm), (UNKNOWN, "sensor_off", None))


class Alerts(unittest.TestCase):
    def setUp(self):
        self.a = AlertScheduler(Settings(repeat_s=30, min_gap_s=3))

    def test_start_then_repeat(self):
        self.assertEqual(self.a.update(0.0, {"posture": True}, False), "posture")
        self.assertIsNone(self.a.update(10.0, {"posture": True}, False))
        self.assertEqual(self.a.update(30.0, {"posture": True}, False), "posture")

    def test_min_gap_between_alerts(self):
        self.assertEqual(self.a.update(0.0, {"posture": True}, False), "posture")
        self.assertIsNone(self.a.update(1.0, {"posture": True, "distance": True}, False))
        self.assertEqual(self.a.update(3.0, {"posture": True, "distance": True}, False), "distance")

    def test_end_and_restart(self):
        self.a.update(0.0, {"posture": True}, False)
        self.a.update(5.0, {"posture": False}, False)
        self.assertEqual(self.a.update(8.0, {"posture": True}, False), "posture")

    def test_muted(self):
        self.assertIsNone(self.a.update(0.0, {"posture": True}, True))
        self.assertEqual(self.a.update(1.0, {"posture": True}, False), "posture")

    def test_once_per_alert(self):
        a = AlertScheduler(Settings(repeat_s=0, min_gap_s=3))
        self.assertEqual(a.update(0.0, {"distance": True}, False), "distance")
        self.assertIsNone(a.update(500.0, {"distance": True}, False))


def pv(state=OK, reason="ok", neck=12.0, trunk=4.0, neck_limit=25.0, trunk_limit=15.0):
    return PostureVerdict(state, reason, neck, trunk, neck_limit, trunk_limit, False, None, None, 0.0)


def dv(state=OK, reason="ok", gap=52.0, limit=40.0):
    return DistanceVerdict(state, reason, gap, gap, limit, None, None, 0.0)


class Lcd(unittest.TestCase):
    def test_examples(self):
        self.assertEqual(lcd_rows(0, pv(), dv(), None, 3), ("Posture good", "N12 T4 52cm"))
        self.assertEqual(lcd_rows(0, pv(BAD, "neck", neck=32.4), dv(), None, 3), ("Head forward!", "Neck 32 > 25"))
        self.assertEqual(lcd_rows(0, pv(BAD, "trunk", trunk=21), dv(), None, 3), ("Leaning forward!", "Trunk 21 > 15"))
        self.assertEqual(lcd_rows(0, pv(), dv(CLOSE, "close", gap=34.6), None, 3), ("Too close!", "Gap 35 < 40cm"))
        self.assertEqual(lcd_rows(0, pv(UNKNOWN, "no_person", None, None), dv(), None, 3), ("No person seen", "Dist 52 cm"))
        self.assertEqual(lcd_rows(0, pv(UNKNOWN, "no_video", None, None), dv(UNKNOWN, "no_reading", None), None, 3),
                         ("No video", "Dist: no reading"))
        self.assertEqual(lcd_rows(0, pv(), dv(), 4.2, 3), ("Calibrating 5s", "Sit upright"))

    def test_neck_only_rows(self):
        p = PostureVerdict(OK, "ok", 12.0, None, 25.0, 15.0, False, None, None, 0.0, "neck_only")
        self.assertEqual(lcd_rows(0, p, dv(), None, 3), ("Neck good", "N12 T-- 52cm"))
        p = PostureVerdict(BAD, "neck", 31.0, None, 25.0, 15.0, False, None, None, 0.0, "neck_only")
        self.assertEqual(lcd_rows(0, p, dv(), None, 3), ("Head forward!", "Neck 31 > 25"))

    def test_two_alerts_take_turns(self):
        both = (pv(BAD, "neck", neck=40), dv(CLOSE, "close", gap=30))
        self.assertEqual(lcd_rows(0.5, *both, None, 3)[0], "Head forward!")
        self.assertEqual(lcd_rows(3.5, *both, None, 3)[0], "Too close!")
        self.assertEqual(lcd_rows(6.5, *both, None, 3)[0], "Head forward!")

    def test_every_row_fits_without_cutting(self):
        reasons = ["ok", "checking", "starting", "no_server", "link_down", "no_video", "no_person",
                   "low_visibility", "no_facing", "too_small", "not_side_on", "something_new"]
        angles = [None, -180.0, -99.4, 0.0, 9.6, 180.0]
        gaps = [None, 0.0, 39.9, 400.0, 5000.0]
        verdicts = [pv(UNKNOWN, r, None, None) for r in reasons]
        verdicts += [pv(state, r, a, b, lim, lim) for state, r in ((OK, "ok"), (UNKNOWN, "checking"),
                                                                   (BAD, "neck"), (BAD, "trunk"), (BAD, "both"))
                     for a in angles for b in angles for lim in (0.0, 99.0, 150.0)]
        dists = [dv(state, r, g, lim) for state, r in ((OK, "ok"), (CLOSE, "close"), (UNKNOWN, "sensor_off"),
                                                      (UNKNOWN, "no_reading"), (UNKNOWN, "no_data"))
                 for g in gaps for lim in (2.0, 400.0)]
        rows = [compose_rows(t, p, d, None, 3.0) for p in verdicts for d in dists for t in (0.0, 3.5)]
        rows += [compose_rows(0.0, verdicts[0], dists[0], cal, 3.0) for cal in (0.2, 9.0, 120.0)]
        for pair in rows:
            for row in pair:
                self.assertLessEqual(len(row), LCD_COLS, row)
                self.assertEqual(row, fit_lcd(row))

    def test_fit_lcd(self):
        self.assertEqual(fit_lcd("café °C"), "caf? ?C")
        self.assertEqual(len(fit_lcd("x" * 40)), 16)


class LcdSending(unittest.TestCase):
    def test_policy(self):
        sync = LcdSync(min_interval_s=1.0, resend_s=2.0)
        rows = ("Posture good", "N12 T4 52cm")
        self.assertTrue(sync.due(0.0, rows, None))
        sync.mark_sent(0.0, rows)
        self.assertFalse(sync.due(0.5, ("Head forward!", "Neck 32 > 25"), None))  # too soon
        self.assertTrue(sync.due(1.0, ("Head forward!", "Neck 32 > 25"), None))
        self.assertFalse(sync.due(5.0, rows, rows))                       # board shows it already
        self.assertFalse(sync.due(1.5, rows, ("PC link", "x")))           # mismatch, but wait 2 s
        self.assertTrue(sync.due(2.5, rows, ("PC link 1500000", "Wi-Fi up")))  # board rebooted: resend


class Config(unittest.TestCase):
    def test_sections(self):
        s = Settings.from_config({"distance": {"too_close_cm": 35}, "alerts": {"buzzer": False},
                                  "cable_server": {"url": "ignored here"}})
        self.assertEqual((s.too_close_cm, s.buzzer), (35, False))

    def test_typos_and_bad_values_are_errors(self):
        for conf in ({"distance": {"too_close": 35}}, {"posture": {"bad_after_s": -1}},
                     {"alerts": {"buzzer": "yes"}}, {"alerts": {"posture_pattern": "siren"}},
                     {"quality": {"min_visibility": 1.5}}, {"distance": {"too_close_cm": 1}},
                     {"posture": {"calibration_max_s": 3}}, {"quality": {"torso_per_neck": 0}},
                     {"quality": {"hip_hysteresis": 0.9}}, {"quality": {"neck_only_fallback": 1}}):
            with self.subTest(conf=conf), self.assertRaises(ValueError):
                Settings.from_config(conf)
        Settings.from_config({"distance": {"offset_cm": -5}})  # negative offset is allowed

    def test_buzz_patterns(self):
        self.assertEqual(buzz_command("double"), {"cmd": "buzz", "pattern": "double"})
        self.assertEqual(buzz_command("custom:60:3"), {"cmd": "buzz", "pattern": "custom", "ms": 60, "count": 3})
        for bad in ("custom:10:3", "custom:60:9", "custom:60", "loud"):
            with self.assertRaises(ValueError):
                buzz_command(bad)

    def test_default_config_file_loads(self):
        import tomllib
        path = Path(__file__).resolve().parent / "posture_config.toml"
        if path.exists():
            with path.open("rb") as f:
                Settings.from_config(tomllib.load(f))


if __name__ == "__main__":
    unittest.main()
