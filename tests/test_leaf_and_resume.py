"""Leaf check, same-photo lookup, and driving on without RESUME."""

import os
import shutil
import sys
import tempfile
import unittest

import numpy as np
from PIL import Image

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

import db  # noqa: E402
import leaf_check  # noqa: E402
import robot  # noqa: E402
from inspection import InspectionResult  # noqa: E402
from line_follower import LineFollower  # noqa: E402
from robot_hw import MockHardware  # noqa: E402

CENTRE = (False, False, True, False, False)
NONE = (False,) * 5


def textured(rgb, seed=0, size=(120, 90)):
    """A photo-like image: base colour plus noise (enough detail to pass the quality check)."""
    rng = np.random.default_rng(seed)
    base = np.array(rgb, dtype=np.int16)
    light = rng.integers(-40, 40, size=(size[1], size[0], 1))       # shading: same on all channels
    tint = rng.integers(-6, 6, size=(size[1], size[0], 3))          # a little colour noise
    pixels = base + light + tint
    return Image.fromarray(np.clip(pixels, 0, 255).astype(np.uint8))


LEAF = (60, 140, 50)          # green leaf
YELLOW_LEAF = (170, 160, 40)  # yellowing / diseased leaf
WOOD = (90, 60, 40)           # wooden post
WALL = (150, 150, 145)        # grey wall
SKIN = (200, 150, 120)        # a hand


class LeafCheckTest(unittest.TestCase):
    def test_leaves_pass(self):
        for colour in (LEAF, YELLOW_LEAF):
            self.assertIsNone(leaf_check.leaf_problem(textured(colour)), colour)

    def test_non_plants_are_rejected(self):
        for colour in (WOOD, WALL, SKIN):
            problem = leaf_check.leaf_problem(textured(colour))
            self.assertIsNotNone(problem, colour)
            self.assertIn("Not a plant", problem)

    def test_same_photo_has_close_hash_and_different_photo_far(self):
        photo = textured(LEAF, seed=1, size=(320, 240))
        brighter = Image.eval(photo, lambda v: min(255, v + 12))
        other = textured(LEAF, seed=2, size=(320, 240)).rotate(90)
        same_bits = leaf_check.hash_distance(leaf_check.image_hash(photo), leaf_check.image_hash(brighter))
        other_bits = leaf_check.hash_distance(leaf_check.image_hash(photo), leaf_check.image_hash(other))
        self.assertLessEqual(same_bits, leaf_check.SAME_PHOTO_MAX_BITS)
        self.assertGreater(other_bits, leaf_check.SAME_PHOTO_MAX_BITS)


class InspectorTest(unittest.TestCase):
    """make_inspector with a fake model: leaf check, then same-photo lookup, then the model."""

    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.dir)
        self.inspect = robot.make_inspector("fake", self.dir, log=lambda *_: None)
        self.db_path = os.path.join(self.dir, "payirbot.db")

    def rows(self):
        return db.get_summary_stats(self.db_path)[0]

    def test_dark_non_plant_is_reported_as_not_a_plant(self):
        dark_post = textured((25, 18, 12))
        result = self.inspect(dark_post)
        self.assertFalse(result.accepted)
        self.assertTrue(result.rejected_reason.startswith("Not a plant"))
        self.assertIn("too dark", result.rejected_reason)

    def test_not_a_leaf_is_not_saved(self):
        result = self.inspect(textured(WOOD))
        self.assertFalse(result.accepted)
        self.assertIn("Not a plant", result.rejected_reason)
        self.assertEqual(self.rows(), 0)

    def test_same_photo_gives_the_past_result_without_a_new_record(self):
        photo = textured(LEAF, seed=3, size=(320, 240))
        first = self.inspect(photo)
        self.assertTrue(first.accepted)
        self.assertIsNone(first.repeat_of)
        again = self.inspect(photo.copy())
        self.assertTrue(again.accepted)
        self.assertEqual(again.repeat_of, first.plant_number)
        self.assertEqual(again.plant_number, first.plant_number)
        self.assertEqual(self.rows(), 1)

    def test_a_different_photo_is_a_new_plant(self):
        first = self.inspect(textured(LEAF, seed=4, size=(320, 240)))
        second = self.inspect(textured(LEAF, seed=5, size=(320, 240)).rotate(90))
        self.assertIsNone(second.repeat_of)
        self.assertNotEqual(first.plant_number, second.plant_number)
        self.assertEqual(self.rows(), 2)

    def test_older_records_without_fingerprint_still_match(self):
        photo = textured(LEAF, seed=6, size=(320, 240))
        path = os.path.join(self.dir, "old.jpg")
        photo.save(path, quality=95)
        db.save_inspection(7, "Tomato - healthy", 0.9, path, db_path=self.db_path)   # no image_hash
        result = self.inspect(Image.open(path))
        self.assertEqual(result.repeat_of, 7)


class NotAPlantWordingTest(unittest.TestCase):
    def test_dashboard_says_camera_problem(self):
        import robot_status_view as view
        level, text = view.result_summary({"side": "left", "accepted": False, "attempt": 3,
                                           "rejected_reason": "Camera problem: could not open camera 0"})
        self.assertEqual(level, "warning")
        self.assertIn("could not open camera 0", text)
        self.assertNotIn("CAMERA_PROBLEM", view.POP_UP_EVENTS)   # logged only, no pop-up

    def test_dashboard_says_not_a_plant(self):
        import robot_status_view as view
        level, text = view.result_summary({"side": "right", "accepted": False, "attempt": 3,
                                           "rejected_reason": "Not a plant: only 3% leaf colour in the photo"})
        self.assertEqual(level, "warning")
        self.assertTrue(text.startswith("🚫 Not a plant (right side)"))


class FollowerResumeTest(unittest.TestCase):
    def test_resume_keeps_the_line_side_and_searches(self):
        f = LineFollower()
        f.update((False, True, False, False, False), 0.0)     # line seen on the left
        f.resume(5.0)                                          # long pause (a scan)
        self.assertEqual(f.update(NONE, 5.01).mode, "search")

    def test_reset_forgets_it(self):
        f = LineFollower()
        f.update((False, True, False, False, False), 0.0)
        f.reset()
        self.assertEqual(f.update(NONE, 5.01).mode, "lost")


class AutoContinueTest(unittest.TestCase):
    def make(self, **config):
        config.setdefault("auto_resume_steps", 5)     # the optional "carry on" mode
        self.hw = MockHardware(images=[])
        self.hw.ir = CENTRE
        self.hw.distances = {"left": 50.0, "right": 50.0}
        cfg = robot.RobotConfig(servo_settle_s=0.5, ultrasonic_interval_s=0.02, **config)
        healthy = lambda image: InspectionResult("Tomato___healthy", 0.95, True, "Tomato - healthy", True, 1)
        self.r = robot.Robot(self.hw, healthy, cfg, clock=lambda: self.t, background_jobs=False)
        self.t = 0.0

    def run_for(self, seconds, client="c"):
        end = self.t + seconds
        while self.t < end - 1e-9:
            self.t = round(self.t + 0.01, 6)
            if client is not None:
                self.r.note_activity(client, now=self.t)
            self.r.step(now=self.t)

    def lose_line(self):
        self.r.start("c", now=0.0)
        self.run_for(0.2)
        self.hw.ir = NONE
        self.run_for(1.0)
        self.assertEqual(self.r.state, "LINE_LOST")
        self.assertFalse(self.hw.moving)

    def test_carries_on_when_the_line_is_back(self):
        self.make()
        self.lose_line()
        self.hw.ir = CENTRE
        self.run_for(0.2)
        self.assertEqual(self.r.state, "LINE_FOLLOWING")
        self.assertTrue(self.hw.moving)

    def test_a_flicker_does_not_restart_it(self):
        self.make()
        self.lose_line()
        for _ in range(5):
            self.hw.ir = CENTRE
            self.run_for(0.02)
            self.hw.ir = NONE
            self.run_for(0.02)
        self.assertEqual(self.r.state, "LINE_LOST")
        self.assertFalse(self.hw.moving)

    def test_not_after_the_dashboard_disconnected(self):
        self.make()
        self.lose_line()
        self.r.client_disconnected("c")
        self.hw.ir = CENTRE
        self.run_for(1.0, client="d")           # another dashboard is only watching
        self.assertEqual(self.r.state, "IDLE")  # ready, but it does not drive by itself
        self.assertFalse(self.hw.moving)

    def test_not_without_the_dashboard(self):
        self.make()
        self.lose_line()
        self.hw.ir = CENTRE
        self.run_for(3.0, client=None)          # dashboard gone quiet
        # It may carry on while the last message is < 2 s old, but then the
        # heartbeat timeout stops it: it never keeps driving unwatched.
        self.assertIn(self.r.state, ("LINE_LOST", "IDLE"))
        self.assertFalse(self.hw.moving)

    def test_default_waits_then_drives_on_like_the_script(self):
        self.make(auto_resume_steps=robot.RobotConfig().auto_resume_steps)
        self.assertGreater(self.r.config.auto_resume_steps, 0)
        self.lose_line()
        self.run_for(0.5)
        self.assertEqual(self.r.state, "LINE_LOST")          # stopped, waiting for the line
        self.assertFalse(self.hw.moving)
        self.hw.ir = CENTRE                                  # line under the sensors again
        self.run_for(0.1)
        self.assertEqual(self.r.state, "LINE_FOLLOWING")
        self.assertTrue(self.hw.moving)

    def test_zero_end_of_line_stays_stopped(self):
        self.make(auto_resume_steps=0)
        self.lose_line()
        self.hw.ir = (False,) * 5
        self.run_for(0.5)
        self.assertEqual(self.r.state, "LINE_LOST")          # end of the line: stays stopped
        self.assertEqual(self.r.status(now=self.t)["line"]["mode"], "no line")   # live, not stale
        self.hw.ir = CENTRE                                  # put back at the start of the track
        self.run_for(0.5)
        self.assertEqual(self.r.state, "IDLE")               # "ready, press START" - not moving
        self.assertFalse(self.hw.moving)
        self.assertEqual(self.r.status(now=self.t)["line"]["mode"], "on the line")
        self.assertTrue(self.r.start("c", now=self.t).ok)
        self.run_for(0.1)
        self.assertTrue(self.hw.moving)

    def test_can_be_switched_off(self):
        self.make(auto_resume_steps=0)
        self.lose_line()
        self.hw.ir = CENTRE
        self.run_for(0.5)
        self.assertEqual(self.r.state, "IDLE")
        self.assertFalse(self.hw.moving)

    def test_stop_never_restarts_by_itself(self):
        self.make()
        self.r.start("c", now=0.0)
        self.run_for(0.2)
        self.r.stop("c")
        self.run_for(1.0)
        self.assertEqual(self.r.state, "IDLE")
        self.assertFalse(self.hw.moving)

    def test_after_a_scan_it_searches_toward_the_line(self):
        self.make()
        self.r.start("c", now=0.0)
        self.hw.ir = (False, False, False, True, False)       # line slightly right
        self.run_for(0.2)
        self.hw.distances["right"] = 6.0                       # plant on the right
        self.run_for(0.2)
        self.assertEqual(self.r.state, "SCANNING_PLANT")
        self.hw.distances["right"] = 50.0
        self.hw.ir = NONE                                      # line no longer under the sensors
        while self.r.state == "SCANNING_PLANT" and self.t < 10:
            self.run_for(0.05)
        self.run_for(0.05)
        self.assertEqual(self.r.state, "LINE_FOLLOWING")
        self.assertEqual(self.r.last_line.mode, "search")      # turns to find it, no RESUME needed
        self.assertTrue(self.hw.moving)


class ScanPaceTest(unittest.TestCase):
    """Default pace: slow turn, pause, photo, result on screen, slow turn back."""

    def test_default_scan_is_slow_enough_to_follow(self):
        hw = MockHardware(images=[])
        hw.ir = CENTRE
        hw.distances = {"left": 50.0, "right": 50.0}
        t = [0.0]
        healthy = lambda image: InspectionResult("Tomato___healthy", 0.95, True, "Tomato - healthy", True, 1)
        r = robot.Robot(hw, healthy, clock=lambda: t[0], background_jobs=False)
        r.start("c", now=0.0)
        hw.distances["right"] = 6.0
        phases, photo_at, done_at = [], None, None
        while t[0] < 20 and done_at is None:
            t[0] = round(t[0] + 0.01, 6)
            r.note_activity("c", now=t[0])
            r.step(now=t[0])
            if r.scan:
                hw.distances["right"] = 50.0
                if not phases or phases[-1] != r.scan["phase"]:
                    phases.append(r.scan["phase"])
            if photo_at is None and hw.captures:
                photo_at = t[0]
            if phases and r.scan is None and r.state == "LINE_FOLLOWING":
                done_at = t[0]
        self.assertEqual(phases, ["turning", "holding", "inspecting", "showing", "returning", "centering"])
        angles = [a for a in hw.servo_history if a is not None]
        self.assertGreater(len(angles), 20)                   # many small steps, not one jump
        self.assertEqual(max(angles), 90.0)
        self.assertEqual(angles[-1], 0.0)
        self.assertGreaterEqual(photo_at, 2.5)                # 1.5 s turn + settle + 1 s pause
        self.assertGreaterEqual(done_at - photo_at, 4.5)      # 3 s result + 1.5 s turn back
        for _ in range(5):                                    # next control steps
            t[0] = round(t[0] + 0.01, 6)
            r.note_activity("c", now=t[0])
            r.step(now=t[0])
        self.assertTrue(hw.moving)                            # and then it drives on by itself


class CameraSearchTest(unittest.TestCase):
    def test_candidates_skip_the_pi_codec_devices(self):
        import robot_hw
        hw = robot_hw.LgpioHardware.__new__(robot_hw.LgpioHardware)
        hw.config = robot_hw.LgpioConfig()
        hw.camera_index = None
        real_glob = robot_hw.glob.glob
        robot_hw.glob.glob = lambda pattern: ["/dev/video1", "/dev/video10", "/dev/video2", "/dev/video31"]
        try:
            self.assertEqual(hw._camera_candidates(), [1, 2])
            hw.camera_index = 2
            self.assertEqual(hw._camera_candidates(), [2, 1])
            hw.config = robot_hw.LgpioConfig(camera_index=5)
            self.assertEqual(hw._camera_candidates(), [5])
        finally:
            robot_hw.glob.glob = real_glob


if __name__ == "__main__":
    unittest.main()


class LiftedRobotTest(unittest.TestCase):
    """All five sensors on black (robot picked up: nothing reflects) -> stop."""

    make = AutoContinueTest.make
    run_for = AutoContinueTest.run_for

    ALL_BLACK = (True,) * 5

    def test_lifted_robot_stops_and_waits_for_start(self):
        self.make(auto_resume_steps=0)
        self.r.start("c", now=0.0)
        self.run_for(0.2)
        self.assertTrue(self.hw.moving)
        self.hw.ir = self.ALL_BLACK
        self.run_for(0.5)                         # a black start box: still driving
        self.assertEqual(self.r.state, "LINE_FOLLOWING")
        self.run_for(1.0)
        self.assertEqual(self.r.state, "IDLE")
        self.assertFalse(self.hw.moving)
        self.assertIn("lifted", self.r.reason)
        self.hw.ir = CENTRE                       # put back down: does not drive by itself
        self.run_for(1.0)
        self.assertEqual(self.r.state, "IDLE")
        self.assertFalse(self.hw.moving)

    def test_short_cross_line_is_driven_over(self):
        self.make(auto_resume_steps=0)
        self.r.start("c", now=0.0)
        self.run_for(0.2)
        self.hw.ir = self.ALL_BLACK
        self.run_for(0.1)                         # a cross line passes quickly
        self.hw.ir = CENTRE
        self.run_for(0.5)
        self.assertEqual(self.r.state, "LINE_FOLLOWING")
        self.assertTrue(self.hw.moving)

    def test_can_be_switched_off(self):
        self.make(auto_resume_steps=0, all_black_stop_s=0)
        self.r.start("c", now=0.0)
        self.hw.ir = self.ALL_BLACK
        self.run_for(1.0)
        self.assertEqual(self.r.state, "LINE_FOLLOWING")


class LineLogTest(unittest.TestCase):
    make = AutoContinueTest.make
    run_for = AutoContinueTest.run_for

    def test_prints_ir_error_and_wheels_while_following(self):
        self.make(auto_resume_steps=0, line_log_s=0.3)
        lines = []
        self.r._log = lines.append
        self.r.start("c", now=0.0)
        self.hw.ir = (False, False, False, True, False)        # line slightly right
        self.run_for(1.0)
        logged = [line for line in lines if line.startswith("IR=")]
        self.assertTrue(3 <= len(logged) <= 4, logged)
        self.assertIn("IR=[0, 0, 0, 1, 0] | Err=+1.00 | L=100 R=BRK | turn", logged[0])

    def test_off_by_default(self):
        self.make(auto_resume_steps=0)
        lines = []
        self.r._log = lines.append
        self.r.start("c", now=0.0)
        self.run_for(0.5)
        self.assertFalse([line for line in lines if line.startswith("IR=")])


class GapTest(unittest.TestCase):
    """A thin line can sit between two sensors: all five read white for a moment."""

    def test_centred_line_vanishing_keeps_driving_straight(self):
        f = LineFollower()
        f.update(CENTRE, 0.0)
        f.update(CENTRE, 1.0)                     # centred for a while (no side memory)
        command = f.update(NONE, 1.05)
        self.assertEqual(command.mode, "gap")
        self.assertEqual((command.left, command.right), (0.6, 0.6))
        self.assertEqual(f.update((False, False, False, True, False), 1.1).mode, "turn")

    def test_gives_up_after_gap_forward_s(self):
        f = LineFollower()
        f.update(CENTRE, 1.0)
        self.assertEqual(f.update(NONE, 1.2).mode, "gap")
        self.assertEqual(f.update(NONE, 1.35).mode, "lost")

    def test_never_seen_is_lost(self):
        self.assertEqual(LineFollower().update(NONE, 0.0).mode, "lost")

    def test_robot_drives_through_a_short_gap(self):
        t = AutoContinueTest()
        AutoContinueTest.make(t, auto_resume_steps=0)
        t.r.start("c", now=0.0)
        AutoContinueTest.run_for(t, 1.0)
        t.hw.ir = NONE
        AutoContinueTest.run_for(t, 0.15)
        self.assertTrue(t.hw.moving)
        t.hw.ir = CENTRE
        AutoContinueTest.run_for(t, 0.5)
        self.assertEqual(t.r.state, "LINE_FOLLOWING")
