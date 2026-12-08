"""
Tests for the SCAN PLANT / RESUME control logic (no camera, model or GPIO).

Run:
    python3 -m unittest discover -s tests -v
"""

import os
import sys
import tempfile
import threading
import time
import unittest

from PIL import Image

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "src"))

import db
from auto_scan import AutoScanner
from inspection import (
    check_image_quality,
    format_disease_name,
    make_command_sender,
    record_inspection,
    scan_plant,
)

MIN_CONFIDENCE = 0.70


def leaf_like_image(size=64):
    """A usable photo: green with real variation (passes the quality gate)."""
    gradient = Image.linear_gradient("L").resize((size, size))
    dark = Image.new("L", (size, size), 40)
    return Image.merge("RGB", (dark, gradient, dark))


class FakeRobot:
    """Records GPIO commands instead of touching pins."""

    def __init__(self):
        self.calls = []

    def stop(self):
        self.calls.append("stop")

    def forward(self):
        self.calls.append("forward")


class FormatDiseaseNameTest(unittest.TestCase):
    def test_crop_and_disease_are_split(self):
        self.assertEqual(format_disease_name("Tomato___Early_blight"), "Tomato - Early blight")

    def test_healthy_class(self):
        self.assertEqual(format_disease_name("Apple___healthy"), "Apple - healthy")

    def test_label_without_separator(self):
        self.assertEqual(format_disease_name("Some_label"), "Some label")


class ScanFlowTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)

        # Point the real db module at a temporary database + image folder
        self.images_dir = os.path.join(self.tmp.name, "images")
        os.makedirs(self.images_dir)
        db.DB_PATH = os.path.join(self.tmp.name, "test.db")
        db.IMAGES_DIR = self.images_dir
        db.init_db()

        self.robot = FakeRobot()
        self.send = make_command_sender(lambda: self.robot)

    def inspect_with(self, predict_fn):
        def inspect(image):
            result = record_inspection(
                image,
                predict_fn,
                MIN_CONFIDENCE,
                self.images_dir,
                db.get_next_plant_number,
                db.save_inspection,
            )
            return result.accepted

        return inspect

    def capture(self):
        return leaf_like_image()

    def saved_count(self):
        return len(db.get_all_inspections())

    def saved_images(self):
        return os.listdir(self.images_dir)

    # 1. good prediction -> saved, robot moves on
    def test_good_prediction_saves_and_resumes(self):
        resumed = scan_plant(
            self.send, self.capture,
            self.inspect_with(lambda img: ("Tomato___Early_blight", 0.82)),
        )
        self.assertTrue(resumed)
        self.assertEqual(self.robot.calls, ["stop", "forward"])
        self.assertEqual(self.saved_count(), 1)
        self.assertEqual(self.saved_images(), ["plant_1.jpg"])
        self.assertEqual(db.get_all_inspections()[0][1], "Tomato - Early blight")

    # 2. low confidence -> nothing saved, robot stays stopped
    def test_low_confidence_saves_nothing_and_stays_stopped(self):
        resumed = scan_plant(
            self.send, self.capture,
            self.inspect_with(lambda img: ("Tomato___Early_blight", 0.54)),
        )
        self.assertFalse(resumed)
        self.assertEqual(self.robot.calls, ["stop"])
        self.assertEqual(self.saved_count(), 0)
        self.assertEqual(self.saved_images(), [])

    # exactly at the threshold counts as accepted
    def test_threshold_boundary_is_accepted(self):
        resumed = scan_plant(
            self.send, self.capture,
            self.inspect_with(lambda img: ("Apple___healthy", MIN_CONFIDENCE)),
        )
        self.assertTrue(resumed)
        self.assertEqual(self.saved_count(), 1)

    # 3. camera failure -> robot stays stopped
    def test_camera_failure_stays_stopped(self):
        errors = []

        def broken_camera():
            raise RuntimeError("Could not open USB webcam.")

        resumed = scan_plant(
            self.send, broken_camera,
            self.inspect_with(lambda img: ("Apple___healthy", 0.99)),
            on_error=errors.append,
        )
        self.assertFalse(resumed)
        self.assertEqual(self.robot.calls, ["stop"])
        self.assertEqual(self.saved_count(), 0)
        self.assertEqual(len(errors), 1)

    # 4. model failure -> robot stays stopped, nothing saved
    def test_model_failure_stays_stopped(self):
        errors = []

        def broken_model(img):
            raise RuntimeError("interpreter failed")

        resumed = scan_plant(
            self.send, self.capture, self.inspect_with(broken_model),
            on_error=errors.append,
        )
        self.assertFalse(resumed)
        self.assertEqual(self.robot.calls, ["stop"])
        self.assertEqual(self.saved_count(), 0)
        self.assertEqual(len(errors), 1)

    # RESUME ROBOT button after a stopped scan -> one FORWARD pulse
    def test_manual_resume_sends_forward_after_failures(self):
        scan_plant(
            self.send, self.capture,
            self.inspect_with(lambda img: ("Tomato___Early_blight", 0.30)),
        )
        self.assertEqual(self.robot.calls, ["stop"])

        self.assertTrue(self.send("RESUME"))
        self.assertEqual(self.robot.calls, ["stop", "forward"])

    # buttons with no GPIO (e.g. on a Mac)
    def test_commands_report_failure_without_robot(self):
        send = make_command_sender(lambda: None)
        self.assertFalse(send("STOP"))
        self.assertFalse(send("RESUME"))

    def test_unknown_command_is_rejected(self):
        self.assertFalse(self.send("REVERSE"))
        self.assertEqual(self.robot.calls, [])

    # STOP could not be sent -> do not scan a robot that may still be moving
    def test_failed_stop_cancels_scan(self):
        errors, captured = [], []

        def capture():
            captured.append(1)
            return self.capture()

        resumed = scan_plant(
            make_command_sender(lambda: None), capture,
            self.inspect_with(lambda img: ("Apple___healthy", 0.99)),
            on_error=errors.append,
        )
        self.assertFalse(resumed)
        self.assertEqual(captured, [])
        self.assertEqual(self.saved_count(), 0)
        self.assertEqual(len(errors), 1)

    def test_failed_stop_allowed_on_dev_machine(self):
        resumed = scan_plant(
            make_command_sender(lambda: None), self.capture,
            self.inspect_with(lambda img: ("Apple___healthy", 0.99)),
            require_stop=False,
        )
        self.assertFalse(resumed)          # RESUME cannot be sent either
        self.assertEqual(self.saved_count(), 1)

    # only diseased plants are listed; healthy ones are still counted
    def test_dashboard_lists_only_diseased(self):
        for label, conf in [("Apple___healthy", 0.95),
                            ("Corn_(maize)___Common_rust_", 0.97),
                            ("Tomato___healthy", 0.90)]:
            scan_plant(self.send, self.capture, self.inspect_with(lambda img, l=label, c=conf: (l, c)))

        total, healthy, diseased = db.get_summary_stats()
        self.assertEqual((total, healthy, diseased), (3, 2, 1))
        listed = db.get_disease_inspections()
        self.assertEqual(len(listed), 1)
        self.assertIn("Common rust", listed[0][1])


class ImageQualityTest(ScanFlowTest):
    """Unusable photos are rejected before the model runs; nothing is saved."""

    def scan_image(self, image):
        calls = []

        def model(img):
            calls.append(img)
            return ("Tomato___Late_blight", 0.95)   # what the model said for black frames

        errors = []
        resumed = scan_plant(
            self.send, lambda: image, self.inspect_with(model), on_error=errors.append
        )
        return resumed, calls

    def assert_rejected(self, image):
        resumed, model_calls = self.scan_image(image)
        self.assertFalse(resumed)
        self.assertEqual(model_calls, [])
        self.assertEqual(self.robot.calls, ["stop"])
        self.assertEqual(self.saved_count(), 0)
        self.assertEqual(self.saved_images(), [])

    def test_black_frame_is_rejected(self):
        # The stored plant_13/14/18 photos were exactly this
        self.assert_rejected(Image.new("RGB", (640, 480), "black"))
        self.assertIn("too dark", check_image_quality(Image.new("RGB", (8, 8), "black")))

    def test_nearly_black_frame_is_rejected(self):
        # Like plant_15: mean ~20, a little noise
        noise = Image.effect_noise((64, 64), 10).point(lambda v: v // 6)
        self.assert_rejected(Image.merge("RGB", (noise, noise, noise)))

    def test_overexposed_frame_is_rejected(self):
        self.assert_rejected(Image.new("RGB", (64, 64), (250, 250, 250)))
        self.assertIn("overexposed", check_image_quality(Image.new("RGB", (8, 8), "white")))

    def test_flat_blank_frame_is_rejected(self):
        self.assert_rejected(Image.new("RGB", (64, 64), "green"))
        self.assertIn("blank", check_image_quality(Image.new("RGB", (8, 8), "green")))

    def test_usable_photo_passes(self):
        self.assertIsNone(check_image_quality(leaf_like_image()))
        resumed, model_calls = self.scan_image(leaf_like_image())
        self.assertTrue(resumed)
        self.assertEqual(len(model_calls), 1)

    def test_rejection_reason_is_returned(self):
        result = record_inspection(
            Image.new("RGB", (8, 8), "black"), lambda img: ("x", 1.0), MIN_CONFIDENCE,
            self.images_dir, db.get_next_plant_number, db.save_inspection,
        )
        self.assertFalse(result.accepted)
        self.assertIn("too dark", result.rejected_reason)


class AutoScannerTest(unittest.TestCase):
    def make_scanner(self, signals, accept, send=None):
        calls = {"send": [], "capture": 0}
        pending = list(signals)

        def wait_for_plant(timeout):
            if pending:
                return pending.pop(0)
            time.sleep(0.01)
            return False

        def default_send(command):
            calls["send"].append(command)
            return True

        def capture():
            calls["capture"] += 1
            return Image.new("RGB", (8, 8))

        scanner = AutoScanner(
            wait_for_plant, send or default_send, capture, lambda img: accept, max_attempts=3
        )
        return scanner, calls

    def wait_until(self, condition, timeout=3):
        end = time.time() + timeout
        while time.time() < end:
            if condition():
                return True
            time.sleep(0.01)
        return False

    def test_plant_signal_triggers_scan_and_resume(self):
        scanner, calls = self.make_scanner([False, True], accept=True)
        scanner.start()
        self.assertTrue(self.wait_until(lambda: scanner.scans_done == 1))
        scanner.stop()
        self.assertEqual(calls["send"], ["STOP", "RESUME"])
        self.assertEqual(calls["capture"], 1)

    def test_no_signal_means_no_scan(self):
        scanner, calls = self.make_scanner([], accept=True)
        scanner.start()
        time.sleep(0.2)
        scanner.stop()
        self.assertEqual(calls["capture"], 0)
        self.assertEqual(calls["send"], [])

    def test_uncertain_result_retries_then_waits_for_operator(self):
        scanner, calls = self.make_scanner([True], accept=False)
        scanner.start()
        self.assertTrue(self.wait_until(lambda: scanner.state == "needs_attention"))
        scanner.stop()
        self.assertEqual(calls["capture"], 3)
        self.assertNotIn("RESUME", calls["send"])
        self.assertEqual(scanner.scans_done, 0)

    def test_stop_failure_never_captures(self):
        scanner, calls = self.make_scanner([True], accept=True, send=lambda c: False)
        scanner.start()
        self.assertTrue(self.wait_until(lambda: scanner.state == "needs_attention"))
        scanner.stop()
        self.assertEqual(calls["capture"], 0)


if __name__ == "__main__":
    unittest.main()
