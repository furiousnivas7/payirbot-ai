"""Tests for src/robot_status_view.py (dashboard text for robot.py's status)."""

import os
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src"))

import robot_status_view as view  # noqa: E402


class RobotStatusViewTest(unittest.TestCase):
    def test_detects_python_robot(self):
        self.assertTrue(view.is_python_robot({"robot": "python"}))
        self.assertFalse(view.is_python_robot({"state": "IDLE", "safety": {}}))   # C++ controller
        self.assertFalse(view.is_python_robot(None))

    def test_ir_pattern(self):
        self.assertEqual(view.ir_pattern([False, True, True, False, False]), "○ ● ● ○ ○")
        self.assertEqual(view.ir_pattern(None), "-")

    def test_line_text(self):
        self.assertEqual(view.line_text({"mode": "follow", "position": 0.0}), "following, centre (+0.0)")
        self.assertEqual(view.line_text({"mode": "pivot", "position": -2.0}), "pivot turn, left (-2.0)")
        self.assertEqual(view.line_text({"mode": "search", "position": None}), "searching")
        self.assertEqual(view.line_text(None), "-")

    def test_distance_text(self):
        self.assertEqual(view.distance_text(6.25), "6.2 cm")
        self.assertEqual(view.distance_text(None), "no reading")
        self.assertEqual(view.distance_text(7.0, armed=False), "7.0 cm (waiting for gap)")

    def test_scan_text(self):
        self.assertIsNone(view.scan_text(None))
        self.assertEqual(view.scan_text({"side": "left", "phase": "turning", "attempt": 0}),
                         "Plant on the left side: turning the camera")
        self.assertEqual(view.scan_text({"side": "right", "phase": "inspecting", "attempt": 2}),
                         "Plant on the right side: taking the photo and analysing, photo 2")
        self.assertEqual(view.scan_text({"side": "centre", "phase": "turning", "manual": True}),
                         "Manual scan on the centre side: turning the camera")

    def test_result_summary(self):
        self.assertEqual(view.result_summary(None), (None, "No plant scanned yet."))
        level, text = view.result_summary({"side": "left", "accepted": True, "disease": "Tomato - healthy",
                                           "confidence": 0.951, "plant_number": 4})
        self.assertEqual((level, text), ("success", "Plant 4 (left side): Tomato - healthy, 95% confidence"))
        level, _ = view.result_summary({"side": "right", "accepted": True, "disease": "Potato - Late blight",
                                        "confidence": 0.9, "plant_number": 5})
        self.assertEqual(level, "error")
        level, text = view.result_summary({"side": "right", "accepted": False, "attempt": 3,
                                           "rejected_reason": "too dark"})
        self.assertEqual((level, text), ("warning", "Plant (right side) not inspected after 3 photo(s): too dark"))
        _, text = view.result_summary({"side": "centre", "manual": True, "accepted": True,
                                       "disease": "Tomato - healthy", "confidence": 0.9, "plant_number": 7})
        self.assertEqual(text, "Plant 7 (centre side, manual scan): Tomato - healthy, 90% confidence")

    def test_every_robot_state_has_a_label(self):
        import robot
        for state in ("IDLE", "LINE_LOST") + robot.MOVING_STATES + robot.LATCHED_STATES:
            self.assertNotEqual(view.state_label(state), state)


if __name__ == "__main__":
    unittest.main()
