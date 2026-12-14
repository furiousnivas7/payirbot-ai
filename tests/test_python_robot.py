"""
Tests for the Python robot: pin map, PD line follower, plant trigger,
robot.py state machine and its socket server. Mock hardware only - no GPIO.

Run:
    python3 -m unittest discover -s tests -v
"""

import importlib.util
import os
import re
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src"))

import robot  # noqa: E402
from controller_client import ControllerClient, ControllerCommandError, send_emergency_stop  # noqa: E402
from inspection import InspectionResult  # noqa: E402
from line_follower import BRAKE, LineFollower, LineFollowerConfig  # noqa: E402
from plant_trigger import PlantTriggerConfig, SideTrigger  # noqa: E402
from robot_hw import FAR_CM, LgpioConfig, LgpioHardware, MockHardware, TrackSimulator  # noqa: E402
from robot_pins import PINS, RESERVED_BCM  # noqa: E402

CENTRE = (False, False, True, False, False)


def healthy(image):
    return InspectionResult("Tomato___healthy", 0.95, True, "Tomato - healthy", True, 1)


class PinMapTest(unittest.TestCase):
    def test_matches_the_cpp_pin_map(self):
        with open(os.path.join(ROOT, "pi_controller", "include", "payirbot", "PinMap.h")) as f:
            header = f.read()
        cpp = {name: int(bcm) for bcm, name in
               re.findall(r"PinRole::\w+,\s*(\d+),\s*\d+,\s*PinDirection::\w+,\s*\"(\w+)\"", header)}
        self.assertEqual(len(cpp), 17)
        names = {"TB6612_STBY": "STBY", "TB6612_PWMA": "PWMA", "TB6612_AIN1": "AIN1", "TB6612_AIN2": "AIN2",
                 "TB6612_PWMB": "PWMB", "TB6612_BIN1": "BIN1", "TB6612_BIN2": "BIN2", "SERVO_SIGNAL": "SERVO"}
        self.assertEqual({names.get(k, k): v for k, v in cpp.items()}, PINS)

    def test_no_duplicates_or_reserved_pins(self):
        self.assertEqual(len(set(PINS.values())), len(PINS))
        self.assertFalse(set(PINS.values()) & set(RESERVED_BCM))


class LineFollowerTest(unittest.TestCase):
    """The steering of the hand-tested lgpio script (duty %, shown as fractions)."""

    def setUp(self):
        self.f = LineFollower(LineFollowerConfig())     # the script's values

    def test_centred_line_cruises_at_base_speed(self):
        c = self.f.update(CENTRE, 0.0)
        self.assertEqual((c.mode, c.position, c.left, c.right), ("follow", 0.0, 0.6, 0.6))

    def test_gentle_correction(self):
        c = self.f.update((False, True, True, False, False), 0.0)    # error -0.5
        self.assertEqual(c.mode, "follow")
        self.assertAlmostEqual(c.left, 0.49)                          # 60 - 22*0.5 = 49 %
        self.assertAlmostEqual(c.right, 0.71)                         # 60 + 11 = 71 %

    def test_wheel_rules_stall_pivot_and_cap(self):
        f = self.f
        self.assertEqual(f.wheel_speeds(0.0), (60.0, 60.0))
        self.assertEqual(f.wheel_speeds(0.7), (75.4, 0.0))           # 44.6 % < 45 % min run -> stop
        self.assertEqual(f.wheel_speeds(1.7), (85.0, -48.0))         # cap 85 %; 22.6 % < 25 % -> reverse 48 %
        self.assertEqual(f.wheel_speeds(-1.7), (-48.0, 85.0))

    def test_line_under_s2_or_s4_is_a_brake_turn(self):
        c = self.f.update((False, True, False, False, False), 0.0)   # error -1 -> turn left
        self.assertEqual((c.mode, c.left, c.right), ("turn", BRAKE, 1.0))
        c = self.f.update((False, False, False, True, False), 0.1)
        self.assertEqual((c.mode, c.left, c.right), ("turn", 1.0, BRAKE))

    def test_inner_wheel_can_reverse_instead_of_brake(self):
        f = LineFollower(LineFollowerConfig(turn_inner_reverse=40))
        c = f.update((False, False, False, True, False), 0.0)
        self.assertEqual((c.left, c.right), (1.0, -0.4))

    def test_sharp_corner_holds_the_turn_until_centred(self):
        c = self.f.update((True, False, False, False, False), 0.0)    # S1 only
        self.assertEqual((c.mode, c.left, c.right), ("sharp_turn", BRAKE, 1.0))
        c = self.f.update((False, False, False, False, False), 0.05)   # line between sensors: search, same way
        self.assertEqual((c.mode, c.left, c.right), ("search", BRAKE, 1.0))
        c = self.f.update((False, True, True, False, False), 0.1)      # still left of centre: keep turning
        self.assertEqual(c.mode, "sharp_turn")
        c = self.f.update(CENTRE, 0.15)                                # centred -> normal following
        self.assertEqual((c.mode, c.left, c.right), ("follow", 0.6, 0.6))

    def test_both_outer_sensors_is_not_a_sharp_turn(self):
        c = self.f.update((True, True, True, True, True), 0.0)         # crossing / wide marker
        self.assertEqual((c.mode, c.position, c.left, c.right), ("follow", 0.0, 0.6, 0.6))

    def test_derivative_term(self):
        f = LineFollower(LineFollowerConfig(kp=0.0, kd=1.0))
        f.update(CENTRE, 0.0)
        c = f.update((False, False, True, True, False), 0.1)           # +0.5 in 0.1 s -> d = 5 -> +/-5 %
        self.assertAlmostEqual(c.left, 0.65)
        self.assertAlmostEqual(c.right, 0.55)

    def test_derivative_dt_floor(self):
        f = LineFollower(LineFollowerConfig(kp=0.0, kd=1.0))
        f.update(CENTRE, 0.0)
        c = f.update((False, False, True, True, False), 0.0)           # dt 0 -> floored at 5 ms
        self.assertAlmostEqual(c.left, 0.85)                            # 60 + 100 capped at 85

    def test_never_seen_line_does_not_move(self):
        c = self.f.update((False,) * 5, 0.0)
        self.assertEqual((c.mode, c.left, c.right), ("lost", 0.0, 0.0))

    def test_line_lost_right_after_off_centre_searches_then_gives_up(self):
        self.f.update((False, False, False, True, False), 0.0)        # seen right
        c = self.f.update((False,) * 5, 0.2)                          # within 0.25 s memory
        self.assertEqual((c.mode, c.left, c.right), ("search", 1.0, BRAKE))
        self.assertEqual(self.f.update((False,) * 5, 2.2).mode, "search")     # exactly 2.0 s
        self.assertEqual(self.f.update((False,) * 5, 2.21).mode, "lost")

    def test_line_lost_after_being_centred_stops(self):
        self.f.update((False, False, False, True, False), 0.0)
        self.f.update(CENTRE, 0.1)
        c = self.f.update((False,) * 5, 0.5)                          # off-centre was 0.5 s ago: end of line
        self.assertEqual((c.mode, c.left, c.right), ("lost", 0.0, 0.0))

    def test_invalid_config_is_rejected(self):
        for bad in [dict(base_speed=150), dict(kp=-1), dict(min_run=70), dict(weights=(1, 2, 3)),
                    dict(turn_assist_error=0), dict(pivot_below=50)]:
            with self.assertRaises(ValueError, msg=bad):
                LineFollower(LineFollowerConfig(**bad))
        with self.assertRaises(ValueError):
            self.f.update((True, False), 0.0)


class PlantTriggerTest(unittest.TestCase):
    def setUp(self):
        self.t = SideTrigger(PlantTriggerConfig(trigger_cm=10, min_cm=2, required_hits=3, rearm_cm=15,
                                                required_clear=3, rearm_after_s=None))

    def feed(self, values):
        return [self.t.update(v) for v in values]

    def test_needs_three_hits_in_a_row(self):
        self.assertEqual(self.feed([8, 8, 50, 8, 8, 8]), [False] * 5 + [True])

    def test_threshold_is_inclusive(self):
        self.assertEqual(self.feed([10.0, 10.0, 10.0]), [False, False, True])
        self.t = SideTrigger(self.t.config)
        self.assertEqual(self.feed([10.01] * 5), [False] * 5)

    def test_invalid_reading_never_counts(self):
        self.assertEqual(self.feed([8, None, 8, 8, 1.0, 8, 8]), [False] * 7)

    def test_one_plant_fires_once(self):
        fired = self.feed([8] * 20)
        self.assertEqual(fired.count(True), 1)

    def test_rearm_needs_clear_readings_above_rearm_distance(self):
        self.feed([8, 8, 8])
        self.assertEqual(self.feed([12, 12, 12, 8, 8, 8]), [False] * 6)    # 12 cm is not clear (hysteresis)
        self.assertFalse(self.t.armed)
        self.feed([30, None, 30, 30])
        self.assertFalse(self.t.armed)                                      # None reset the clear count
        self.feed([30])
        self.assertTrue(self.t.armed)
        self.assertEqual(self.feed([8, 8, 8]), [False, False, True])        # the next plant

    def test_far_counts_as_clear(self):
        self.feed([8, 8, 8])
        self.feed([FAR_CM] * 3)
        self.assertTrue(self.t.armed)

    def test_default_is_two_hits_like_the_script(self):
        t = SideTrigger()
        self.assertEqual([t.update(v, 0.0) for v in (8, 8)], [False, True])

    def test_cooldown_rearms_only_after_the_scan_finished(self):
        t = SideTrigger(PlantTriggerConfig(required_hits=2, rearm_after_s=3.0))
        t.update(8, 0.0)
        self.assertTrue(t.update(8, 0.0))
        t.update(8, 10.0)
        self.assertFalse(t.armed)                 # no timer until the scan finished
        t.start_cooldown(10.0)
        t.update(8, 12.99)
        self.assertFalse(t.armed)
        t.update(8, 13.0)
        self.assertTrue(t.armed)                  # pots touching each other: the next one is scanned too

    def test_invalid_config(self):
        for bad in [dict(rearm_cm=10), dict(min_cm=0), dict(required_hits=0), dict(min_cm=12),
                    dict(rearm_after_s=0)]:
            with self.assertRaises(ValueError, msg=bad):
                SideTrigger(PlantTriggerConfig(**bad))


class RobotTest(unittest.TestCase):
    """Deterministic: explicit times, camera/model run inline."""

    def make(self, inspect=healthy, **config):
        self.hw = MockHardware(images=[])
        self.hw.ir = CENTRE
        self.hw.distances = {"left": 50.0, "right": 50.0}
        fast = {"servo_speed_deg_s": 0.0, "pause_before_photo_s": 0.0, "show_result_s": 0.0}
        cfg = robot.RobotConfig(servo_settle_s=0.5, ultrasonic_interval_s=0.02, **{**fast, **config})
        self.r = robot.Robot(self.hw, inspect, cfg, clock=lambda: self.t, background_jobs=False)
        self.t = 0.0
        return self.r

    def run_for(self, seconds, dt=0.01, client="c"):
        end = self.t + seconds
        while self.t < end - 1e-9:
            self.t = round(self.t + dt, 6)
            if client is not None:
                self.r.note_activity(client, now=self.t)
            self.r.step(now=self.t)

    def test_starts_idle_with_motors_off(self):
        self.make()
        self.run_for(1.0)
        self.assertEqual(self.r.state, "IDLE")
        self.assertFalse(self.hw.standby_enabled)
        self.assertEqual((self.hw.left, self.hw.right), (0.0, 0.0))
        self.assertIsNone(self.hw.servo_angle)
        self.assertEqual(self.hw.servo_history, [])

    def test_start_follows_the_line(self):
        self.make()
        self.assertTrue(self.r.start("c", now=0.0).ok)
        self.run_for(0.1)
        self.assertEqual(self.r.state, "LINE_FOLLOWING")
        self.assertTrue(self.hw.standby_enabled)
        self.assertEqual((self.hw.left, self.hw.right), (0.6, 0.6))

    def scan_side(self, side, angle):
        self.make()
        self.r.start("c", now=0.0)
        self.run_for(0.1)
        self.hw.distances[side] = 6.0
        self.run_for(0.15)                                 # 2 readings of that side (sides alternate)
        self.assertEqual(self.r.state, "SCANNING_PLANT")
        self.assertFalse(self.hw.moving)
        self.assertEqual(self.hw.servo_angle, angle)
        self.assertEqual(self.hw.captures, 0)              # not before the servo settled
        self.run_for(0.55)
        self.assertEqual(self.hw.captures, 1)
        self.assertFalse(self.hw.moving)
        self.assertEqual(self.r.scans_done, 1)
        self.assertEqual(self.r.last_result["side"], side)
        self.run_for(0.6)
        self.assertEqual(self.r.state, "LINE_FOLLOWING")
        self.assertTrue(self.hw.moving)
        self.assertEqual([a for a in self.hw.servo_history if a is not None], [angle, 0.0])

    def test_plant_on_the_left_turns_camera_minus_90(self):
        self.scan_side("left", -90.0)

    def test_plant_on_the_right_turns_camera_plus_90(self):
        self.scan_side("right", 90.0)

    def test_same_plant_is_scanned_once(self):
        self.make(plant=PlantTriggerConfig(rearm_after_s=None))
        self.r.start("c", now=0.0)
        self.hw.distances["left"] = 6.0
        self.run_for(8.0)                                  # the plant stays beside the robot
        self.assertEqual(self.hw.captures, 1)
        self.assertEqual(self.r.state, "LINE_FOLLOWING")

    def test_cooldown_counts_from_the_end_of_the_scan(self):
        self.make()                                        # default: re-arm 3 s after the scan
        self.r.start("c", now=0.0)
        self.hw.distances["left"] = 6.0                    # a continuous row of pots
        self.run_for(1.5)
        self.assertEqual(self.hw.captures, 1)
        finished = next(e for e in self.r.events if e["detail"] == "plant scan finished; line following")
        self.assertTrue(finished)
        self.run_for(2.5)                                  # < 3 s of driving since the scan ended
        self.assertEqual(self.hw.captures, 1)
        self.run_for(1.0)
        self.assertEqual(self.hw.captures, 2)

    def test_plants_on_both_sides_scans_left_then_right(self):
        self.make()
        self.r.start("c", now=0.0)
        self.hw.distances = {"left": 6.0, "right": 6.0}
        self.run_for(3.0)
        self.assertEqual(self.hw.captures, 2)
        self.assertEqual([a for a in self.hw.servo_history if a is not None], [-90.0, 0.0, 90.0, 0.0])
        self.assertEqual(self.r.state, "LINE_FOLLOWING")

    def test_no_plant_trigger_while_idle(self):
        self.make()
        self.hw.distances["left"] = 6.0
        self.run_for(1.0)
        self.assertEqual(self.hw.captures, 0)

    def test_unusable_photo_is_retaken_then_robot_moves_on(self):
        results = []

        def blurry(image):
            results.append(1)
            return InspectionResult("", 0.0, False, rejected_reason="too dark")

        self.make(inspect=blurry)
        self.r.start("c", now=0.0)
        self.hw.distances["right"] = 6.0
        self.run_for(2.0)
        self.assertEqual(len(results), 3)
        self.assertEqual(self.r.scans_done, 0)
        self.assertEqual(self.r.state, "LINE_FOLLOWING")
        self.assertIn("PLANT_NOT_INSPECTED", [e["type"] for e in self.r.events])

    def test_camera_failure_is_reported_and_the_robot_drives_on(self):
        self.make()
        self.hw.capture_error = RuntimeError("camera unplugged")
        self.r.start("c", now=0.0)
        self.hw.distances["left"] = 6.0
        self.run_for(0.3)
        self.hw.distances["left"] = 50.0
        self.run_for(3.0)
        self.assertEqual(self.r.state, "LINE_FOLLOWING")      # no ERROR, no RESET needed
        self.assertTrue(self.hw.moving)
        events = [e for e in self.r.events if e["type"] == "CAMERA_PROBLEM"]
        self.assertEqual(len(events), 1)
        self.assertIn("camera unplugged", events[0]["detail"])
        self.assertIsNone(self.r.last_result)                 # not shown on the dashboard, only logged
        self.assertIn("photo 2", [e["detail"] for e in self.r.events if e["type"] == "RETAKE"][-1])
        self.assertIn(0.0, self.hw.servo_history)             # camera back to the centre
        self.assertIsNone(self.hw.servo_angle)

    def test_scan_cut_short_turns_the_camera_back_to_the_centre(self):
        self.make()
        self.r.start("c", now=0.0)
        self.hw.distances["right"] = 6.0
        self.run_for(0.3)
        self.assertEqual(self.r.state, "SCANNING_PLANT")
        self.assertEqual(self.hw.servo_angle, 90.0)
        self.r.stop("c")
        self.assertEqual(self.hw.servo_angle, 0.0)            # centred at once
        self.run_for(1.0)
        self.assertIsNone(self.hw.servo_angle)                # then signal off (no buzz)
        self.assertEqual(self.r.state, "IDLE")
        self.assertFalse(self.hw.moving)

    def test_stop_during_scan_does_not_resume(self):
        self.make()
        self.r.start("c", now=0.0)
        self.hw.distances["left"] = 6.0
        self.run_for(0.3)
        self.assertEqual(self.r.state, "SCANNING_PLANT")
        self.r.stop("c")
        self.run_for(2.0)
        self.assertEqual(self.r.state, "IDLE")
        self.assertFalse(self.hw.moving)
        self.assertIsNone(self.hw.servo_angle)

    def test_emergency_stop_latches_until_reset_and_reset_does_not_move(self):
        self.make()
        self.r.start("c", now=0.0)
        self.run_for(0.1)
        self.assertTrue(self.r.emergency_stop("c").ok)
        self.assertFalse(self.hw.moving)
        for command in (self.r.start, self.r.resume):
            result = command("c", now=self.t)
            self.assertFalse(result.ok)
            self.assertEqual(result.code, "LATCHED")
        self.run_for(1.0)
        self.assertEqual(self.r.state, "EMERGENCY_STOP")
        self.assertTrue(self.r.reset("c").ok)
        self.run_for(1.0)
        self.assertEqual(self.r.state, "IDLE")
        self.assertFalse(self.hw.moving)

    def test_emergency_stop_during_scan(self):
        self.make()
        self.r.start("c", now=0.0)
        self.hw.distances["right"] = 6.0
        self.run_for(0.3)
        self.r.emergency_stop("c")
        self.run_for(2.0)
        self.assertEqual(self.r.state, "EMERGENCY_STOP")
        self.assertFalse(self.hw.moving)

    def test_line_lost_searches_then_stops_and_resume_continues(self):
        self.make()
        self.r.start("c", now=0.0)
        self.hw.ir = (False, True, False, False, False)       # line left
        self.run_for(0.1)
        self.hw.ir = (False,) * 5
        self.run_for(1.0)
        self.assertEqual(self.r.state, "LINE_FOLLOWING")       # still searching (2 s)
        self.assertEqual((self.hw.left, self.hw.right), (BRAKE, 1.0))
        self.run_for(1.1)                                      # search over -> motors stop at once
        self.assertEqual(self.r.state, "LINE_FOLLOWING")
        self.assertFalse(self.hw.moving)
        self.run_for(0.3)                                      # still gone after the grace -> LINE_LOST
        self.assertEqual(self.r.state, "LINE_LOST")
        self.assertFalse(self.hw.moving)
        self.hw.ir = CENTRE
        self.assertTrue(self.r.resume("c", now=self.t).ok)
        self.run_for(0.1)
        self.assertTrue(self.hw.moving)

    def test_short_line_flicker_does_not_latch_line_lost(self):
        self.make()
        self.r.start("c", now=0.0)
        self.run_for(0.5)                                      # centred for a while
        self.hw.ir = (False,) * 5
        self.run_for(0.2)                                      # gone 0.2 s: drives straight through the gap
        self.assertTrue(self.hw.moving)
        self.hw.ir = CENTRE
        self.run_for(0.1)
        self.assertEqual(self.r.state, "LINE_FOLLOWING")
        self.assertTrue(self.hw.moving)

    def test_status_reports_brake_as_zero_speed(self):
        self.make()
        self.r.start("c", now=0.0)
        self.hw.ir = (False, True, False, False, False)
        self.run_for(0.05)
        motors = self.r.status(now=self.t)["motors"]
        self.assertEqual((motors["leftSpeed"], motors["leftBrake"], motors["rightSpeed"]), (0.0, True, 1.0))

    def test_client_heartbeat_boundary(self):
        self.make()
        self.r.start("c", now=0.0)
        self.r.step(now=2.0)                                   # exactly 2.0 s: still allowed
        self.assertEqual(self.r.state, "LINE_FOLLOWING")
        self.r.step(now=2.001)
        self.assertEqual(self.r.state, "IDLE")
        self.assertFalse(self.hw.moving)
        self.r.step(now=3.0)
        self.assertEqual(self.r.state, "IDLE")                 # never restarts by itself

    def test_other_clients_do_not_keep_it_moving(self):
        self.make()
        self.r.start("c", now=0.0)
        self.run_for(2.5, client="someone-else")
        self.assertEqual(self.r.state, "IDLE")

    def test_controlling_client_disconnect_stops(self):
        self.make()
        self.r.start("c", now=0.0)
        self.run_for(0.1)
        self.r.client_disconnected("other")
        self.assertEqual(self.r.state, "LINE_FOLLOWING")
        self.r.client_disconnected("c")
        self.assertEqual(self.r.state, "IDLE")
        self.assertFalse(self.hw.moving)

    def test_loop_stall_watchdog(self):
        self.make()
        self.r.start("c", now=0.0)
        self.run_for(0.1)
        self.r.watchdog_check(self.t + 0.25)                   # at the limit: nothing
        self.assertTrue(self.hw.moving)
        self.r.watchdog_check(self.t + 0.251)
        self.assertFalse(self.hw.moving)
        self.run_for(0.01)
        self.assertEqual(self.r.state, "ERROR")
        self.assertFalse(self.hw.moving)

    def test_start_only_from_idle_and_resume_only_from_line_lost(self):
        self.make()
        self.assertEqual(self.r.resume("c", now=0.0).code, "INVALID_STATE")
        self.r.start("c", now=0.0)
        self.assertEqual(self.r.start("c", now=0.0).code, "INVALID_STATE")

    def manual_scan(self, from_state_setup, side, angle):
        self.make()
        from_state_setup()
        before = self.r.state
        self.assertTrue(self.r.scan_plant(side, "c", now=self.t).ok)
        self.assertEqual(self.r.state, "SCANNING_PLANT")
        self.assertFalse(self.hw.moving)
        self.assertEqual(self.hw.servo_angle, angle)
        self.run_for(2.0)
        self.assertEqual(self.hw.captures, 1)
        self.assertTrue(self.r.last_result["manual"])
        self.assertEqual(self.r.state, before)
        return before

    def test_manual_scan_from_idle_stays_idle(self):
        self.manual_scan(lambda: None, "centre", 0.0)
        self.assertFalse(self.hw.moving)
        self.assertFalse(self.hw.standby_enabled)

    def test_manual_scan_while_driving_drives_on(self):
        self.manual_scan(lambda: (self.r.start("c", now=0.0), self.run_for(0.1)), "left", -90.0)
        self.assertTrue(self.hw.moving)

    def test_manual_scan_from_line_lost_stays_line_lost(self):
        def lose_line():
            self.r.start("c", now=0.0)
            self.hw.ir = (False,) * 5
            self.run_for(1.2)
            self.assertEqual(self.r.state, "LINE_LOST")
        self.manual_scan(lose_line, "right", 90.0)
        self.assertFalse(self.hw.moving)

    def test_manual_scan_from_idle_ignores_plants_beside_it(self):
        self.make()
        self.hw.distances = {"left": 6.0, "right": 6.0}
        self.r.scan_plant("centre", "c", now=0.0)
        self.run_for(3.0)
        self.assertEqual(self.hw.captures, 1)
        self.assertEqual(self.r.state, "IDLE")

    def test_manual_scan_refusals(self):
        self.make()
        self.assertEqual(self.r.scan_plant("up", "c", now=0.0).code, "INVALID_REQUEST")
        self.r.scan_plant("left", "c", now=0.0)
        self.assertEqual(self.r.scan_plant("left", "c", now=0.0).code, "BUSY")
        self.r.emergency_stop("c")
        self.assertEqual(self.r.scan_plant("left", "c", now=0.0).code, "LATCHED")
        self.run_for(2.0)
        self.assertEqual(self.r.state, "EMERGENCY_STOP")
        self.assertFalse(self.hw.moving)

    def test_every_photo_is_saved_for_the_dashboard(self):
        photo_dir = tempfile.mkdtemp(prefix="pr-photo-")
        self.addCleanup(shutil.rmtree, photo_dir, True)
        path = os.path.join(photo_dir, "latest_photo.jpg")

        def dark(image):
            return InspectionResult("", 0.0, False, rejected_reason="too dark")

        self.make(inspect=dark)
        self.r.photo_path = path
        self.r.scan_plant("right", "c", now=0.0)
        self.run_for(2.0)
        self.assertTrue(os.path.exists(path))                     # saved although it was unusable
        photo = self.r.status(now=self.t)["latestPhoto"]
        self.assertEqual((photo["path"], photo["side"], photo["attempt"]), (path, "right", 3))
        self.assertFalse(os.path.exists(path + ".tmp.jpg"))

    def test_status_lists_recent_events(self):
        self.make()
        self.r.start("c", now=0.0)
        events = self.r.status(now=0.0)["events"]
        self.assertEqual([e["type"] for e in events], ["STARTED", "LINE_FOLLOWING"])

    def test_shutdown_leaves_hardware_safe(self):
        self.make()
        self.r.start("c", now=0.0)
        self.run_for(0.1)
        self.hw.close()
        self.assertFalse(self.hw.standby_enabled)
        self.assertEqual((self.hw.left, self.hw.right, self.hw.servo_angle), (0.0, 0.0, None))

    def test_simulated_track_end_to_end(self):
        hw = MockHardware(simulator=TrackSimulator(), images=[])
        t = [0.0]
        r = robot.Robot(hw, healthy, clock=lambda: t[0], background_jobs=False)
        r.start("c", now=0.0)
        modes = set()
        for _ in range(6000):                                  # 60 simulated seconds
            t[0] = round(t[0] + 0.01, 6)
            r.note_activity("c", now=t[0])
            r.step(now=t[0])
            if r.last_line:
                modes.add(r.last_line.mode)
        self.assertIn(r.state, ("LINE_FOLLOWING", "SCANNING_PLANT"))   # never stuck or stopped
        self.assertIn("turn", modes)
        self.assertGreaterEqual(r.scans_done, 3)


class ServerTest(unittest.TestCase):
    """The real socket server + controller_client.py, with a real-time control loop."""

    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix="pr-", dir="/tmp")
        self.path = os.path.join(self.dir, "robot.sock")
        self.hw = MockHardware(images=[])
        # Real-time tests: the scan pace (slow turns, pauses) would only make them slow.
        fast = robot.RobotConfig(servo_speed_deg_s=0.0, pause_before_photo_s=0.0, show_result_s=0.0)
        self.robot = robot.Robot(self.hw, healthy, fast)
        self.server = robot.RobotServer(self.robot, self.path, max_clients=2, log=lambda *_: None).start()
        self.stop = threading.Event()
        self.loop = threading.Thread(target=robot.run_loop, args=(self.robot, self.stop, lambda *_: None))
        self.loop.start()

    def tearDown(self):
        self.stop.set()
        self.loop.join(2)
        self.server.close()
        shutil.rmtree(self.dir, ignore_errors=True)

    def test_socket_permissions(self):
        self.assertEqual(os.stat(self.path).st_mode & 0o777, 0o660)

    def test_status_start_stop(self):
        with ControllerClient(self.path) as client:
            self.assertEqual(client.status()["state"], "IDLE")
            client.start()
            time.sleep(0.1)
            status = client.status()
            self.assertEqual(status["state"], "LINE_FOLLOWING")
            self.assertTrue(status["motors"]["standby"])
            client.stop()
            self.assertEqual(client.status()["state"], "IDLE")
            self.assertFalse(self.hw.moving)

    def test_disconnect_stops_the_robot(self):
        client = ControllerClient(self.path).connect()
        client.start()
        time.sleep(0.05)
        client.close()
        deadline = time.time() + 1
        while self.robot.state != "IDLE" and time.time() < deadline:
            time.sleep(0.01)
        self.assertEqual(self.robot.state, "IDLE")
        self.assertFalse(self.hw.moving)

    def test_one_shot_emergency_stop_and_reset(self):
        with ControllerClient(self.path) as client:
            client.start()
            response = send_emergency_stop(self.path)
            self.assertEqual(response["state"], "EMERGENCY_STOP")
            with self.assertRaises(ControllerCommandError) as error:
                client.start()
            self.assertEqual(error.exception.code, "LATCHED")
            client.reset()
            self.assertEqual(client.status()["state"], "IDLE")

    def test_bad_requests(self):
        with ControllerClient(self.path) as client:
            for line, code in [(b"not json", "INVALID_JSON"), (b"[1]", "INVALID_REQUEST"),
                               (b'{"command":"FLY"}', "UNKNOWN_COMMAND"),
                               (b'{"command":"STOP","speed":1}', "INVALID_REQUEST"),
                               (b'{"command":"START","mode":"DANCE"}', "INVALID_REQUEST")]:
                client._sock.sendall(line + b"\n")
                import json
                reply = json.loads(client._read_line())
                self.assertFalse(reply["ok"], line)
                self.assertEqual(reply["error"]["code"], code, line)
            self.assertEqual(self.robot.state, "IDLE")

    def test_scan_plant_over_the_socket(self):
        with ControllerClient(self.path) as client:
            response = client.command("SCAN_PLANT", side="right")
            self.assertEqual(response["state"], "SCANNING_PLANT")
            for bad in [{}, {"side": "up"}, {"side": "left", "speed": 1}]:
                with self.assertRaises(ControllerCommandError) as error:
                    client.command("SCAN_PLANT", **bad)
                self.assertEqual(error.exception.code, "INVALID_REQUEST", bad)
            deadline = time.time() + 5
            while self.robot.state != "IDLE" and time.time() < deadline:
                time.sleep(0.05)
            self.assertEqual(self.robot.state, "IDLE")
            self.assertEqual(self.hw.captures, 1)
            self.assertFalse(self.hw.moving)

    def test_robot_link_sends_scan_plant(self):
        import robot_link
        link = robot_link.RobotLink(self.path)
        link.start()
        try:
            deadline = time.time() + 2
            while link.snapshot().connection != "connected" and time.time() < deadline:
                time.sleep(0.02)
            outcome = link.command("SCAN_PLANT", side="left")
            self.assertTrue(outcome.ok, outcome)
            self.assertEqual(outcome.state, "SCANNING_PLANT")
            self.assertEqual(link.command("SCAN_PLANT", side="left").code, "BUSY")
        finally:
            link.close()

    def test_too_many_clients_still_accept_emergency_stop(self):
        with ControllerClient(self.path) as a, ControllerClient(self.path) as b:
            a.status()
            b.status()
            with ControllerClient(self.path) as c:
                with self.assertRaises(ControllerCommandError) as error:
                    c.start()
                self.assertEqual(error.exception.code, "TOO_MANY_CLIENTS")
            response = send_emergency_stop(self.path)
            self.assertEqual(response["state"], "EMERGENCY_STOP")

    def test_robot_link_drives_it_unchanged(self):
        import robot_link
        link = robot_link.RobotLink(self.path)
        link.start()
        try:
            deadline = time.time() + 2
            while link.snapshot().connection != "connected" and time.time() < deadline:
                time.sleep(0.02)
            self.assertTrue(link.continue_moving().ok)            # START from IDLE
            time.sleep(0.6)                                      # heartbeat keeps it moving
            self.assertEqual(self.robot.state, "LINE_FOLLOWING")
            self.assertTrue(link.emergency_stop().ok)
            self.assertEqual(self.robot.state, "EMERGENCY_STOP")
        finally:
            link.close()

    def test_refuses_to_start_twice_on_the_same_socket(self):
        with self.assertRaises(RuntimeError):
            robot.RobotServer(self.robot, self.path).start()


class NoGpioImportTest(unittest.TestCase):
    def test_robot_in_mock_mode_never_imports_gpio_libraries(self):
        code = ("import sys; sys.path.insert(0, 'src'); import robot, robot_hw; "
                "bad = [m for m in ('gpiozero', 'RPi', 'lgpio', 'pigpio', 'robot_gpio') if m in sys.modules]; "
                "print(bad); sys.exit(1 if bad else 0)")
        result = subprocess.run([sys.executable, "-c", code], cwd=ROOT, capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    @unittest.skipIf(importlib.util.find_spec("lgpio") is not None, "lgpio is installed here")
    def test_gpio_without_lgpio_fails_cleanly(self):
        data = tempfile.mkdtemp(prefix="pr-data-")
        try:
            result = subprocess.run([sys.executable, "src/robot.py", "--hardware", "gpio", "--inspect", "fake",
                                     "--data-dir", data, "--socket", os.path.join(data, "s.sock")],
                                    cwd=ROOT, capture_output=True, text=True, timeout=60)
        finally:
            shutil.rmtree(data, ignore_errors=True)
        self.assertEqual(result.returncode, 2)
        self.assertIn("lgpio is not installed", result.stderr)


class FakeLgpio:
    """Records what LgpioHardware does to the GPIO lines (no hardware)."""

    def __init__(self, busy=()):
        self.busy = set(busy)
        self.claimed_out = {}
        self.claimed_in = []
        self.levels = {}
        self.pwm = {}
        self.servo = []
        self.reads = {}
        self.freed = []
        self.closed = False
        self.servo_running = False

    def gpiochip_open(self, n):
        return 7

    def gpiochip_close(self, chip):
        self.closed = True

    def gpio_claim_output(self, chip, pin, level):
        if pin in self.busy:
            raise Exception("GPIO busy")
        self.claimed_out[pin] = level
        self.levels[pin] = level

    def gpio_claim_input(self, chip, pin):
        if pin in self.busy:
            raise Exception("GPIO busy")
        self.claimed_in.append(pin)

    def gpio_free(self, chip, pin):
        self.freed.append(pin)

    def gpio_write(self, chip, pin, level):
        self.levels[pin] = level

    def gpio_read(self, chip, pin):
        value = self.reads.get(pin, 1)
        return value() if callable(value) else value

    def tx_pwm(self, chip, pin, freq, duty):
        self.pwm[pin] = (freq, duty)

    def tx_servo(self, chip, pin, pulse, freq=50):
        if pulse == 0 and not self.servo_running:
            raise Exception("'bad PWM micros'")      # what the real lgpio does
        self.servo_running = pulse != 0
        self.servo.append(pulse)


class IrSensorTestModeTest(unittest.TestCase):
    def test_shows_raw_values_and_never_enables_the_motors(self):
        from robot_hw import ir_sensor_test
        fake = FakeLgpio()
        fake.reads = {PINS["IR_S1"]: 0, PINS["IR_S3"]: 0}
        lines = []
        ir_sensor_test(lgpio_module=fake, reads=2, interval_s=0, out=lines.append)
        self.assertEqual(fake.claimed_out, {PINS["STBY"]: 0})          # only STBY, held LOW
        self.assertEqual(fake.levels[PINS["STBY"]], 0)
        self.assertEqual(sorted(fake.claimed_in), sorted(PINS[f"IR_S{i}"] for i in range(1, 6)))
        self.assertIn("S1..S5 raw: 0 1 0 1 1", lines[1])
        self.assertTrue(fake.closed)
        self.assertEqual(sorted(fake.freed), sorted([PINS["STBY"]] + [PINS[f"IR_S{i}"] for i in range(1, 6)]))

    def test_ir_black_high_flips_the_reading(self):
        fake = FakeLgpio()
        fake.reads = {PINS["IR_S3"]: 1}
        for pin in (PINS["IR_S1"], PINS["IR_S2"], PINS["IR_S4"], PINS["IR_S5"]):
            fake.reads[pin] = 0
        hw = LgpioHardware(LgpioConfig(line_active_low=False), lgpio_module=fake)
        try:
            self.assertEqual(hw.read_ir(), (False, False, True, False, False))
        finally:
            hw.close()


class FakeCamera:
    """cv2.VideoCapture stand-in: a list of frame brightness values (None = read fails)."""

    def __init__(self, levels, opened=True):
        import numpy as np
        self.np = np
        self.levels = list(levels)
        self.opened = opened
        self.reads = 0
        self.released = False

    def isOpened(self):
        return self.opened

    def read(self):
        self.reads += 1
        level = self.levels.pop(0) if self.levels else None
        if level is None:
            return False, None
        return True, self.np.full((4, 4, 3), level, dtype=self.np.uint8)

    def release(self):
        self.released = True


class FakeCv2:
    COLOR_BGR2RGB = 4

    def __init__(self, cameras):
        self.cameras = list(cameras)
        self.opened = []

    def VideoCapture(self, index):
        camera = self.cameras.pop(0)
        self.opened.append(camera)
        return camera

    def cvtColor(self, frame, code):
        return frame


class LgpioHardwareTest(unittest.TestCase):
    def make(self, cameras=None, **config):
        self.lg = FakeLgpio()
        self.cv2 = FakeCv2(cameras if cameras is not None else [FakeCamera([], opened=False)])
        sys.modules["cv2"] = self.cv2
        self.addCleanup(self._restore_cv2)
        config.setdefault("camera_settle_s", 0.05)
        return LgpioHardware(LgpioConfig(kick_s=0.0, **config), lgpio_module=self.lg)

    @classmethod
    def setUpClass(cls):
        cls._real_cv2 = sys.modules.get("cv2")

    def _restore_cv2(self):
        if self._real_cv2 is None:
            sys.modules.pop("cv2", None)
        else:
            sys.modules["cv2"] = self._real_cv2

    def test_camera_stays_open_and_waits_for_exposure(self):
        # Startup warm-up reads 5 dark frames and times out; the photo then keeps
        # reading until a frame is bright enough.
        camera = FakeCamera([3] * 5 + [None] * 200)
        hw = self.make(cameras=[camera], camera_warmup_frames=5)
        camera.levels = [5, 10, 17, 25, 60, 120]
        image = hw.capture()
        self.assertEqual(image.getpixel((0, 0)), (60, 60, 60))
        self.assertEqual(len(self.cv2.opened), 1)                 # not reopened per photo
        hw.close()
        self.assertTrue(camera.released)

    def test_camera_is_reopened_once_if_it_stops(self):
        first = FakeCamera([100] * 5)                              # startup ok, then nothing
        second = FakeCamera([100] * 10)                            # warm-up + the photo
        hw = self.make(cameras=[first, second])
        image = hw.capture()
        self.assertEqual(image.getpixel((0, 0)), (100, 100, 100))
        self.assertTrue(first.released)
        self.assertEqual(len(self.cv2.opened), 2)

    def test_camera_failure_raises(self):
        hw = self.make(cameras=[FakeCamera([], opened=False), FakeCamera([], opened=False)])
        with self.assertRaises(RuntimeError):
            hw.capture()

    def test_claims_every_pin_low_and_starts_safe(self):
        hw = self.make()
        self.assertEqual(sorted(self.lg.claimed_out), sorted([25, 12, 23, 24, 13, 27, 22, 4, 17, 26]))
        self.assertTrue(all(level == 0 for level in self.lg.claimed_out.values()))
        self.assertEqual(sorted(self.lg.claimed_in), [5, 6, 16, 18, 19, 20, 21])
        self.assertEqual(next(iter(self.lg.claimed_out)), 25)          # STBY first
        self.assertFalse(hw.standby_enabled)

    def test_busy_pin_releases_everything(self):
        lg = FakeLgpio(busy={5})
        with self.assertRaises(RuntimeError) as error:
            LgpioHardware(LgpioConfig(), lgpio_module=lg)
        self.assertIn("another robot script", str(error.exception))
        self.assertEqual(sorted(lg.freed), sorted(lg.claimed_out))
        self.assertTrue(lg.closed)

    def test_left_polarity_matches_the_script(self):
        hw = self.make()
        hw.set_standby(True)
        hw.set_motors(0.6, 0.6)
        lv = self.lg.levels
        self.assertEqual((lv[24], lv[23]), (1, 0))      # left forward: AIN1 = BCM24 high (script)
        self.assertEqual((lv[27], lv[22]), (1, 0))      # right forward: BIN1 high
        self.assertEqual(self.lg.pwm[12], (5000, 60.0))
        self.assertEqual(self.lg.pwm[13], (5000, 60.0))

    def test_minimum_duty_reverse_and_brake(self):
        hw = self.make()
        hw.set_motors(0.6, 0.6)                          # leave standstill first
        hw.set_motors(0.2, -0.48)
        self.assertEqual(self.lg.pwm[12], (5000, 45.0))  # never below 45 %
        self.assertEqual((self.lg.levels[27], self.lg.levels[22]), (0, 1))
        self.assertEqual(self.lg.pwm[13], (5000, 48.0))
        hw.set_motors(BRAKE, 1.0)
        self.assertEqual((self.lg.levels[24], self.lg.levels[23], self.lg.pwm[12]), (1, 1, (5000, 100)))

    def test_kick_start_from_standstill(self):
        hw = self.make()
        writes = []
        original = self.lg.tx_pwm
        self.lg.tx_pwm = lambda chip, pin, freq, duty: (writes.append((pin, duty)), original(chip, pin, freq, duty))
        hw.set_motors(0.6, BRAKE)
        self.assertEqual(writes[:2], [(12, 80.0), (13, 100)])     # kick the turning wheel, brake stays
        self.assertEqual(self.lg.pwm[12], (5000, 60.0))
        writes.clear()
        hw.set_motors(0.7, BRAKE)                                  # already moving: no kick
        self.assertEqual(writes, [(12, 70.0)])

    def test_stop_now_and_close(self):
        hw = self.make()
        hw.set_standby(True)
        hw.set_motors(1.0, 1.0)
        hw.stop_now()
        self.assertEqual(self.lg.levels[25], 0)
        self.assertEqual((self.lg.pwm[12][1], self.lg.pwm[13][1]), (0, 0))
        self.assertTrue(all(self.lg.levels[p] == 0 for p in (23, 24, 27, 22)))
        hw.set_servo(-90)
        hw.close()
        self.assertEqual(self.lg.servo[-1], 0)                     # servo signal off
        self.assertTrue(self.lg.closed)
        self.assertEqual(sorted(self.lg.freed), sorted(list(self.lg.claimed_out) + self.lg.claimed_in))

    def test_close_without_servo_use_does_not_crash(self):
        hw = self.make()                                           # the Ctrl+C crash seen on the Pi
        hw.close()
        self.assertTrue(self.lg.closed)
        self.assertEqual(self.lg.servo, [])

    def test_servo_off_twice_is_fine(self):
        hw = self.make()
        hw.set_servo(90)
        hw.set_servo(None)
        hw.set_servo(None)
        hw.close()
        self.assertEqual(self.lg.servo, [600, 0])

    def test_close_releases_pins_even_if_stopping_fails(self):
        hw = self.make()
        def broken(*args):
            raise Exception("bus error")
        self.lg.tx_pwm = broken
        hw.close()
        self.assertTrue(self.lg.closed)
        self.assertEqual(len(self.lg.freed), 17)

    def test_servo_pulses_match_the_script(self):
        hw = self.make()
        for angle, pulse in [(-90, 2400), (0, 1500), (90, 600), (-45, 1950), (45, 1050)]:
            hw.set_servo(angle)
            self.assertEqual(self.lg.servo[-1], pulse, angle)
        with self.assertRaises(ValueError):
            hw.set_servo(120)

    def test_ir_active_low(self):
        hw = self.make()
        self.lg.reads.update({5: 1, 6: 0, 16: 0, 20: 1, 21: 1})
        self.assertEqual(hw.read_ir(), (False, True, True, False, False))

    def fake_echo(self, high_for_s, start_after_s=0.0001):
        """ECHO rises after start_after_s and stays high for high_for_s (None = never rises)."""
        clock = [0.0]

        def tick():
            clock[0] += 0.00001
            return clock[0]

        def echo():
            t = clock[0]
            if high_for_s is None:
                return 0
            return 1 if start_after_s <= t < start_after_s + high_for_s else 0

        self.lg.reads[18] = echo
        return tick

    def test_ultrasonic_distance_far_and_fault(self):
        hw = self.make()
        tick = self.fake_echo(0.000583)                            # 10 cm round trip
        self.assertAlmostEqual(hw.read_distance_cm("left", clock=tick), 10.0, delta=0.3)
        tick = self.fake_echo(0.01)                                # longer than ~60 cm
        self.assertEqual(hw.read_distance_cm("left", clock=tick), FAR_CM)
        tick = self.fake_echo(None)                                # no echo at all
        self.assertIsNone(hw.read_distance_cm("left", clock=tick))


if __name__ == "__main__":
    unittest.main()
