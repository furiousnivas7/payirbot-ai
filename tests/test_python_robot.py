"""
Tests for the Python robot: pin map, PD line follower, plant trigger,
robot.py state machine and its socket server. Mock hardware only - no GPIO.

Run:
    python3 -m unittest discover -s tests -v
"""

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
from line_follower import LineFollower, LineFollowerConfig  # noqa: E402
from plant_trigger import PlantTriggerConfig, SideTrigger  # noqa: E402
from robot_hw import MockHardware, TrackSimulator  # noqa: E402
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
    def setUp(self):
        self.cfg = LineFollowerConfig(kp=0.1, kd=0.0, base_speed=0.4, max_speed=0.6,
                                      pivot_threshold=1.5, pivot_speed=0.5, search_speed=0.3, lost_timeout_s=1.0)
        self.f = LineFollower(self.cfg)

    def test_centred_line_drives_straight(self):
        c = self.f.update(CENTRE, 0.0)
        self.assertEqual((c.mode, c.position, c.left, c.right), ("follow", 0.0, 0.4, 0.4))

    def test_line_slightly_left_turns_left(self):
        c = self.f.update((False, True, True, False, False), 0.0)   # position -0.5
        self.assertEqual(c.position, -0.5)
        self.assertLess(c.left, c.right)
        self.assertAlmostEqual(c.left, 0.35)
        self.assertAlmostEqual(c.right, 0.45)

    def test_line_right_turns_right(self):
        c = self.f.update((False, False, False, True, False), 0.0)
        self.assertGreater(c.left, c.right)

    def test_sharp_left_is_a_fast_pivot(self):
        for sensors in [(True, False, False, False, False), (True, True, False, False, False)]:
            c = self.f.update(sensors, 0.0)
            self.assertEqual((c.mode, c.left, c.right), ("pivot", -0.5, 0.5))

    def test_sharp_right_is_a_fast_pivot(self):
        c = self.f.update((False, False, False, False, True), 0.0)
        self.assertEqual((c.mode, c.left, c.right), ("pivot", 0.5, -0.5))

    def test_derivative_term(self):
        f = LineFollower(LineFollowerConfig(kp=0.0, kd=0.1, base_speed=0.4, max_speed=0.6))
        f.update(CENTRE, 0.0)
        c = f.update((False, False, False, True, False), 0.1)   # moved +1 in 0.1 s -> d = 10
        self.assertAlmostEqual(c.left, 0.6)                       # 0.4 + 1.0, clamped to max
        self.assertAlmostEqual(c.right, 0.0)                      # 0.4 - 1.0, clamped to 0

    def test_speeds_are_clamped(self):
        f = LineFollower(LineFollowerConfig(kp=5.0, kd=0.0, base_speed=0.4, max_speed=0.6, pivot_threshold=2.0))
        c = f.update((False, False, False, True, False), 0.0)
        self.assertEqual((c.left, c.right), (0.6, 0.0))

    def test_all_sensors_on_drives_straight(self):
        c = self.f.update((True,) * 5, 0.0)
        self.assertEqual((c.mode, c.position), ("follow", 0.0))

    def test_never_seen_line_does_not_move(self):
        c = self.f.update((False,) * 5, 0.0)
        self.assertEqual((c.mode, c.left, c.right), ("lost", 0.0, 0.0))

    def test_lost_line_searches_toward_last_side_then_stops(self):
        self.f.update((False, True, False, False, False), 0.0)      # line was left
        c = self.f.update((False,) * 5, 0.5)
        self.assertEqual((c.mode, c.left, c.right), ("search", -0.3, 0.3))
        self.assertEqual(self.f.update((False,) * 5, 1.0).mode, "search")    # exactly the timeout
        c = self.f.update((False,) * 5, 1.001)
        self.assertEqual((c.mode, c.left, c.right), ("lost", 0.0, 0.0))

    def test_reacquire_has_no_derivative_kick(self):
        f = LineFollower(LineFollowerConfig(kp=0.0, kd=1.0, base_speed=0.4, max_speed=0.6))
        f.update((False, True, False, False, False), 0.0)
        f.update((False,) * 5, 0.1)
        c = f.update((False, False, False, True, False), 0.2)
        self.assertEqual((c.left, c.right), (0.4, 0.4))

    def test_invalid_config_is_rejected(self):
        for bad in [dict(base_speed=1.5), dict(kp=-1), dict(base_speed=0.7, max_speed=0.6),
                    dict(weights=(1, 2, 3)), dict(pivot_threshold=0), dict(pivot_speed=0.9, max_speed=0.6)]:
            with self.assertRaises(ValueError, msg=bad):
                LineFollower(LineFollowerConfig(**bad))
        with self.assertRaises(ValueError):
            self.f.update((True, False), 0.0)


class PlantTriggerTest(unittest.TestCase):
    def setUp(self):
        self.t = SideTrigger(PlantTriggerConfig(trigger_cm=10, min_cm=2, required_hits=3, rearm_cm=15,
                                                required_clear=3))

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

    def test_invalid_config(self):
        for bad in [dict(rearm_cm=10), dict(min_cm=0), dict(required_hits=0), dict(min_cm=12)]:
            with self.assertRaises(ValueError, msg=bad):
                SideTrigger(PlantTriggerConfig(**bad))


class RobotTest(unittest.TestCase):
    """Deterministic: explicit times, camera/model run inline."""

    def make(self, inspect=healthy, **config):
        self.hw = MockHardware(images=[])
        self.hw.ir = CENTRE
        self.hw.distances = {"left": 50.0, "right": 50.0}
        cfg = robot.RobotConfig(servo_settle_s=0.5, ultrasonic_interval_s=0.05, **config)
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
        self.assertEqual((self.hw.left, self.hw.right), (0.35, 0.35))

    def scan_side(self, side, angle):
        self.make()
        self.r.start("c", now=0.0)
        self.run_for(0.1)
        self.hw.distances[side] = 6.0
        self.run_for(0.2)                                  # 3 readings at 0.05 s
        self.assertEqual(self.r.state, "SCANNING_PLANT")
        self.assertFalse(self.hw.moving)
        self.assertEqual(self.hw.servo_angle, angle)
        self.assertEqual(self.hw.captures, 0)              # not before the servo settled
        self.run_for(0.5)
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
        self.make()
        self.r.start("c", now=0.0)
        self.hw.distances["left"] = 6.0
        self.run_for(5.0)                                  # the plant stays beside the robot
        self.assertEqual(self.hw.captures, 1)
        self.assertEqual(self.r.state, "LINE_FOLLOWING")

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

    def test_camera_failure_is_a_latched_error(self):
        self.make()
        self.hw.capture_error = RuntimeError("camera unplugged")
        self.r.start("c", now=0.0)
        self.hw.distances["left"] = 6.0
        self.run_for(1.5)
        self.assertEqual(self.r.state, "ERROR")
        self.assertFalse(self.hw.moving)
        self.assertIn("camera unplugged", self.r.reason)
        self.assertFalse(self.r.start("c", now=self.t).ok)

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

    def test_line_lost_stops_after_timeout_and_resume_continues(self):
        self.make()
        self.r.start("c", now=0.0)
        self.hw.ir = (False, True, False, False, False)
        self.run_for(0.1)
        self.hw.ir = (False,) * 5
        self.run_for(0.5)
        self.assertEqual(self.r.state, "LINE_FOLLOWING")       # still searching
        self.assertEqual((self.hw.left, self.hw.right), (-0.35, 0.35))
        self.run_for(0.6)
        self.assertEqual(self.r.state, "LINE_LOST")
        self.assertFalse(self.hw.moving)
        self.hw.ir = CENTRE
        self.assertTrue(self.r.resume("c", now=self.t).ok)
        self.run_for(0.1)
        self.assertTrue(self.hw.moving)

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
        self.assertEqual(r.state, "LINE_FOLLOWING")
        self.assertIn("pivot", modes)
        self.assertGreaterEqual(r.scans_done, 3)


class ServerTest(unittest.TestCase):
    """The real socket server + controller_client.py, with a real-time control loop."""

    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix="pr-", dir="/tmp")
        self.path = os.path.join(self.dir, "robot.sock")
        self.hw = MockHardware(images=[])
        self.robot = robot.Robot(self.hw, healthy)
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

    def test_gpio_hardware_is_refused_for_now(self):
        result = subprocess.run([sys.executable, "src/robot.py", "--hardware", "gpio"], cwd=ROOT,
                                capture_output=True, text=True, timeout=60)
        self.assertEqual(result.returncode, 2)
        self.assertIn("not written yet", result.stderr)


if __name__ == "__main__":
    unittest.main()
