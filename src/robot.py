"""
PayirBot - the Python robot program. It is the ONLY program that touches the
robot hardware (motors, IR, ultrasonic, servo, camera).

    python3 src/robot.py --hardware mock --simulate      # demo, nothing moves
    python3 src/robot.py --hardware gpio                 # the real robot (lgpio)

Flow:
  IDLE --START--> LINE_FOLLOWING
     PD line following on the 5 IR sensors (line_follower.py), fast pivot
     turns at sharp corners.
     Left or right ultrasonic < 10 cm three readings in a row = a plant
     (plant_trigger.py):
  SCANNING_PLANT
     motors stop -> servo to -90 (left) / +90 (right) -> settle -> photo ->
     quality check + TFLite model -> saved to SQLite (the dashboard shows it)
     -> servo back to 0 -> LINE_FOLLOWING again.
     A plant on each side: left first, then right.
  LINE_LOST       no line for longer than lost_grace_s (after the follower's
                  own search); RESUME continues.
  EMERGENCY_STOP  latched; only RESET (-> IDLE) clears it.
  ERROR           latched (camera/model failure, control loop stall, a
                  hardware exception); only RESET clears it.

Safety:
  - Starts in IDLE with motors 0 and STBY LOW; never moves until START.
  - STBY goes HIGH only while driving; every stop sets it LOW again.
  - The client that sent START/RESUME must keep talking (STATUS every 0.5 s
    is what the dashboard does). Silent for client_timeout_s, or
    disconnected -> the robot stops (IDLE). Nothing restarts it by itself.
  - A watchdog thread stops the motors if the control loop stalls.
  - Ctrl+C / SIGTERM: motors 0, STBY LOW, servo signal off.
  - There is NO forward obstacle sensor: the robot will not stop for things
    in front of it. Keep EMERGENCY STOP within reach.

The dashboard talks to this program over a local Unix socket, one JSON
object per line - the same protocol as the earlier C++ controller, so
controller_client.py and robot_link.py work unchanged:
  STATUS, DIAGNOSTICS, START {"mode":"LINE_FOLLOW"}, STOP, RESUME,
  EMERGENCY_STOP, RESET
plus one robot.py command (the C++ controller does not have it):
  SCAN_PLANT {"side":"left"|"right"|"centre"}  the dashboard's SCAN PLANT
     button: stop, turn the camera, photo, inspect, then go back to what the
     robot was doing (IDLE stays IDLE - a manual scan never starts driving).
"""

import argparse
import collections
import itertools
import json
import math
import os
import signal
import socket
import stat
import sys
import threading
import time
from dataclasses import dataclass, field
from typing import Optional

import leaf_check
from inspection import InspectionResult
from line_follower import BRAKE, LineFollower, LineFollowerConfig
from plant_trigger import PlantTriggerConfig, SideTrigger

PROTOCOL_VERSION = 1
CAMERA_PROBLEM = "Camera problem"
READY_STEPS = 10       # LINE_LOST: the line steadily under the sensors this many steps -> IDLE (ready)
MOVING_STATES = ("LINE_FOLLOWING", "SCANNING_PLANT")
LATCHED_STATES = ("EMERGENCY_STOP", "ERROR")
COMMANDS = ("STATUS", "DIAGNOSTICS", "START", "STOP", "RESUME", "EMERGENCY_STOP", "RESET", "SCAN_PLANT")
SCAN_SIDES = ("left", "right", "centre")
SCAN_FROM_STATES = ("IDLE", "LINE_FOLLOWING", "LINE_LOST")
MAX_LINE_BYTES = 4096


@dataclass
class RobotConfig:
    loop_hz: float = 100.0
    ultrasonic_interval_s: float = 0.02    # one reading this often, left and right in turn
    lost_grace_s: float = 0.3              # line gone this long (after the search) -> LINE_LOST
    # All five IR sensors on "black" this long -> stop (IDLE). Lifted off the
    # floor, nothing reflects and every sensor reads black, which would
    # otherwise look like "line in the centre, drive on". A cross line is
    # passed in well under this time; a black start box (all five on black)
    # is driven off within it too. 0 = off.
    all_black_stop_s: float = 1.0
    # Print "IR=[..] | Err=.. | L=.. R=.." this often while following (like the
    # old test script), to see what the line follower does. 0 = off.
    line_log_s: float = 0.0
    # LINE_LOST: carry on by itself once the line is seen again under the sensors
    # for this many control steps in a row (like the old test script: "line
    # detected -> moving"). 0 = stay stopped until START. Only ever while the
    # dashboard that started the robot is still connected.
    auto_resume_steps: int = 3
    servo_left_deg: float = -90.0
    servo_right_deg: float = 90.0
    servo_centre_deg: float = 0.0
    servo_settle_s: float = 0.65           # MG945 travel + camera shake
    # Scan pace (so people can follow it): the camera turns at this speed
    # (0 = jump straight there), waits before the photo, and the result stays
    # on the dashboard this long before the camera turns back.
    servo_speed_deg_s: float = 60.0        # 90 deg in 1.5 s
    pause_before_photo_s: float = 1.0
    show_result_s: float = 3.0
    scan_attempts: int = 3                 # photos per plant if unusable / uncertain
    client_timeout_s: float = 2.0
    stall_timeout_s: float = 0.25
    line: LineFollowerConfig = field(default_factory=LineFollowerConfig)
    plant: PlantTriggerConfig = field(default_factory=PlantTriggerConfig)

    def validate(self):
        if self.loop_hz <= 0 or self.ultrasonic_interval_s <= 0 or self.lost_grace_s < 0 or self.all_black_stop_s < 0:
            raise ValueError("loop_hz and ultrasonic_interval_s must be > 0")
        if self.auto_resume_steps < 0:
            raise ValueError("auto_resume_steps must be >= 0")
        for name in ("servo_left_deg", "servo_right_deg", "servo_centre_deg"):
            if not -90.0 <= getattr(self, name) <= 90.0:
                raise ValueError(f"{name} must be within -90..90")
        if min(self.servo_speed_deg_s, self.pause_before_photo_s, self.show_result_s) < 0:
            raise ValueError("servo_speed_deg_s, pause_before_photo_s and show_result_s must be >= 0")
        if self.servo_settle_s < 0 or self.scan_attempts < 1:
            raise ValueError("servo_settle_s must be >= 0 and scan_attempts >= 1")
        if self.client_timeout_s <= 0 or self.stall_timeout_s <= 0:
            raise ValueError("client_timeout_s and stall_timeout_s must be > 0")
        self.line.validate()
        self.plant.validate()
        return self


@dataclass
class CommandResult:
    ok: bool
    state: str
    message: str = ""
    code: str = ""


class _Job:
    """capture + inspect, in a background thread (or inline for tests)."""

    def __init__(self, work, background):
        self.done = False
        self.result = None
        self.error = None
        if background:
            self._thread = threading.Thread(target=self._run, args=(work,), daemon=True, name="plant-scan")
            self._thread.start()
        else:
            self._run(work)

    def _run(self, work):
        try:
            self.result = work()
        except Exception as error:   # reported by the control loop
            self.error = error
        finally:
            self.done = True


class Robot:
    def __init__(self, hw, inspect, config=None, clock=time.monotonic, background_jobs=True, log=None,
                 photo_path=None):
        """
        hw          a robot_hw-style hardware object (MockHardware on a Mac)
        inspect     inspect(image) -> inspection.InspectionResult (saves to the DB)
        photo_path  where every photo taken is saved (latest one only; also the
                    unusable ones), so the dashboard can show what the camera saw
        """
        self.photo_path = photo_path
        self.latest_photo = None
        self.hw = hw
        self.inspect = inspect
        self.config = (config or RobotConfig()).validate()
        self.clock = clock
        self.background_jobs = background_jobs
        self._log = log or (lambda message: None)
        self._lock = threading.RLock()

        self.follower = LineFollower(self.config.line)
        self.triggers = {"left": SideTrigger(self.config.plant), "right": SideTrigger(self.config.plant)}
        self.state = "IDLE"
        self.reason = "started; waiting for START"
        self.pending = collections.deque()      # sides waiting to be scanned
        self.scan = None                        # the scan in progress (dict)
        self.job = None                         # the camera/model job (may outlive a stop)
        self.controller = None                  # client id that may keep the robot moving
        self.activity = {}                      # client id -> last request time
        self.last_line = None
        self.live_ir = None                     # IR read while stopped (status shows it live)
        self.last_distances = {"left": None, "right": None}
        self.last_us_sample = None
        self.next_us_side = 0                   # left and right sensors take turns (no crosstalk)
        self.lost_since = None
        self.all_black_since = None
        self.last_line_log = None
        self.line_seen_steps = 0
        self.servo_off_at = None                # camera centred after a cut-short scan: signal off then
        self.last_result = None
        self.scans_done = 0
        self.events = collections.deque(maxlen=30)
        self.last_step = None
        self.stalled = False

        self.hw.stop_now()                      # motors 0, STBY LOW
        self._event("STARTED", "IDLE, motors off (STBY LOW); waiting for START")

    # ── helpers ─────────────────────────────────────────────────────────
    def _now(self, now):
        return self.clock() if now is None else now

    def _event(self, kind, detail):
        self.events.append({"at": time.time(), "type": kind, "detail": detail})
        self._log(f"[{kind}] {detail}")

    def _drive(self, left, right):
        if not self.hw.standby_enabled:
            self.hw.set_standby(True)
        self.hw.set_motors(left, right)

    def _halt(self, state, reason):
        """Stop the motors (STBY LOW) and enter `state`. Never moves anything."""
        try:
            self.hw.stop_now()
        finally:
            if self.scan is not None:
                # Scan cut short: turn the camera back to the centre (its signal
                # is switched off once it has had time to get there, in step()).
                try:
                    self.hw.set_servo(self.config.servo_centre_deg)
                    self.servo_off_at = self._now(None) + self.config.servo_settle_s
                except Exception:
                    try:
                        self.hw.set_servo(None)
                    except Exception:
                        pass
            self.scan = None
            self.pending.clear()
            if state not in MOVING_STATES and state != "LINE_LOST":
                self.controller = None      # LINE_LOST keeps it: it may carry on by itself
            self.state = state
            self.reason = reason
            self._event(state, reason)

    def _result(self, ok, message="", code=""):
        return CommandResult(ok, self.state, message, code)

    # ── commands (called by the socket server) ──────────────────────────
    def note_activity(self, client, now=None):
        with self._lock:
            self.activity[client] = self._now(now)

    def client_disconnected(self, client):
        with self._lock:
            self.activity.pop(client, None)
            if client == self.controller and self.state in MOVING_STATES:
                self._halt("IDLE", "the controlling client disconnected; robot stopped")
            elif client == self.controller and self.state == "LINE_LOST":
                self.controller = None      # nobody watching: it will not carry on by itself

    def start(self, client=None, now=None):
        with self._lock:
            if self.state in LATCHED_STATES:
                return self._result(False, f"{self.state} is latched; RESET first", "LATCHED")
            if self.state != "IDLE":
                return self._result(False, f"START is only valid in IDLE (now {self.state})", "INVALID_STATE")
            return self._go(client, now, "START")

    def resume(self, client=None, now=None):
        with self._lock:
            if self.state in LATCHED_STATES:
                return self._result(False, f"{self.state} is latched; RESET first", "LATCHED")
            if self.state != "LINE_LOST":
                return self._result(False, f"RESUME is only valid in LINE_LOST (now {self.state})", "INVALID_STATE")
            return self._go(client, now, "RESUME")

    def _go(self, client, now, command):
        now = self._now(now)
        self.lost_since = None
        self.all_black_since = None
        self.controller = client
        if client is not None:
            self.activity[client] = now
        self.follower.reset()
        self.state = "LINE_FOLLOWING"
        self.reason = f"{command} by client {client}"
        self._event("LINE_FOLLOWING", self.reason)
        return self._result(True, "line following")

    def scan_plant(self, side, client=None, now=None):
        """Manual scan (dashboard SCAN PLANT). Returns to the state it was in."""
        with self._lock:
            if side not in SCAN_SIDES:
                return self._result(False, f"side must be one of {', '.join(SCAN_SIDES)}", "INVALID_REQUEST")
            if self.state in LATCHED_STATES:
                return self._result(False, f"{self.state} is latched; RESET first", "LATCHED")
            if self.state not in SCAN_FROM_STATES:
                return self._result(False, f"cannot scan now ({self.state}); wait for the current scan",
                                    "BUSY")
            self._begin_scan(side, self._now(now), then=self.state, manual=True)
            return self._result(True, f"scanning the {side} side")

    def stop(self, client=None):
        with self._lock:
            if self.state in LATCHED_STATES:
                self.hw.stop_now()
                return self._result(True, f"already stopped ({self.state})")
            self._halt("IDLE", f"STOP by client {client}")
            return self._result(True, "stopped")

    def emergency_stop(self, client=None):
        # The hardware stop comes first and does not wait for the robot lock.
        self.hw.stop_now()
        with self._lock:
            self._halt("EMERGENCY_STOP", f"EMERGENCY_STOP by client {client}")
            return self._result(True, "emergency stop latched; RESET required")

    def reset(self, client=None):
        with self._lock:
            if self.state not in LATCHED_STATES:
                return self._result(True, f"nothing to reset ({self.state})")
            self.stalled = False
            self._halt("IDLE", f"RESET by client {client}; waiting for START")
            return self._result(True, "reset to IDLE; robot stays stopped until START")

    # ── control loop ────────────────────────────────────────────────────
    def step(self, now=None):
        with self._lock:
            now = self._now(now)
            self.last_step = now
            if self.stalled and self.state not in LATCHED_STATES:
                self._halt("ERROR", "the control loop stalled; the watchdog stopped the motors")
            self.hw.poll(now)
            if self.servo_off_at is not None and now >= self.servo_off_at and self.scan is None:
                self.servo_off_at = None
                self.hw.set_servo(None)

            if self.state in MOVING_STATES and self.controller is not None:
                last = self.activity.get(self.controller)
                if last is None or now - last > self.config.client_timeout_s:
                    self._halt("IDLE", f"no request from the controlling client for "
                                       f"> {self.config.client_timeout_s:.1f} s; robot stopped")
                    return

            self._sample_ultrasonic(now)
            if self.state not in ("LINE_FOLLOWING", "SCANNING_PLANT"):
                self.live_ir = tuple(bool(s) for s in self.hw.read_ir())   # shown live while stopped
            if self.state == "LINE_LOST":
                self._maybe_auto_resume(now)
            if self.state == "LINE_FOLLOWING":
                if self.pending:
                    self._begin_scan(self.pending.popleft(), now)
                    return
                ir = tuple(bool(s) for s in self.hw.read_ir())
                if self._all_black_too_long(ir, now):
                    self.last_line = None
                    self._halt("IDLE", "all 5 IR sensors see black (robot lifted?); "
                                       "stopped - put it on the line and press START")
                    return
                command = self.follower.update(ir, now)
                self.last_line = command
                self._line_log(command, now)
                if command.mode == "lost":
                    # Stop at once; give up only if the line stays gone (a flicker is not the end).
                    self.hw.set_motors(0.0, 0.0)
                    if self.lost_since is None:
                        self.lost_since = now
                    elif now - self.lost_since > self.config.lost_grace_s:
                        self._halt("LINE_LOST", "no black line under the sensors; stopped - "
                                                "moves on by itself when it sees the line again")
                    return
                self.lost_since = None
                self._drive(command.left, command.right)
            elif self.state == "SCANNING_PLANT":
                self._advance_scan(now)

    def _line_log(self, command, now):
        every = self.config.line_log_s
        if every <= 0 or (self.last_line_log is not None and now - self.last_line_log < every):
            return
        self.last_line_log = now
        wheel = lambda w: "BRK" if w == BRAKE else f"{w * 100:.0f}"
        error = "  -  " if command.position is None else f"{command.position:+.2f}"
        self._log(f"IR={[int(s) for s in command.sensors]} | Err={error} | "
                  f"L={wheel(command.left)} R={wheel(command.right)} | {command.mode}")

    def _all_black_too_long(self, ir, now):
        limit = self.config.all_black_stop_s
        if limit <= 0 or not all(ir):
            self.all_black_since = None
            return False
        if self.all_black_since is None:
            self.all_black_since = now
        return now - self.all_black_since > limit

    def _maybe_auto_resume(self, now):
        """
        LINE_LOST and the line is steadily back under the sensors (the robot was
        put back on the track): with auto_resume_steps > 0 and the dashboard still
        there, carry on; otherwise become IDLE - "ready, press START" - without moving.
        """
        if self.live_ir is not None and any(self.live_ir):
            self.line_seen_steps += 1
        else:
            self.line_seen_steps = 0
        steps = self.config.auto_resume_steps
        last = self.activity.get(self.controller) if self.controller is not None else None
        may_drive = steps > 0 and last is not None and now - last <= self.config.client_timeout_s
        if not may_drive:
            if self.line_seen_steps >= READY_STEPS:
                self.line_seen_steps = 0
                self._halt("IDLE", "on the line again - ready, press START")
            return
        if self.line_seen_steps >= steps:
            self.line_seen_steps = 0
            self.lost_since = None; self.all_black_since = None
            self.follower.reset()
            self.state = "LINE_FOLLOWING"
            self.reason = "line found again; line following"
            self._event("LINE_FOLLOWING", self.reason)

    def _sample_ultrasonic(self, now):
        if self.last_us_sample is not None and now - self.last_us_sample < self.config.ultrasonic_interval_s:
            return
        self.last_us_sample = now
        side = ("left", "right")[self.next_us_side]
        self.next_us_side ^= 1
        distance = self.hw.read_distance_cm(side)
        self.last_distances[side] = distance
        driving = self.state == "LINE_FOLLOWING" or (
            self.scan is not None and self.scan["then"] == "LINE_FOLLOWING")
        if driving and self.triggers[side].update(distance, now):
            scanning = self.scan["side"] if self.scan else None
            if side not in self.pending and side != scanning:
                self.pending.append(side)
                self._event("PLANT_DETECTED", f"{side} side, {distance:.1f} cm")

    def _begin_scan(self, side, now, then="LINE_FOLLOWING", manual=False):
        """then: the state to return to afterwards (automatic scans: LINE_FOLLOWING)."""
        self.hw.stop_now()
        angle = {"left": self.config.servo_left_deg, "right": self.config.servo_right_deg,
                 "centre": self.config.servo_centre_deg}[side]
        self.scan = {"side": side, "phase": "turning", "target": angle, "attempt": 0,
                     "angle": self.config.servo_centre_deg, "swept_at": now, "sent": None,
                     "then": then, "manual": manual}
        self._sweep(now)
        self.state = "SCANNING_PLANT"
        self.reason = (f"{'manual scan' if manual else 'plant'} on the {side}; "
                       f"camera turned to {angle:+.0f} deg")
        self._event("SCANNING_PLANT", self.reason)

    def _sweep(self, now):
        """Move the camera toward scan["target"] at servo_speed_deg_s. True once it is there."""
        scan = self.scan
        target, angle = scan["target"], scan["angle"]
        speed = self.config.servo_speed_deg_s
        if speed <= 0:
            angle = target
        else:
            step = speed * max(0.0, now - scan["swept_at"])
            angle = target if abs(target - angle) <= step else angle + math.copysign(step, target - angle)
        scan["angle"], scan["swept_at"] = angle, now
        # Send at most every ~2 degrees (and always the final angle): fewer, cleaner servo updates.
        if scan["sent"] != angle and (scan["sent"] is None or angle == target or abs(angle - scan["sent"]) >= 2.0):
            self.hw.set_servo(angle)
            scan["sent"] = angle
        return angle == target

    def _start_job(self):
        self.scan["attempt"] += 1
        side, attempt = self.scan["side"], self.scan["attempt"]
        self.job = _Job(lambda: self._photo_and_inspect(side, attempt), self.background_jobs)
        self.scan["job"] = self.job
        self.scan["phase"] = "inspecting"

    def _photo_and_inspect(self, side, attempt):
        """Runs in the scan job: take the photo, keep a copy for the dashboard, inspect it."""
        image = self.hw.capture()
        if self.photo_path:
            try:
                tmp = self.photo_path + ".tmp.jpg"
                image.convert("RGB").save(tmp)
                os.replace(tmp, self.photo_path)        # the dashboard never sees a half-written file
                self.latest_photo = {"path": self.photo_path, "at": time.time(), "side": side, "attempt": attempt}
            except OSError as error:
                self._log(f"[PHOTO] could not save the latest photo: {error}")
        return self.inspect(image)

    def _advance_scan(self, now):
        scan = self.scan
        if scan["phase"] == "turning":
            if self._sweep(now):
                scan["phase"] = "holding"
                scan["until"] = now + self.config.servo_settle_s + self.config.pause_before_photo_s
        elif scan["phase"] == "holding":
            # Camera steady, then the photo - once any older job has finished
            # (the camera and the model are never used twice at once).
            if now >= scan["until"] and (self.job is None or self.job.done):
                self.hw.set_servo(None)          # signal off: no jitter during the photo
                self._start_job()
        elif scan["phase"] == "inspecting":
            job = scan["job"]
            if not job.done:
                return
            if job.error is not None:
                # A camera (or model) failure is not a robot fault: retake, and if it
                # keeps failing, report it and carry on - no RESET needed.
                result = InspectionResult("", 0.0, accepted=False,
                                          rejected_reason=f"{CAMERA_PROBLEM}: {job.error}")
            else:
                result = job.result
            camera_problem = (result.rejected_reason or "").startswith(CAMERA_PROBLEM)
            if not camera_problem:   # a camera problem is only logged: the dashboard keeps the last plant
                self.last_result = {"side": scan["side"], "manual": scan["manual"], "at": time.time(),
                                    "attempt": scan["attempt"],
                                    "accepted": result.accepted, "disease": result.disease_name,
                                    "label": result.label, "confidence": result.confidence,
                                    "plant_number": result.plant_number,
                                    "rejected_reason": result.rejected_reason, "repeat_of": result.repeat_of}
            if result.accepted:
                self.scans_done += 1
                again = " (same photo as before: past result)" if result.repeat_of else ""
                self._event("PLANT_INSPECTED", f"plant {result.plant_number} ({scan['side']}): "
                                               f"{result.disease_name} {result.confidence * 100:.0f}%{again}")
            elif scan["attempt"] < self.config.scan_attempts:
                why = result.rejected_reason or f"uncertain ({result.confidence * 100:.0f}%)"
                self._event("RETAKE", f"{scan['side']} photo {scan['attempt']}: {why}")
                self._start_job()
                return
            elif (result.rejected_reason or "").startswith(CAMERA_PROBLEM):
                self._event("CAMERA_PROBLEM", f"{scan['side']} side: {result.rejected_reason}; moving on")
            elif leaf_check.is_not_plant(result.rejected_reason):
                self._event("NOT_A_PLANT", f"{scan['side']} side: {result.rejected_reason}; moving on")
            else:
                self._event("PLANT_NOT_INSPECTED", f"{scan['side']} side: no usable result after "
                                                   f"{scan['attempt']} photos; moving on")
            scan["phase"] = "showing"               # leave the result on screen for a moment
            scan["until"] = now + self.config.show_result_s
        elif scan["phase"] == "showing":
            if now >= scan["until"]:
                scan.update(phase="returning", target=self.config.servo_centre_deg, swept_at=now, sent=None)
                self._sweep(now)
        elif scan["phase"] == "returning":
            if self._sweep(now):
                scan["phase"] = "centering"
                scan["until"] = now + self.config.servo_settle_s
        elif scan["phase"] == "centering":
            if now < scan["until"]:
                return
            self.hw.set_servo(None)
            then = scan["then"]
            self.scan = None
            if scan["side"] in self.triggers and not scan["manual"]:
                self.triggers[scan["side"]].start_cooldown(now)
            if then == "LINE_FOLLOWING":
                if self.pending:
                    self._begin_scan(self.pending.popleft(), now)
                    return
                self.follower.resume(now)        # keep the line side: search if it moved
                self.lost_since = None; self.all_black_since = None
                self.reason = "plant scan finished; line following"
            else:
                self.reason = f"manual scan finished; back to {then}"
            self.state = then
            self._event(then, self.reason)

    def watchdog_check(self, now):
        """Called from the watchdog thread. Stops the motors without the robot lock."""
        last = self.last_step
        if last is not None and now - last > self.config.stall_timeout_s and not self.stalled:
            self.hw.stop_now()
            self.stalled = True
            self._log(f"[WATCHDOG] control loop silent for {now - last:.2f} s; motors stopped")

    # ── status ──────────────────────────────────────────────────────────
    def _line_status(self, line):
        """The line follower's last command while driving; the live IR while stopped."""
        if self.state in ("LINE_FOLLOWING", "SCANNING_PLANT") or self.live_ir is None:
            return None if line is None else {"mode": line.mode, "position": line.position,
                                              "sensors": list(line.sensors)}
        return {"mode": "on the line" if any(self.live_ir) else "no line", "position": None,
                "sensors": list(self.live_ir)}

    def status(self, now=None):
        with self._lock:
            now = self._now(now)
            hw = self.hw
            line = self.last_line
            return {
                "protocolVersion": PROTOCOL_VERSION,
                "robot": "python",
                "state": self.state,
                "stateReason": self.reason,
                "movementPermitted": self.state not in LATCHED_STATES,
                "motors": {
                    "leftSpeed": _speed(getattr(hw, "left", 0.0)),
                    "rightSpeed": _speed(getattr(hw, "right", 0.0)),
                    "leftBrake": getattr(hw, "left", 0.0) == BRAKE,
                    "rightBrake": getattr(hw, "right", 0.0) == BRAKE,
                    "standby": bool(getattr(hw, "standby_enabled", False)),
                    "powerLocked": not getattr(hw, "standby_enabled", False),
                },
                "line": self._line_status(line),
                "plant": {
                    "triggerCm": self.config.plant.trigger_cm,
                    "leftCm": self.last_distances["left"],
                    "rightCm": self.last_distances["right"],
                    "leftArmed": self.triggers["left"].armed,
                    "rightArmed": self.triggers["right"].armed,
                    "scanning": None if self.scan is None else {"side": self.scan["side"],
                                                                "manual": self.scan["manual"],
                                                                "phase": self.scan["phase"],
                                                                "attempt": self.scan["attempt"]},
                    "pending": list(self.pending),
                    "scansDone": self.scans_done,
                    "lastResult": self.last_result,
                },
                "servoAngle": getattr(hw, "servo_angle", None),
                "controllingClient": self.controller,
                "loopAgeMs": None if self.last_step is None else int((now - self.last_step) * 1000),
                "latestPhoto": self.latest_photo,
                "dataDir": os.path.dirname(self.photo_path) if self.photo_path else None,
                "events": list(self.events)[-10:],
            }

    def diagnostics(self, now=None):
        with self._lock:
            return {"status": self.status(now), "config": _config_dict(self.config),
                    "recentEvents": list(self.events)}


def _speed(value):
    return 0.0 if value == BRAKE else float(value)


def _config_dict(config):
    from dataclasses import asdict
    return asdict(config)


# ── watchdog + loop ─────────────────────────────────────────────────────
def run_loop(robot, stop_event, log=print):
    """Run the control loop until stop_event is set. Exceptions stop the robot (ERROR)."""
    period = 1.0 / robot.config.loop_hz

    def watchdog():
        while not stop_event.wait(robot.config.stall_timeout_s / 2):
            robot.watchdog_check(robot.clock())

    threading.Thread(target=watchdog, daemon=True, name="loop-watchdog").start()
    next_tick = time.monotonic()
    while not stop_event.is_set():
        try:
            robot.step()
        except Exception as error:
            log(f"[ERROR] control loop: {error!r}")
            with robot._lock:
                robot._halt("ERROR", f"control loop exception: {error}")
        next_tick += period
        delay = next_tick - time.monotonic()
        if delay > 0:
            stop_event.wait(delay)
        else:
            next_tick = time.monotonic()


# ── Unix socket server (same JSON protocol as the C++ controller) ──────
class RobotServer:
    def __init__(self, robot, path, max_clients=4, log=print):
        self.robot = robot
        self.path = path
        self.max_clients = max_clients
        self._log = log
        self._ids = itertools.count(1)
        self._clients = {}
        self._clients_lock = threading.Lock()
        self._sock = None
        self._closing = threading.Event()

    def start(self):
        if os.path.exists(self.path):
            probe = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            probe.settimeout(0.5)
            try:
                probe.connect(self.path)
                raise RuntimeError(f"another robot/controller is already listening on {self.path}")
            except OSError:
                os.unlink(self.path)        # stale socket file from a crash
            finally:
                probe.close()
        os.makedirs(os.path.dirname(self.path) or ".", exist_ok=True)
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        old_umask = os.umask(0o117)         # socket created as 0660
        try:
            sock.bind(self.path)
        finally:
            os.umask(old_umask)
        os.chmod(self.path, stat.S_IRUSR | stat.S_IWUSR | stat.S_IRGRP | stat.S_IWGRP)
        sock.listen(8)
        sock.settimeout(0.2)
        self._sock = sock
        threading.Thread(target=self._accept_loop, daemon=True, name="robot-server").start()
        return self

    def close(self):
        self._closing.set()
        if self._sock is not None:
            self._sock.close()
        with self._clients_lock:
            conns = list(self._clients.values())
        for conn in conns:
            try:
                conn.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            conn.close()
        try:
            os.unlink(self.path)
        except FileNotFoundError:
            pass

    def _accept_loop(self):
        while not self._closing.is_set():
            try:
                conn, _ = self._sock.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            client = next(self._ids)
            with self._clients_lock:
                restricted = len(self._clients) >= self.max_clients
                if not restricted:
                    self._clients[client] = conn
            threading.Thread(target=self._serve, args=(conn, client, restricted), daemon=True,
                             name=f"robot-client-{client}").start()

    def _serve(self, conn, client, restricted):
        buffer = b""
        try:
            conn.settimeout(None)
            while not self._closing.is_set():
                chunk = conn.recv(4096)
                if not chunk:
                    return
                buffer += chunk
                while b"\n" in buffer:
                    line, buffer = buffer.split(b"\n", 1)
                    reply = self.handle_line(line, client, restricted)
                    conn.sendall(reply.encode() + b"\n")
                    if restricted:
                        return
                if len(buffer) > MAX_LINE_BYTES:
                    conn.sendall(json.dumps(_error(None, None, self.robot.state, "INVALID_REQUEST",
                                                   "line too long")).encode() + b"\n")
                    return
        except OSError:
            return
        finally:
            with self._clients_lock:
                self._clients.pop(client, None)
            conn.close()
            if not restricted:
                self.robot.client_disconnected(client)

    def handle_line(self, line, client, restricted=False):
        try:
            message = json.loads(line.decode("utf-8"))
        except (UnicodeDecodeError, ValueError):
            return json.dumps(_error(None, None, self.robot.state, "INVALID_JSON", "request is not valid JSON"))
        if not isinstance(message, dict):
            return json.dumps(_error(None, None, self.robot.state, "INVALID_REQUEST", "request must be a JSON object"))
        request_id = message.get("id")
        if request_id is not None and (isinstance(request_id, bool) or not isinstance(request_id, (str, int))):
            return json.dumps(_error(None, None, self.robot.state, "INVALID_REQUEST", "id must be a string or integer"))
        command = message.get("command")
        if not isinstance(command, str):
            return json.dumps(_error(request_id, None, self.robot.state, "INVALID_REQUEST", "missing \"command\""))
        if command not in COMMANDS:
            return json.dumps(_error(request_id, command, self.robot.state, "UNKNOWN_COMMAND",
                                     f"unknown command \"{command}\""))
        allowed = {"START": {"mode"}, "SCAN_PLANT": {"side"}}.get(command, set())
        extra = set(message) - {"command", "id"} - allowed
        if extra:
            return json.dumps(_error(request_id, command, self.robot.state, "INVALID_REQUEST",
                                     f"unexpected field(s): {', '.join(sorted(extra))}"))
        if command == "START" and message.get("mode", "LINE_FOLLOW") != "LINE_FOLLOW":
            return json.dumps(_error(request_id, command, self.robot.state, "INVALID_REQUEST",
                                     "mode must be \"LINE_FOLLOW\""))
        if command == "SCAN_PLANT" and message.get("side") not in SCAN_SIDES:
            return json.dumps(_error(request_id, command, self.robot.state, "INVALID_REQUEST",
                                     f"side must be one of {', '.join(SCAN_SIDES)}"))
        if restricted and command not in ("EMERGENCY_STOP", "STOP"):
            return json.dumps(_error(request_id, command, self.robot.state, "TOO_MANY_CLIENTS",
                                     "too many clients; only STOP and EMERGENCY_STOP are accepted"))

        robot = self.robot
        if not restricted:
            robot.note_activity(client)
        if command == "STATUS" or command == "DIAGNOSTICS":
            result = CommandResult(True, robot.state, "ok")
        elif command == "START":
            result = robot.start(client)
        elif command == "STOP":
            result = robot.stop(client)
        elif command == "RESUME":
            result = robot.resume(client)
        elif command == "EMERGENCY_STOP":
            result = robot.emergency_stop(client)
        elif command == "SCAN_PLANT":
            result = robot.scan_plant(message["side"], client)
        else:
            result = robot.reset(client)

        if not result.ok:
            return json.dumps(_error(request_id, command, result.state, result.code, result.message))
        response = {"ok": True}
        if request_id is not None:
            response["id"] = request_id
        response.update({"command": command, "state": result.state, "message": result.message})
        if command == "STATUS":
            response["status"] = robot.status()
        elif command == "DIAGNOSTICS":
            response["diagnostics"] = robot.diagnostics()
        return json.dumps(response, default=str)


def _error(request_id, command, state, code, message):
    response = {"ok": False}
    if request_id is not None:
        response["id"] = request_id
    if command is not None:
        response["command"] = command
    if state:
        response["state"] = state
    response["error"] = {"code": code, "message": message}
    return response


# ── program ─────────────────────────────────────────────────────────────
def make_inspector(mode, data_dir, log=print):
    """inspect(image) -> InspectionResult; saves accepted results to data_dir."""
    import db
    from config import MIN_CONFIDENCE, TFLITE_MODEL_PATH
    from inspection import check_image_quality, record_inspection

    db_path = os.path.join(data_dir, "payirbot.db")
    images_dir = os.path.join(data_dir, "captured_images")
    db.init_db(db_path, images_dir)

    if mode == "model":
        import plant_model
        interpreter = plant_model.load_interpreter(TFLITE_MODEL_PATH)
        predict = lambda image: plant_model.predict(interpreter, image)
    else:   # "fake": no model, for quick demos
        predict = lambda image: ("Tomato___healthy", 0.95)
    log(f"inspection: {'TFLite model' if mode == 'model' else 'fake (always healthy)'}; results saved to {db_path}")

    def inspect(image):
        # 1. a usable photo (not dark / blank), 2. a plant leaf in it,
        # 3. not a photo we already have, 4. the model.
        # The leaf check goes first: a dark wooden post is "not a plant", not "too dark".
        quality = check_image_quality(image)
        not_plant = leaf_check.leaf_problem(image)
        if not_plant:
            if quality:
                not_plant += f" (also: {quality})"
            return InspectionResult("", 0.0, accepted=False, rejected_reason=not_plant)
        if quality:
            return InspectionResult("", 0.0, accepted=False, rejected_reason=quality)
        fingerprint = leaf_check.image_hash(image)
        past = db.find_same_photo(fingerprint, leaf_check.SAME_PHOTO_MAX_BITS, db_path)
        if past:
            plant_number, disease, confidence, _path, _when = past
            return InspectionResult(disease, confidence, accepted=True, disease_name=disease,
                                    is_healthy="healthy" in disease.lower(), plant_number=plant_number,
                                    repeat_of=plant_number)
        result = record_inspection(image, predict, MIN_CONFIDENCE, images_dir,
                                   lambda: db.get_next_plant_number(db_path),
                                   lambda *row: db.save_inspection(*row, db_path=db_path))
        if result.accepted:
            db.set_image_hash(result.plant_number, fingerprint, db_path)
        return result
    return inspect


def main(argv=None):
    import config
    import db
    from robot_hw import LgpioConfig, LgpioHardware, MockHardware, TrackSimulator

    parser = argparse.ArgumentParser(description="PayirBot Python robot (owns all robot hardware).")
    parser.add_argument("--hardware", choices=("mock", "gpio"), default="mock",
                        help="mock: fake pins, nothing moves (default). gpio: the real robot (lgpio).")
    parser.add_argument("--gpiochip", type=int, default=0, help="gpio only: GPIO chip number (Pi 4: 0)")
    parser.add_argument("--ir-black", choices=("low", "high"), default="low",
                        help="gpio only: the IR pin value on the black line (low = 0, the default; "
                             "use high if the dashboard shows no line while the robot is on it)")
    parser.add_argument("--line-log", action="store_true",
                        help="print IR / error / wheel speeds every 0.3 s while following the line")
    parser.add_argument("--ir-test", action="store_true",
                        help="show the raw IR sensor values live and exit (nothing moves)")
    parser.add_argument("--camera", type=int, default=None,
                        help="gpio only: webcam number N of /dev/videoN (default: find it)")
    parser.add_argument("--simulate", action="store_true", help="mock only: a simulated track with plants")
    parser.add_argument("--socket", default=config.CONTROLLER_SOCKET_PATH, help="Unix socket for the dashboard")
    parser.add_argument("--inspect", choices=("model", "fake"), default="model",
                        help="model: the real TFLite model (default). fake: always 'healthy', no TensorFlow needed.")
    parser.add_argument("--data-dir", default=None,
                        help="where results are saved (default: dashboard_data, or dashboard_data/mock "
                             "in mock mode)")
    args = parser.parse_args(argv)

    if args.ir_test:
        from robot_hw import ir_sensor_test
        try:
            ir_sensor_test(args.gpiochip)
        except Exception as error:
            print(f"IR test failed: {error} (stop robot.py first: it holds the pins)", file=sys.stderr)
            return 2
        return 0

    if args.hardware == "gpio" and args.simulate:
        print("--simulate only works with --hardware mock.", file=sys.stderr)
        return 2
    if config.ROBOT_BACKEND == "legacy_esp32":
        print("PAYIRBOT_ROBOT_BACKEND=legacy_esp32: the old ESP32 tools own the pins; refusing to start.",
              file=sys.stderr)
        return 2

    default_dir = db.DATA_DIR if args.hardware == "gpio" else os.path.join(db.DATA_DIR, "mock")
    data_dir = args.data_dir or os.environ.get("PAYIRBOT_DATA_DIR") or default_dir
    inspect = make_inspector(args.inspect, data_dir)      # load the model before claiming GPIO
    if args.hardware == "gpio":
        try:
            hw = LgpioHardware(LgpioConfig(gpiochip=args.gpiochip, camera_index=args.camera,
                                           camera_warmup_frames=config.CAMERA_WARMUP_FRAMES,
                                           line_active_low=(args.ir_black == "low")))
        except RuntimeError as error:
            print(f"Cannot start the real robot: {error}", file=sys.stderr)
            return 2
    else:
        hw = MockHardware(simulator=TrackSimulator() if args.simulate else None)
    if args.hardware == "gpio":
        print(f"IR sensors: the black line reads {args.ir_black.upper()} "
              f"({'0' if args.ir_black == 'low' else '1'}); if the dashboard shows no line while the robot "
              f"is on it, restart with --ir-black {'high' if args.ir_black == 'low' else 'low'}")
        if hw.camera_index is not None:
            print(f"camera: webcam /dev/video{hw.camera_index}")
        else:
            print("camera: NO WEBCAM FOUND - plants will be reported as camera problems. "
                  "Check it is plugged in (ls /dev/video*), or pass --camera N.")
    config = RobotConfig(line_log_s=0.3 if args.line_log else 0.0)
    robot = Robot(hw, inspect, config, log=print, photo_path=os.path.join(data_dir, "latest_photo.jpg"))
    try:
        server = RobotServer(robot, args.socket).start()
    except Exception:
        hw.close()
        raise
    print(f"PayirBot robot ({args.hardware}{', simulated track' if args.simulate else ''}) listening on "
          f"{args.socket}. IDLE - motors off until START. Ctrl+C to quit.")

    stop_event = threading.Event()
    # Handle Ctrl+C ourselves: a process started in the background can inherit
    # an ignored SIGINT, and then KeyboardInterrupt would never arrive.
    signal.signal(signal.SIGTERM, lambda *_: stop_event.set())
    signal.signal(signal.SIGINT, lambda *_: stop_event.set())
    signal.signal(signal.SIGHUP, lambda *_: stop_event.set())     # SSH session closed
    try:
        run_loop(robot, stop_event)
    except KeyboardInterrupt:
        pass
    finally:
        stop_event.set()
        try:
            robot.emergency_stop("shutdown")
        finally:
            server.close()
            hw.close()
        print("Stopped: motors 0, STBY LOW, servo signal off" +
              (", GPIO released." if args.hardware == "gpio" else "."))
    return 0


if __name__ == "__main__":
    sys.exit(main())
