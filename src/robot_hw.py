"""
PayirBot - hardware interface for robot.py, and a MOCK implementation.

robot.py only talks to hardware through the methods below, so the whole
robot runs on a Mac with MockHardware (no GPIO, nothing moves):

    poll(now)                 called once per control-loop pass (the mock
                              simulator advances here; real hardware: no-op)
    read_ir()                 5 bools, True = that sensor sees the line
                              (polarity already applied), S1 = leftmost
    read_distance_cm(side)    "left"/"right": latest distance in cm, or None
                              if the reading is invalid (timeout, no echo)
    set_motors(left, right)   -1.0..1.0 each (negative = backwards)
    set_standby(enabled)      TB6612 STBY: False = LOW = driver disabled
    set_servo(angle)          -90..+90 degrees, or None = stop the signal
    capture()                 one camera photo as a PIL image
    close()                   motors 0, STBY LOW, servo signal off

The real Raspberry Pi implementation (gpiozero) is NOT written yet: it waits
for the electrical checks (ECHO voltage dividers, IR output voltage, STBY
pull-down) and the Pi diagnostics.
"""

import glob
import math
import os
import random
import threading

from PIL import Image

from config import PROJECT_ROOT

SIDES = ("left", "right")


class MockHardware:
    """
    Records every output; inputs come from attributes the caller sets
    (tests), or from an attached TrackSimulator (the Mac demo).
    """

    def __init__(self, simulator=None, images=None):
        self.ir = (False, False, True, False, False)
        self.distances = {"left": 100.0, "right": 100.0}
        self.left = 0.0
        self.right = 0.0
        self.standby_enabled = False      # STBY LOW at start
        self.servo_angle = None           # signal off at start
        self.servo_history = []
        self.motor_history = []
        self.captures = 0
        self.closed = False
        self.capture_error = None         # tests: an Exception to raise from capture()
        self.simulator = simulator
        self._images = images
        self._lock = threading.Lock()     # the stall watchdog may call stop_now() from another thread

    def poll(self, now):
        if self.simulator is not None:
            with self._lock:
                left, right = (self.left, self.right) if self.standby_enabled else (0.0, 0.0)
            self.simulator.advance(now, left, right)
            self.ir = self.simulator.ir()
            self.distances = self.simulator.distances()

    def read_ir(self):
        return tuple(self.ir)

    def read_distance_cm(self, side):
        if side not in SIDES:
            raise ValueError(side)
        return self.distances[side]

    def set_motors(self, left, right):
        if not (-1.0 <= left <= 1.0 and -1.0 <= right <= 1.0):
            raise ValueError(f"motor speed out of range: {left}, {right}")
        with self._lock:
            self.left, self.right = float(left), float(right)
            self.motor_history.append((self.left, self.right))

    def set_standby(self, enabled):
        with self._lock:
            self.standby_enabled = bool(enabled)

    def stop_now(self):
        """Motors 0 and STBY LOW. Safe to call from any thread."""
        with self._lock:
            self.left = self.right = 0.0
            self.standby_enabled = False

    def set_servo(self, angle):
        if angle is not None and not -90.0 <= angle <= 90.0:
            raise ValueError(f"servo angle out of range: {angle}")
        self.servo_angle = angle
        self.servo_history.append(angle)

    def capture(self):
        if self.capture_error is not None:
            raise self.capture_error
        self.captures += 1
        return sample_leaf_image(self._images)

    def close(self):
        self.stop_now()
        self.servo_angle = None
        self.closed = True

    @property
    def moving(self):
        return self.standby_enabled and (self.left != 0.0 or self.right != 0.0)


def sample_leaf_image(paths=None):
    """A test-set leaf photo if the dataset is present, otherwise a synthetic leaf."""
    if paths is None:
        paths = glob.glob(os.path.join(PROJECT_ROOT, "data", "processed", "test", "*", "*.jpg"))[:2000]
    if paths:
        image = Image.open(random.choice(paths))
        image.load()
        return image.convert("RGB")
    rng = random.Random()
    image = Image.new("RGB", (224, 224))
    image.putdata([(rng.randint(20, 90), rng.randint(110, 200), rng.randint(20, 80)) for _ in range(224 * 224)])
    return image


class TrackSimulator:
    """
    A very small 2D model for the Mac demo: a curvy line with a sharp bend,
    and plants beside it every `plant_spacing_cm`, alternating left/right.
    Not physics - just enough to exercise the PD, the pivot and the plant
    routine end to end.
    """

    SENSOR_SPACING_CM = 1.5
    LINE_WIDTH_CM = 2.0
    FULL_SPEED_CM_S = 30.0
    TURN_CM_S = 12.0           # line drift caused by (left - right) = 1

    def __init__(self, plant_spacing_cm=80.0, plant_length_cm=12.0, seed=1):
        self.s = 0.0           # distance travelled along the line (cm)
        self.line_x = 0.0      # line position relative to the robot centre (cm, + = right)
        self.plant_spacing_cm = plant_spacing_cm
        self.plant_length_cm = plant_length_cm
        self._last = None
        self._rng = random.Random(seed)

    def curve(self):
        # Gentle S-bends, plus a sharp bend every 300 cm.
        sharp = 1.6 if 150 <= self.s % 300 < 165 else 0.0
        return 0.25 * math.sin(2 * math.pi * self.s / 200.0) + sharp

    def advance(self, now, left, right):
        if self._last is None:
            self._last = now
            return
        dt = max(0.0, min(0.1, now - self._last))
        self._last = now
        forward = max(0.0, (left + right) / 2.0) * self.FULL_SPEED_CM_S
        self.s += forward * dt
        self.line_x += self.curve() * forward * dt * 0.3 - (left - right) * self.TURN_CM_S * dt

    def ir(self):
        readings = []
        for i in range(5):
            x = (i - 2) * self.SENSOR_SPACING_CM
            readings.append(abs(x - self.line_x) <= self.LINE_WIDTH_CM / 2.0)
        return tuple(readings)

    def plant_side(self):
        if self.s < self.plant_spacing_cm:
            return None
        index, offset = divmod(self.s, self.plant_spacing_cm)
        if offset > self.plant_length_cm:
            return None
        return "left" if int(index) % 2 else "right"

    def distances(self):
        side = self.plant_side()
        noise = self._rng.uniform(-0.5, 0.5)
        return {
            "left": (6.0 + noise) if side == "left" else 80.0 + noise,
            "right": (6.0 + noise) if side == "right" else 80.0 + noise,
        }
