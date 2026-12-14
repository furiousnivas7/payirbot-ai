"""
PayirBot - hardware for robot.py: the real Raspberry Pi (lgpio) and a MOCK.

robot.py only talks to hardware through these methods:

    poll(now)                 once per control-loop pass (mock simulator; real: no-op)
    read_ir()                 5 bools, True = that sensor sees the line, S1 = leftmost
    read_distance_cm(side)    "left"/"right": distance in cm; FAR_CM if nothing is in
                              range; None if the sensor did not answer (fault)
    set_motors(left, right)   each -1.0..1.0 (negative = backwards) or BRAKE
    set_standby(enabled)      TB6612 STBY: False = LOW = driver disabled
    stop_now()                motors 0, direction pins LOW, STBY LOW (any thread)
    set_servo(angle)          -90 (full left) .. +90 (full right), or None = signal off
    capture()                 one camera photo as a PIL image
    close()                   stop everything and release the GPIO lines

LgpioHardware is the hand-tested lgpio script's hardware code: 5 kHz motor
PWM, a 45 % minimum duty so the TT motors never stall, an 80 % kick-start
for 45 ms from standstill, TB6612 short brake, the MG945 servo on
600/1500/2400 us, and HC-SR04 timing with short timeouts.
"""

import glob
import math
import os
import random
import threading
import time
from dataclasses import dataclass
from typing import Optional

from PIL import Image

from config import PROJECT_ROOT
from line_follower import BRAKE
from robot_pins import PINS

SIDES = ("left", "right")
FAR_CM = 999.0                 # "nothing within range" (counts as clear, unlike None)


def _check_wheel(value):
    if value != BRAKE and not -1.0 <= value <= 1.0:
        raise ValueError(f"motor speed out of range: {value}")


# ── real hardware ─────────────────────────────────────────────────────────
@dataclass
class LgpioConfig:
    gpiochip: int = 0                    # Raspberry Pi 4: gpiochip0
    motor_pwm_hz: int = 5000             # 5 kHz silent switching
    min_run_duty: float = 45.0           # any non-zero speed runs at least this duty (%)
    kick_duty: float = 80.0              # brief pulse when starting from standstill
    kick_s: float = 0.045
    invert_left: bool = True             # "calibrated left polarity": the script drives AIN1=BCM24, AIN2=BCM23
    invert_right: bool = False
    line_active_low: bool = True         # IR pin reads 0 on black tape
    servo_hz: int = 50
    servo_left_us: int = 2400            # full left (180 deg)
    servo_centre_us: int = 1500          # straight ahead
    servo_right_us: int = 600            # full right (0 deg)
    echo_start_timeout_s: float = 0.010
    echo_max_s: float = 0.0035           # ~60 cm; a longer echo = nothing in range
    camera_index: Optional[int] = None    # None = find the webcam (first /dev/videoN, N < 10, that gives a frame)
    camera_warmup_frames: int = 5        # always read at least this many (flushes stale buffered frames)
    camera_min_brightness: float = 40.0  # keep reading until a frame is this bright (0-255) ...
    camera_settle_s: float = 2.0         # ... or this long has passed (auto-exposure settling)


class LgpioHardware:
    """The real robot. Claims every pin at start-up; fails cleanly if one is busy."""

    def __init__(self, config=None, lgpio_module=None):
        self.config = config or LgpioConfig()
        if lgpio_module is None:
            try:
                import lgpio as lgpio_module          # only imported for the real robot
            except ImportError as error:
                raise RuntimeError("lgpio is not installed (on the Pi: pip install lgpio, "
                                   "or sudo apt install python3-lgpio)") from error
        self.lg = lgpio_module
        self._lock = threading.RLock()
        self.left = self.right = 0.0
        self.standby_enabled = False
        self.servo_angle = None
        self._servo_on = False             # lgpio refuses "servo off" when no servo signal is running
        self._camera = None                # kept open, so auto-exposure stays settled between photos
        self.camera_index = None           # the /dev/videoN in use, once found
        self._camera_lock = threading.Lock()
        self._last = {}                    # pwm pin -> (in1, in2, duty): skip redundant writes
        self._claimed = []
        self.chip = None

        cfg = self.config
        p = PINS
        left = (p["AIN2"], p["AIN1"]) if cfg.invert_left else (p["AIN1"], p["AIN2"])
        right = (p["BIN2"], p["BIN1"]) if cfg.invert_right else (p["BIN1"], p["BIN2"])
        self.channels = {"left": (p["PWMA"],) + left, "right": (p["PWMB"],) + right}
        self.ir_pins = [p[f"IR_S{i}"] for i in range(1, 6)]
        self.ultrasonic = {"left": (p["US_LEFT_TRIG"], p["US_LEFT_ECHO"]),
                           "right": (p["US_RIGHT_TRIG"], p["US_RIGHT_ECHO"])}
        outputs = [p["STBY"], p["PWMA"], p["AIN1"], p["AIN2"], p["PWMB"], p["BIN1"], p["BIN2"], p["SERVO"],
                   p["US_LEFT_TRIG"], p["US_RIGHT_TRIG"]]
        inputs = self.ir_pins + [p["US_LEFT_ECHO"], p["US_RIGHT_ECHO"]]

        self.chip = self.lg.gpiochip_open(cfg.gpiochip)
        try:
            for pin in outputs:                       # STBY first, everything LOW
                self.lg.gpio_claim_output(self.chip, pin, 0)
                self._claimed.append(pin)
            for pin in inputs:
                self.lg.gpio_claim_input(self.chip, pin)
                self._claimed.append(pin)
        except Exception as error:
            self._release()
            raise RuntimeError(f"could not claim GPIO (is another robot script running?): {error}") from error
        try:
            self._open_camera()                       # warm up now, not during the first scan
        except Exception:
            self._camera = None                       # retried at the first capture()

    # ── motors ──
    def _channel(self, side, speed):
        pwm, in1, in2 = self.channels[side]
        cfg = self.config
        if speed == BRAKE:
            state = (1, 1, 100)
        elif speed > 0:
            state = (1, 0, max(cfg.min_run_duty, min(100.0, speed * 100.0)))
        elif speed < 0:
            state = (0, 1, max(cfg.min_run_duty, min(100.0, -speed * 100.0)))
        else:
            state = (0, 0, 0)
        if self._last.get(pwm) == state:
            return                                     # do not restart the PWM cycle
        self._last[pwm] = state
        self.lg.gpio_write(self.chip, in1, state[0])
        self.lg.gpio_write(self.chip, in2, state[1])
        self.lg.tx_pwm(self.chip, pwm, cfg.motor_pwm_hz, state[2])

    def set_motors(self, left, right):
        _check_wheel(left)
        _check_wheel(right)
        if left == 0 and right == 0:
            self.stop_now(keep_standby=True)
            return
        with self._lock:
            from_standstill = self.left in (0, BRAKE) and self.right in (0, BRAKE)
        if from_standstill:
            kick = lambda s: s if s in (0, BRAKE) else math.copysign(self.config.kick_duty / 100.0, s)
            with self._lock:
                self._channel("left", kick(left))
                self._channel("right", kick(right))
                self.left, self.right = left, right
            time.sleep(self.config.kick_s)              # outside the lock: stop_now() is never delayed
            with self._lock:
                if self.left != left or self.right != right:
                    return                              # stopped (or changed) during the kick
        with self._lock:
            self._channel("left", left)
            self._channel("right", right)
            self.left, self.right = left, right

    def set_standby(self, enabled):
        with self._lock:
            self.lg.gpio_write(self.chip, PINS["STBY"], 1 if enabled else 0)
            self.standby_enabled = bool(enabled)

    def stop_now(self, keep_standby=False):
        with self._lock:
            for pwm, in1, in2 in self.channels.values():
                self.lg.tx_pwm(self.chip, pwm, self.config.motor_pwm_hz, 0)
                self.lg.gpio_write(self.chip, in1, 0)
                self.lg.gpio_write(self.chip, in2, 0)
            self._last.clear()
            self.left = self.right = 0.0
            if not keep_standby:
                self.lg.gpio_write(self.chip, PINS["STBY"], 0)
                self.standby_enabled = False

    @property
    def moving(self):
        return self.standby_enabled and any(w not in (0, BRAKE) for w in (self.left, self.right))

    # ── servo ──
    def servo_pulse_us(self, angle):
        cfg = self.config
        if angle <= 0:   # left half: centre -> full left
            return int(round(cfg.servo_centre_us + (cfg.servo_left_us - cfg.servo_centre_us) * (-angle / 90.0)))
        return int(round(cfg.servo_centre_us + (cfg.servo_right_us - cfg.servo_centre_us) * (angle / 90.0)))

    def set_servo(self, angle):
        with self._lock:
            if angle is None:
                # Signal off (no idle buzz). Only when a servo signal is running: lgpio
                # answers "bad PWM micros" otherwise.
                if self._servo_on:
                    try:
                        self.lg.tx_servo(self.chip, PINS["SERVO"], 0)
                    except Exception:
                        self.lg.gpio_write(self.chip, PINS["SERVO"], 0)
                    self._servo_on = False
            else:
                if not -90.0 <= angle <= 90.0:
                    raise ValueError(f"servo angle out of range: {angle}")
                pulse = max(500, min(2500, self.servo_pulse_us(angle)))
                self.lg.tx_servo(self.chip, PINS["SERVO"], pulse, self.config.servo_hz)
                self._servo_on = True
            self.servo_angle = angle

    # ── sensors ──
    def poll(self, now):
        pass

    def read_ir(self):
        raw = [self.lg.gpio_read(self.chip, pin) for pin in self.ir_pins]
        return tuple((value == 0) if self.config.line_active_low else (value == 1) for value in raw)

    def read_distance_cm(self, side, clock=time.perf_counter):
        """HC-SR04: cm, FAR_CM if nothing within ~60 cm, None if the sensor did not answer."""
        trig, echo = self.ultrasonic[side]
        cfg = self.config
        lg, chip = self.lg, self.chip
        lg.gpio_write(chip, trig, 0)
        time.sleep(0.000005)
        lg.gpio_write(chip, trig, 1)
        time.sleep(0.00001)
        lg.gpio_write(chip, trig, 0)

        deadline = clock() + cfg.echo_start_timeout_s
        while lg.gpio_read(chip, echo) == 0:
            if clock() > deadline:
                return None                            # no echo pulse at all: fault / wiring
        start = clock()
        deadline = start + cfg.echo_max_s
        while lg.gpio_read(chip, echo) == 1:
            if clock() > deadline:
                return FAR_CM                          # echo longer than the range we care about
        return (clock() - start) * 34300.0 / 2.0

    # ── camera ──
    def _open_camera(self):
        import cv2
        try:   # OpenCV prints a warning for every device it cannot open: keep the log readable
            cv2.utils.logging.setLogLevel(cv2.utils.logging.LOG_LEVEL_SILENT)
        except AttributeError:
            pass
        for index in self._camera_candidates():
            camera = cv2.VideoCapture(index)
            if camera.isOpened():
                ok, _frame = camera.read()
                if ok:
                    self._camera = camera
                    self.camera_index = index
                    self._read_settled()
                    return
            camera.release()
        if self.config.camera_index is not None:
            raise RuntimeError(f"could not open camera {self.config.camera_index} (/dev/video{self.config.camera_index})")
        raise RuntimeError("no webcam found (no /dev/videoN below 10 gives a picture) - is it plugged in?")

    def _camera_candidates(self):
        """The configured camera, or every /dev/videoN with N < 10 (10+ are the Pi's own codec/ISP devices)."""
        if self.config.camera_index is not None:
            return [self.config.camera_index]
        found = sorted(int(name[len("/dev/video"):]) for name in glob.glob("/dev/video*")
                       if name[len("/dev/video"):].isdigit())
        found = [n for n in found if n < 10]
        if self.camera_index is not None and self.camera_index in found:   # the one that worked before first
            found.remove(self.camera_index)
            found.insert(0, self.camera_index)
        return found or [0]

    def _read_settled(self):
        """
        Flush the frames the driver buffered while nobody was reading, then keep
        reading until auto-exposure gives a bright enough frame (or time is up).
        Returns the last good frame, or None.
        """
        cfg = self.config
        deadline = time.monotonic() + cfg.camera_settle_s
        frame, count = None, 0
        while True:
            ok, current = self._camera.read()
            if ok and current is not None:
                frame, count = current, count + 1
                if count >= cfg.camera_warmup_frames and float(frame.mean()) >= cfg.camera_min_brightness:
                    return frame
            if time.monotonic() > deadline:
                return frame

    def _close_camera(self):
        if self._camera is not None:
            try:
                self._camera.release()
            except Exception:
                pass
            self._camera = None

    def capture(self):
        """One photo. The camera stays open between photos; it is reopened once if it stops working."""
        import cv2
        with self._camera_lock:
            for _ in range(2):
                if self._camera is None:
                    self._open_camera()
                frame = self._read_settled()
                if frame is not None:
                    return Image.fromarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
                self._close_camera()
        raise RuntimeError("could not capture an image from the camera")

    # ── shutdown ──
    def _release(self):
        for pin in self._claimed:
            try:
                self.lg.gpio_free(self.chip, pin)
            except Exception:
                pass
        self._claimed = []
        if self.chip is not None:
            try:
                self.lg.gpiochip_close(self.chip)
            except Exception:
                pass
            self.chip = None

    def close(self):
        """Never raises: every step runs even if an earlier one failed, and the pins are always released."""
        if self.chip is None:
            return
        for step in (self.stop_now, lambda: self.set_servo(None), self._close_camera):
            try:
                step()
            except Exception:
                pass
        self._release()


# ── mock ──────────────────────────────────────────────────────────────────
class MockHardware:
    """
    Records every output; inputs come from attributes the caller sets
    (tests), or from an attached TrackSimulator (the demo).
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
        _check_wheel(left)
        _check_wheel(right)
        with self._lock:
            self.left, self.right = left, right
            self.motor_history.append((left, right))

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
        return self.standby_enabled and any(w not in (0, BRAKE) for w in (self.left, self.right))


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
    A very small 2D model for the demo: a curvy line with a sharp bend, and
    plants beside it every `plant_spacing_cm`, alternating left/right.
    Not physics - just enough to exercise the steering and the plant routine.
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
        left = 0.0 if left == BRAKE else left
        right = 0.0 if right == BRAKE else right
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
            "left": (6.0 + noise) if side == "left" else FAR_CM,
            "right": (6.0 + noise) if side == "right" else FAR_CM,
        }


def ir_sensor_test(gpiochip=0, lgpio_module=None, reads=None, interval_s=0.2, out=print):
    """
    Show the raw IR pin values live (python src/robot.py --ir-test). Nothing moves:
    only STBY (held LOW) and the five IR inputs are claimed. Put each sensor over the
    black line and over the floor, and note which value (0 or 1) means black.
    reads=None runs until Ctrl+C.
    """
    if lgpio_module is None:
        import lgpio as lgpio_module
    lg = lgpio_module
    ir_pins = [PINS[f"IR_S{i}"] for i in range(1, 6)]
    chip = lg.gpiochip_open(gpiochip)
    claimed = []
    try:
        lg.gpio_claim_output(chip, PINS["STBY"], 0)          # motor driver off
        claimed.append(PINS["STBY"])
        for pin in ir_pins:
            lg.gpio_claim_input(chip, pin)
            claimed.append(pin)
        out("Raw IR pins S1..S5 (Ctrl+C to stop). Move each sensor over the black line and over the floor.")
        count = 0
        while reads is None or count < reads:
            raw = [lg.gpio_read(chip, pin) for pin in ir_pins]
            out("S1..S5 raw: " + " ".join(str(v) for v in raw)
                + f"   (the code reads 0 = black now: {' '.join('●' if v == 0 else '○' for v in raw)})")
            count += 1
            if reads is None or count < reads:
                time.sleep(interval_s)
    except KeyboardInterrupt:
        pass
    finally:
        for pin in claimed:
            try:
                lg.gpio_free(chip, pin)
            except Exception:
                pass
        lg.gpiochip_close(chip)
