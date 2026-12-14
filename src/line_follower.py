"""
PayirBot - line following on the 5-sensor IR array (no hardware imports).

The steering is the logic from the hand-tested lgpio script, made testable:

  error = weighted average of the active sensors (S1..S5 = -2 -1 0 +1 +2;
          negative = line to the left)

  1. Sharp corner: the line reaches S1 (or S5) on one side only -> commit to
     a turn that way and HOLD it until the line is back at the centre.
  2. |error| >= turn_assist_error (line under S2/S4 or further out) ->
     outer wheel forward at turn_speed, inner wheel BRAKED (or reversed if
     turn_inner_reverse > 0). The rover turns around its inner side.
  3. Otherwise PD:  correction = kp * error + kd * d(error)/dt
       raw = base_speed +/- correction
       raw < pivot_below      -> that wheel reverses at pivot_speed
       raw < min_run          -> that wheel stops (would stall anyway)
       else                   -> min(max_speed, raw)
  4. Line lost: if it was seen off-centre within last_side_memory_s, keep
     turning that way for up to lost_search_timeout_s. If it vanished while
     centred (a thin line can sit between two sensors), keep driving straight
     for up to gap_forward_s (mode "gap") - it shows up again on the next
     sensor. Otherwise (end of the line, or never seen) -> mode "lost": the
     robot stops.

Speeds are motor duty in percent (0-100), the same numbers as the script.
LineCommand.left/right are fractions -1.0..1.0, or BRAKE.
"""

from dataclasses import dataclass, field
from typing import Optional, Sequence, Tuple, Union

BRAKE = "brake"            # TB6612 short brake for one wheel (IN1 = IN2 = 1)

Wheel = Union[float, str]


@dataclass
class LineFollowerConfig:
    weights: Tuple[float, ...] = (-2.0, -1.0, 0.0, 1.0, 2.0)
    kp: float = 22.0                    # % duty per unit of error
    kd: float = 0.0                     # % duty per (error / s); raise slowly (0.1, 0.2...) if it wobbles
    base_speed: float = 60.0            # cruise duty %
    max_speed: float = 85.0             # cap while cruising / gentle steering
    min_run: float = 45.0               # below this a TT motor stalls -> wheel stops
    pivot_below: float = 25.0           # below this the wheel reverses
    pivot_speed: float = 48.0           # reverse duty for that wheel
    turn_speed: float = 100.0           # outer wheel duty on sharp turns / search (may exceed max_speed)
    turn_assist_error: float = 1.0      # |error| at or above this -> brake-turn (99 = off)
    turn_inner_reverse: float = 0.0     # 0 = inner wheel brakes; > 0 = inner wheel reverses at this duty
    last_side_memory_s: float = 0.25
    lost_search_timeout_s: float = 2.0
    gap_forward_s: float = 0.3          # line vanished while centred: drive straight this long (0 = off)
    min_dt_s: float = 0.005             # floor for dt so the D term cannot spike

    def validate(self):
        if len(self.weights) != 5:
            raise ValueError("weights must have 5 values (S1..S5)")
        for name in ("kp", "kd", "last_side_memory_s", "lost_search_timeout_s", "turn_inner_reverse",
                     "gap_forward_s"):
            if getattr(self, name) < 0:
                raise ValueError(f"{name} must be >= 0")
        for name in ("base_speed", "max_speed", "min_run", "pivot_below", "pivot_speed", "turn_speed",
                     "turn_inner_reverse"):
            value = getattr(self, name)
            if not 0.0 <= value <= 100.0:
                raise ValueError(f"{name} must be between 0 and 100 (% duty), got {value}")
        if not self.pivot_below <= self.min_run <= self.base_speed <= self.max_speed:
            raise ValueError("need pivot_below <= min_run <= base_speed <= max_speed")
        if self.turn_assist_error <= 0 or self.min_dt_s <= 0:
            raise ValueError("turn_assist_error and min_dt_s must be > 0")
        return self


@dataclass
class LineCommand:
    left: Wheel                        # -1.0..1.0, or BRAKE
    right: Wheel
    mode: str                          # follow | turn | sharp_turn | search | gap | lost
    position: Optional[float] = None   # error; None when no sensor sees the line
    sensors: Tuple[bool, ...] = field(default_factory=tuple)


def _fraction(percent):
    return BRAKE if percent == BRAKE else percent / 100.0


class LineFollower:
    def __init__(self, config: Optional[LineFollowerConfig] = None):
        self.config = (config or LineFollowerConfig()).validate()
        self.reset()

    def reset(self):
        """Forget the past (call when the robot starts or resumes)."""
        self._prev_error = None
        self._prev_t = 0.0
        self._last_side = 0            # -1 line last seen left, +1 right, 0 unknown
        self._last_side_time = None
        self._lost_since = None
        self._turn_dir = 0             # committed sharp turn: -1 left, +1 right
        self._last_seen = None         # when any sensor last saw the line

    def resume(self, now):
        """
        Continue after a pause (a plant scan): forget the old speeds, but keep
        which side the line was last seen on, so that if it is not under the
        sensors now the robot searches that way instead of giving up.
        """
        self._prev_error = None
        self._lost_since = None
        if self._last_side != 0:
            self._last_side_time = now

    def _command(self, left_pct, right_pct, mode, error, sensors):
        return LineCommand(_fraction(left_pct), _fraction(right_pct), mode, error, sensors)

    def turn_cmds(self, direction):
        """(left, right) % for a forward turn. direction +1 = right, -1 = left."""
        cfg = self.config
        inner = -cfg.turn_inner_reverse if cfg.turn_inner_reverse > 0 else BRAKE
        return (cfg.turn_speed, inner) if direction > 0 else (inner, cfg.turn_speed)

    def wheel_speeds(self, error, d_term=0.0):
        """PD steering (%), with the stall/pivot rules of the script."""
        cfg = self.config
        correction = cfg.kp * error + cfg.kd * d_term

        def wheel(raw):
            if raw < cfg.pivot_below:
                return -cfg.pivot_speed
            if raw < cfg.min_run:
                return 0.0
            return min(cfg.max_speed, raw)

        return wheel(cfg.base_speed + correction), wheel(cfg.base_speed - correction)

    def update(self, sensors: Sequence[bool], now: float) -> LineCommand:
        cfg = self.config
        sensors = tuple(bool(s) for s in sensors)
        if len(sensors) != 5:
            raise ValueError(f"expected 5 IR readings, got {len(sensors)}")

        active = sum(sensors)
        if active == 0:
            return self._no_line(now, sensors)
        self._lost_since = None
        self._last_seen = now

        error = sum(w for w, on in zip(cfg.weights, sensors) if on) / active
        if error != 0:
            self._last_side = 1 if error > 0 else -1
            self._last_side_time = now

        # 1. Sharp corner: outer sensor on one side only -> hold the turn until centred.
        if self._turn_dir == 0:
            if sensors[4] and not sensors[0]:
                self._turn_dir = 1
            elif sensors[0] and not sensors[4]:
                self._turn_dir = -1
        if self._turn_dir != 0:
            if self._turn_dir * error <= 0:
                self._turn_dir = 0                    # centred (or crossed): normal following
            else:
                self._last_side = self._turn_dir
                self._last_side_time = now
                self._prev_error = None
                return self._command(*self.turn_cmds(self._turn_dir), "sharp_turn", error, sensors)

        # 3. PD term
        if self._prev_error is None:
            d_term = 0.0
        else:
            d_term = (error - self._prev_error) / max(now - self._prev_t, cfg.min_dt_s)
        self._prev_error, self._prev_t = error, now

        # 2. Turn assist
        if abs(error) >= cfg.turn_assist_error:
            return self._command(*self.turn_cmds(1 if error > 0 else -1), "turn", error, sensors)
        return self._command(*self.wheel_speeds(error, d_term), "follow", error, sensors)

    def _no_line(self, now, sensors):
        cfg = self.config
        self._prev_error = None
        recently_off_centre = (self._last_side != 0 and self._last_side_time is not None
                               and now - self._last_side_time <= cfg.last_side_memory_s)
        if self._lost_since is None and recently_off_centre:
            self._lost_since = now
        if self._lost_since is not None:
            if now - self._lost_since <= cfg.lost_search_timeout_s:
                return self._command(*self.turn_cmds(self._last_side), "search", None, sensors)
            # Search gave up.
            self._lost_since = None
            self._last_side = 0
            self._turn_dir = 0
        elif self._last_seen is not None and now - self._last_seen <= cfg.gap_forward_s:
            # Vanished while centred: a thin line between two sensors. Keep going straight.
            return self._command(cfg.base_speed, cfg.base_speed, "gap", None, sensors)
        return LineCommand(0.0, 0.0, "lost", None, sensors)
