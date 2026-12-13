"""
PayirBot - PD line following on a 5-sensor IR array (no hardware imports).

Position = average weight of the sensors that see the line
(weights -2 -1 0 +1 +2 for S1..S5, S1 = leftmost; 0 = centred, negative =
line to the left).

    correction = Kp * position + Kd * d(position)/dt
    left  = base + correction
    right = base - correction

Sharp turns: when |position| >= pivot_threshold (by default only S1, or S1+S2,
sees the line - and the same on the right) the robot pivots: the inner side
runs backwards and the outer side forwards at pivot_speed. Much faster than
a PD curve.

Line lost: the robot keeps turning toward where it last saw the line for up
to lost_timeout_s, then stops (mode "lost"). If it never saw the line, it
does not move.

All five sensors on (a crossing or a wide marker) gives position 0, so the
robot drives straight across it.

Gains and speeds are settings to tune on the real track, not proven values:
start slow, raise kp until it follows curves, then raise kd until it stops
wobbling.
"""

from dataclasses import dataclass, field
from typing import Optional, Sequence, Tuple


@dataclass
class LineFollowerConfig:
    weights: Tuple[float, ...] = (-2.0, -1.0, 0.0, 1.0, 2.0)
    kp: float = 0.15
    kd: float = 0.02
    base_speed: float = 0.35         # 0..1 motor duty
    max_speed: float = 0.6
    pivot_threshold: float = 1.5     # |position| at or above this -> pivot turn
    pivot_speed: float = 0.5
    search_speed: float = 0.35
    lost_timeout_s: float = 1.0

    def validate(self):
        if len(self.weights) != 5:
            raise ValueError("weights must have 5 values (S1..S5)")
        for name in ("kp", "kd", "lost_timeout_s"):
            if getattr(self, name) < 0:
                raise ValueError(f"{name} must be >= 0")
        for name in ("base_speed", "max_speed", "pivot_speed", "search_speed"):
            value = getattr(self, name)
            if not 0.0 <= value <= 1.0:
                raise ValueError(f"{name} must be between 0 and 1, got {value}")
        if self.base_speed > self.max_speed:
            raise ValueError("base_speed must not exceed max_speed")
        if self.pivot_speed > self.max_speed or self.search_speed > self.max_speed:
            raise ValueError("pivot_speed and search_speed must not exceed max_speed")
        if self.pivot_threshold <= 0:
            raise ValueError("pivot_threshold must be > 0")
        return self


@dataclass
class LineCommand:
    left: float
    right: float
    mode: str                         # follow | pivot | search | lost
    position: Optional[float] = None  # None when no sensor sees the line
    sensors: Tuple[bool, ...] = field(default_factory=tuple)


def _clamp(value, low, high):
    return max(low, min(high, value))


class LineFollower:
    def __init__(self, config: Optional[LineFollowerConfig] = None):
        self.config = (config or LineFollowerConfig()).validate()
        self.reset()

    def reset(self):
        """Forget the past (call when the robot starts or resumes)."""
        self._last_position = None
        self._last_time = None
        self._last_seen_time = None
        self._last_side = 0.0

    def update(self, sensors: Sequence[bool], now: float) -> LineCommand:
        cfg = self.config
        sensors = tuple(bool(s) for s in sensors)
        if len(sensors) != 5:
            raise ValueError(f"expected 5 IR readings, got {len(sensors)}")

        active = [cfg.weights[i] for i, on in enumerate(sensors) if on]
        if not active:
            return self._no_line(now, sensors)

        position = sum(active) / len(active)
        derivative = 0.0
        if self._last_position is not None and self._last_time is not None:
            dt = now - self._last_time
            if dt > 0:
                derivative = (position - self._last_position) / dt
        self._last_position = position
        self._last_time = now
        self._last_seen_time = now
        if position != 0:
            self._last_side = -1.0 if position < 0 else 1.0

        if abs(position) >= cfg.pivot_threshold:
            # Inner side backwards, outer side forwards.
            if position < 0:
                return LineCommand(-cfg.pivot_speed, cfg.pivot_speed, "pivot", position, sensors)
            return LineCommand(cfg.pivot_speed, -cfg.pivot_speed, "pivot", position, sensors)

        correction = cfg.kp * position + cfg.kd * derivative
        left = _clamp(cfg.base_speed + correction, 0.0, cfg.max_speed)
        right = _clamp(cfg.base_speed - correction, 0.0, cfg.max_speed)
        return LineCommand(left, right, "follow", position, sensors)

    def _no_line(self, now, sensors):
        cfg = self.config
        # A fresh start after reacquiring must not see a huge derivative.
        self._last_position = None
        self._last_time = None
        if self._last_seen_time is None or now - self._last_seen_time > cfg.lost_timeout_s:
            return LineCommand(0.0, 0.0, "lost", None, sensors)
        if self._last_side < 0:
            return LineCommand(-cfg.search_speed, cfg.search_speed, "search", None, sensors)
        if self._last_side > 0:
            return LineCommand(cfg.search_speed, -cfg.search_speed, "search", None, sensors)
        # Last seen dead centre (e.g. a short gap in the line): creep straight on.
        return LineCommand(cfg.search_speed, cfg.search_speed, "search", None, sensors)
