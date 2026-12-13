"""
PayirBot - plant trigger for one side ultrasonic sensor (no hardware imports).

Fires ONCE per plant:
  - armed: `required_hits` readings in a row between min_cm and trigger_cm
    -> fire, then disarm.
  - disarmed: re-arm after `required_clear` readings in a row above rearm_cm
    (the gap after the plant; rearm_cm > trigger_cm gives hysteresis), OR
    `rearm_after_s` seconds after the scan finished (start_cooldown()), for
    rows where pots stand so close that there is no gap. The cooldown only
    counts once the robot has finished the scan and is driving again.

A missing reading (None: no echo, sensor fault) never counts as a hit and
never counts as clear - it resets both counters. "Nothing in range" is a
large distance, not None, so it counts as clear.

Call update() once per NEW measurement, not once per control-loop pass.
"""

from dataclasses import dataclass
from typing import Optional


@dataclass
class PlantTriggerConfig:
    trigger_cm: float = 10.0
    min_cm: float = 2.0             # HC-SR04 cannot measure reliably below ~2 cm
    required_hits: int = 2          # as in the hand-tested script
    rearm_cm: float = 15.0
    required_clear: int = 3
    rearm_after_s: Optional[float] = 3.0   # None = only re-arm on a gap

    def validate(self):
        if not 0 < self.min_cm < self.trigger_cm:
            raise ValueError("need 0 < min_cm < trigger_cm")
        if self.rearm_cm <= self.trigger_cm:
            raise ValueError("rearm_cm must be greater than trigger_cm")
        if self.required_hits < 1 or self.required_clear < 1:
            raise ValueError("required_hits and required_clear must be >= 1")
        if self.rearm_after_s is not None and self.rearm_after_s <= 0:
            raise ValueError("rearm_after_s must be > 0 (or None)")
        return self


class SideTrigger:
    def __init__(self, config: Optional[PlantTriggerConfig] = None):
        self.config = (config or PlantTriggerConfig()).validate()
        self.armed = True
        self.hits = 0
        self.clear = 0
        self.last_cm = None
        self.cooldown_start = None

    def start_cooldown(self, now):
        """The scan for this side finished: start the rearm_after_s timer."""
        if not self.armed:
            self.cooldown_start = now

    def update(self, distance_cm: Optional[float], now: Optional[float] = None) -> bool:
        """Feed one new measurement. True exactly when a plant is detected."""
        cfg = self.config
        self.last_cm = distance_cm
        valid = distance_cm is not None and distance_cm >= cfg.min_cm
        if self.armed:
            if valid and distance_cm <= cfg.trigger_cm:
                self.hits += 1
            else:
                self.hits = 0
            if self.hits >= cfg.required_hits:
                self.armed = False
                self.hits = 0
                self.clear = 0
                self.cooldown_start = None
                return True
            return False
        if valid and distance_cm > cfg.rearm_cm:
            self.clear += 1
        else:
            self.clear = 0
        timed_out = (cfg.rearm_after_s is not None and now is not None and self.cooldown_start is not None
                     and now - self.cooldown_start >= cfg.rearm_after_s)
        if self.clear >= cfg.required_clear or timed_out:
            self.armed = True
            self.clear = 0
            self.cooldown_start = None
        return False
