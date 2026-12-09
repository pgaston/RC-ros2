"""When the drive battery is Low battery (#64).

Pure Python, no ROS: the node feeds in each voltage reading with its time and
gets back whether to announce Low battery now. The voltage must stay below
threshold_v for hold_s before the event, so a sag under load (a hard start, a
climb) does not trigger it. The event is announced once; it can be announced
again only after the voltage has recovered above threshold_v + hysteresis_v
(a charged or swapped pack), not when it merely wobbles back over the
threshold. The threshold is TBD with the pack; nothing acts on the event in
milestone 1.
"""
from dataclasses import dataclass
from typing import Optional


@dataclass(frozen=True)
class Limits:
    threshold_v: float
    hold_s: float = 5.0
    hysteresis_v: float = 0.3

    def __post_init__(self):
        if self.threshold_v <= 0.0:
            raise ValueError('threshold_v must be positive')
        if self.hold_s < 0.0:
            raise ValueError('hold_s must not be negative')
        if self.hysteresis_v < 0.0:
            raise ValueError('hysteresis_v must not be negative')


class LowBatteryPolicy:
    def __init__(self, limits: Limits):
        self._limits = limits
        self._below_since: Optional[float] = None
        self._announced = False

    @property
    def low(self) -> bool:
        """Low battery has been announced and the pack has not recovered."""
        return self._announced

    def reading(self, voltage_v: float, now: float) -> bool:
        """A voltage reading. True exactly when Low battery is to be announced now."""
        limits = self._limits
        if self._announced:
            if voltage_v > limits.threshold_v + limits.hysteresis_v:
                self._announced = False
                self._below_since = None
            return False
        if voltage_v >= limits.threshold_v:
            self._below_since = None
            return False
        if self._below_since is None:
            self._below_since = now
        if now - self._below_since >= limits.hold_s:
            self._announced = True
            return True
        return False
