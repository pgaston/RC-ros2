"""Whether visual SLAM's pose can be believed while the car drives (#25).

Pure Python, no ROS. Visual SLAM keeps publishing, with vo_state 'tracking',
through a lost pose: with the camera covered (2026-11-29) it stepped 27 m/s
and more, froze, and settled 20 m off looking calm. So the pose itself is
judged, by two rules:

jump: a step between consecutive poses faster than max_speed_mps.
  Outdoors (#47) visual SLAM's pose stepped 7 to 25 cm in a single frame with
  the motion smooth on either side. With max_glitch_m set, one such step no
  longer than that is tolerated as a glitch: held briefly, Goal and map kept.
  A second within glitch_window_s, or a longer step, is still a jump.
no motion: Nav2 is driving the car, and the pose moved less than min_motion_m
over motion_window_s. It cannot tell a frozen pose from a car that is wedged,
on blocks or unarmed, because nothing measures the wheels. Only when both
Nav2's command and the mux output are in the same direction: teleop holding
zero pauses a Goal, and a human driving needs no guard.
"""
import math
from collections import deque
from dataclasses import dataclass
from typing import NamedTuple, Optional

# Frame-to-frame times shorter than this (or not advancing) are jitter, not speed.
MIN_STEP_S = 0.05
# A command older than this no longer counts; both topics run at 20 Hz.
COMMAND_FRESH_S = 0.3


@dataclass(frozen=True)
class Limits:
    max_speed_mps: float = 1.5        # 0 turns the jump rule off
    min_motion_m: float = 0.02        # 0 turns the no-motion rule off
    motion_window_s: float = 0.5
    forward_grace_s: float = 0.5      # from the command to the first motion expected
    reverse_grace_s: float = 1.5      # reverse first runs the ESC's brake and tap sequence
    min_command_mps: float = 0.1      # slower commands are inside the ESC dead-band
    max_glitch_m: float = 0.0         # longest single step tolerated as a glitch; 0 tolerates none
    glitch_window_s: float = 10.0     # a second glitch within this is a jump


class PoseFault(NamedTuple):
    reason: str
    tolerated: bool    # a glitch: hold briefly; otherwise restart perception


class PoseMonitor:
    def __init__(self, limits: Limits = Limits()):
        if limits.motion_window_s <= 0.0:
            raise ValueError('motion_window_s must be positive')
        self._limits = limits
        self._commands = {'mux': (None, 0.0), 'nav': (None, 0.0)}
        self.reset()

    def reset(self) -> None:
        """Forget the pose: a restarted visual SLAM starts again at the origin."""
        self._last = None           # (stamp, position)
        self._poses = deque()       # (now, position), for the last window
        self._driving_since: Optional[float] = None
        self._direction = 0
        self._last_glitch: Optional[float] = None

    def command(self, source: str, speed: float, now: float) -> None:
        """Nav2's command ('nav') or what the car receives ('mux'). KeyError for another source."""
        self._commands[source]   # raises for an unknown source
        self._commands[source] = (now, speed)
        self._update_driving(now)

    def _direction_of(self, source: str, now: float) -> int:
        at, speed = self._commands[source]
        if at is None or now - at > COMMAND_FRESH_S or abs(speed) < self._limits.min_command_mps:
            return 0
        return 1 if speed > 0.0 else -1

    def _update_driving(self, now: float) -> None:
        mux, nav = self._direction_of('mux', now), self._direction_of('nav', now)
        direction = mux if mux == nav else 0
        if direction != self._direction:
            self._direction = direction
            self._driving_since = now if direction else None

    def odometry(self, stamp: float, x: float, y: float, z: float, now: float) -> Optional[PoseFault]:
        """A pose. What is wrong with it, or None."""
        position = (x, y, z)
        if not all(math.isfinite(v) for v in position):
            return PoseFault('pose is not finite', False)
        previous, self._last = self._last, (stamp, position)
        self._poses.append((now, position))
        while self._poses and now - self._poses[0][0] > 2.0 * self._limits.motion_window_s:
            self._poses.popleft()
        if previous is None or self._limits.max_speed_mps <= 0.0:
            return None
        step = math.dist(position, previous[1])
        speed = step / max(stamp - previous[0], MIN_STEP_S)
        if speed <= self._limits.max_speed_mps:
            return None
        reason = f'pose jumped {step:.2f} m ({speed:.1f} m/s)'
        if step > self._limits.max_glitch_m:
            return PoseFault(reason, False)
        if self._last_glitch is not None and now - self._last_glitch <= self._limits.glitch_window_s:
            return PoseFault(f'{reason}, the second within {self._limits.glitch_window_s:g} s', False)
        self._last_glitch = now
        return PoseFault(reason, True)

    def no_motion(self, now: float) -> Optional[str]:
        """Why the car looks driven but not moving, or None."""
        limits = self._limits
        self._update_driving(now)
        if self._driving_since is None or limits.min_motion_m <= 0.0:
            return None
        grace = limits.forward_grace_s if self._direction > 0 else limits.reverse_grace_s
        if now - self._driving_since < grace + limits.motion_window_s:
            return None
        window = [(t, p) for t, p in self._poses if now - t <= limits.motion_window_s]
        # Too few poses to judge is the stale check's business, not this one's.
        if len(window) < 3 or window[-1][0] - window[0][0] < 0.6 * limits.motion_window_s:
            return None
        newest = window[-1][1]
        moved = max(math.dist(newest, p) for _, p in window)
        if moved < limits.min_motion_m:
            return f'no motion: {moved * 100:.1f} cm in {limits.motion_window_s:g} s while driven'
        return None
