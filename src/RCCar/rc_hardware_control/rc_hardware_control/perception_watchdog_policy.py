"""Whether perception is healthy, and what the perception watchdog does when it is not.

Pure Python, no ROS: the node reports when the perception bring-up starts and
exits and when each watched stream publishes, and asks what to do now. A
stream silent for longer than its timeout is stale and the car is held. A
stream that published since the start and then stays silent for
restart_after_s, or one that has not published startup_grace_s after the
start, gets the bring-up stopped and started again. Losing perception, by that
stop or by an unexpected exit, cancels the Goal: the odometry restarts its odom
frame at the origin, where the Goal no longer means anything.

The L2 bring-up (v3, #60): the streams are the L2 cloud, its IMU and the LIO
odometry. A jump in odom is an odometry failure and restarts the bring-up; a
Correction (map -> odom from loop closure) never reaches the watchdog, which
judges odom only. With the L2's Ethernet link down (no carrier) the car is held
and the status says so, and nothing is restarted while it is down: a restart
cannot bring a cable back. Once the link returns, the streams are judged again,
and the silence while it was down restarts the bring-up, which the odometry
needs anyway after a gap.

A pose that jumped restarts perception too, and a car that is driven without
its pose moving is latched: held until reset() (#25). A pose that looks calm
again afterwards is not evidence it is right, so neither is released by itself.
The exception is a glitch (#47): a single short step the pose monitor
tolerates. It holds the car for glitch_hold_s, with the Goal and the map kept,
and then lets it drive on; a second soon after is a jump.
"""
from dataclasses import dataclass
from typing import Dict, Iterable, NamedTuple, Optional, Tuple


@dataclass(frozen=True)
class Stream:
    name: str
    timeout_s: float     # silence longer than this is stale: hold the car


@dataclass(frozen=True)
class Timing:
    restart_after_s: float = 5.0    # silence after a stream came up that restarts perception
    startup_grace_s: float = 45.0   # time after a start for every stream to come up
    restart_delay_s: float = 3.0    # wait after an exit before the next start
    glitch_hold_s: float = 1.0      # hold after a tolerated pose glitch


class Decision(NamedTuple):
    hold: bool           # keep the car stopped
    start: bool          # start the perception bring-up now
    stop: bool           # stop the running bring-up so it can start again
    cancel_goals: bool   # perception was lost; the Goal is in an odom frame about to reset
    status: str          # '<state>' or '<state>: <reason>'


class WatchdogPolicy:
    def __init__(self, streams: Iterable[Stream], timing: Timing = Timing()):
        streams = tuple(streams)
        if not streams:
            raise ValueError('a perception watchdog needs at least one stream')
        if len({s.name for s in streams}) != len(streams):
            raise ValueError('stream names must be distinct')
        for s in streams:
            if s.timeout_s <= 0.0:
                raise ValueError(f'stream {s.name!r} needs a positive timeout')
            if timing.restart_after_s < s.timeout_s:
                raise ValueError(f'restart_after_s is shorter than stream {s.name!r} timeout')
        if timing.startup_grace_s < timing.restart_after_s:
            raise ValueError('startup_grace_s is shorter than restart_after_s')
        if timing.glitch_hold_s < 0.0:
            raise ValueError('glitch_hold_s must not be negative')
        if timing.restart_delay_s < 0.0:
            raise ValueError('restart_delay_s must not be negative')
        self._streams = streams
        self._timing = timing
        self._started_at: Optional[float] = None   # None while the bring-up is down
        self._exited_at: Optional[float] = None    # None until the first exit
        self._stopping = False
        self._down_reason = ''
        self._heard: Dict[str, float] = {}
        self._cancel_pending = False
        self._came_up = False        # this start has been healthy
        self._link_down: Optional[str] = None   # why the sensor link is down
        self._jump: Optional[str] = None       # a pose jump not acted on yet
        self._latched: Optional[str] = None    # held until reset()
        self._glitch: Optional[Tuple[float, str]] = None   # (held until, reason)

    @property
    def streams(self) -> Tuple[Stream, ...]:
        return self._streams

    def started(self, now: float) -> None:
        """The bring-up was just started. Streams heard before this do not count."""
        self._started_at = now
        self._stopping = False
        self._came_up = False
        self._jump = None
        self._glitch = None
        self._heard.clear()

    def exited(self, now: float, returncode: Optional[int]) -> None:
        """The bring-up and everything it started are gone. None: it could not be started."""
        if self._started_at is None:
            return
        if not self._stopping:
            self._cancel_pending = True
            self._down_reason = ('perception could not start' if returncode is None
                                 else f'perception exited with code {returncode}')
        self._started_at = None
        self._exited_at = now
        self._stopping = False
        self._heard.clear()

    def heard(self, stream: str, now: float) -> None:
        """A watched stream published. Raises KeyError for an unknown stream."""
        if stream not in {s.name for s in self._streams}:
            raise KeyError(stream)
        if self._started_at is not None and not self._stopping:
            self._heard[stream] = now

    def link(self, down_reason: Optional[str]) -> None:
        """The sensor link's state: None when up, else why it is down. Going
        down cancels the Goal; the car is held until it is back."""
        if down_reason is not None and self._link_down is None and self._started_at is not None:
            self._cancel_pending = True
        self._link_down = down_reason

    @property
    def judging_pose(self) -> bool:
        """Perception has come up and is not being stopped: the pose should make sense."""
        return self._started_at is not None and self._came_up and not self._stopping

    def jumped(self, reason: str) -> None:
        """The pose jumped: restart perception. Ignored until it has come up."""
        if self.judging_pose and self._jump is None:
            self._jump = reason

    def glitched(self, reason: str, now: float) -> None:
        """A tolerated pose glitch: hold for glitch_hold_s, keep the Goal. Ignored until perception has come up."""
        if self.judging_pose:
            self._glitch = (now + self._timing.glitch_hold_s, reason)

    def latch(self, reason: str) -> None:
        """Driven without the pose moving: cancel the Goal and hold until reset()."""
        if self.judging_pose and self._latched is None:
            self._latched = reason
            self._cancel_pending = True

    def reset(self) -> bool:
        """The operator releases the latch. False if it was not latched."""
        was, self._latched = self._latched, None
        return was is not None

    def decide(self, now: float) -> Decision:
        d = self._decide(now)
        if self._latched is not None and d.status == 'healthy':
            return d._replace(hold=True, status=f'latched: {self._latched}; call the reset service')
        if self._glitch is not None and d.status == 'healthy':
            until, reason = self._glitch
            if now < until:
                return d._replace(hold=True, status=f'glitch: {reason}; holding {self._timing.glitch_hold_s:g} s')
            self._glitch = None
        return d

    def _decide(self, now: float) -> Decision:
        cancel, self._cancel_pending = self._cancel_pending, False

        if self._started_at is None:
            if self._exited_at is None or now - self._exited_at >= self._timing.restart_delay_s:
                return Decision(True, True, False, cancel, 'starting')
            return Decision(True, False, False, cancel, f'down: {self._down_reason}')

        if self._stopping:
            return Decision(True, False, False, cancel, f'restarting: {self._down_reason}')

        if self._link_down is not None:
            return Decision(True, False, False, cancel, f'stale: {self._link_down}')

        stale, waiting, restart_reason = [], [], self._jump
        self._jump = None
        for s in self._streams:
            last = self._heard.get(s.name)
            if last is None:
                waiting.append(s.name)
                if restart_reason is None and now - self._started_at > self._timing.startup_grace_s:
                    restart_reason = f'{s.name} not up {self._timing.startup_grace_s:g} s after start'
            elif now - last > s.timeout_s:
                stale.append(s.name)
                if restart_reason is None and now - last > self._timing.restart_after_s:
                    restart_reason = f'{s.name} silent for {self._timing.restart_after_s:g} s'

        if restart_reason is not None:
            self._stopping = True
            self._down_reason = restart_reason
            return Decision(True, False, True, True, f'restarting: {restart_reason}')
        if stale:
            return Decision(True, False, False, cancel, 'stale: ' + ', '.join(stale))
        if waiting:
            return Decision(True, False, False, cancel, 'starting: waiting for ' + ', '.join(waiting))
        self._came_up = True
        return Decision(False, False, False, cancel, 'healthy')
