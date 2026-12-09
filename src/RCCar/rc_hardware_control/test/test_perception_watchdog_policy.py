"""Perception watchdog decisions: hold the car while perception is not healthy,
restart the bring-up when a stream stalls or never comes up, and cancel the
Goal when perception is lost. Pure Python; runs on the host.
"""
import pytest

from rc_hardware_control.perception_watchdog_policy import Stream, Timing, WatchdogPolicy

DEPTH = Stream('depth', timeout_s=0.5)
GRID = Stream('grid', timeout_s=2.0)
TIMING = Timing(restart_after_s=5.0, startup_grace_s=45.0, restart_delay_s=3.0)


@pytest.fixture
def dog():
    return WatchdogPolicy([DEPTH, GRID], TIMING)


def healthy_at(dog, now):
    dog.started(now=0.0)
    dog.heard('depth', now)
    dog.heard('grid', now)
    return dog


def test_first_decision_starts_perception_and_holds_the_car(dog):
    d = dog.decide(now=0.0)
    assert d.start and d.hold
    assert not d.stop and not d.cancel_goals


def test_the_car_is_held_until_every_stream_has_published(dog):
    dog.started(now=0.0)
    dog.heard('depth', now=1.0)
    d = dog.decide(now=1.1)
    assert d.hold and not d.start and not d.stop
    assert d.status == 'starting: waiting for grid'


def test_all_streams_fresh_releases_the_car(dog):
    healthy_at(dog, 10.0)
    assert dog.decide(now=10.1) == (False, False, False, False, 'healthy')


def test_a_stale_stream_holds_the_car_without_restarting(dog):
    healthy_at(dog, 10.0)
    dog.heard('grid', now=10.5)
    d = dog.decide(now=10.6)   # depth silent 0.6 s, over its 0.5 s
    assert d.hold and not d.stop and not d.cancel_goals
    assert d.status == 'stale: depth'


def test_a_stream_back_before_restart_after_releases_the_car(dog):
    healthy_at(dog, 10.0)
    assert dog.decide(now=12.0).hold
    dog.heard('depth', now=12.1)
    dog.heard('grid', now=12.1)
    assert not dog.decide(now=12.2).hold


def test_a_stalled_stream_stops_perception_once_and_cancels_goals(dog):
    healthy_at(dog, 10.0)
    dog.heard('grid', now=15.0)
    d = dog.decide(now=15.1)   # depth silent 5.1 s
    assert d.stop and d.hold and d.cancel_goals and not d.start
    assert d.status == 'restarting: depth silent for 5 s'
    again = dog.decide(now=15.2)
    assert again.hold and not again.stop and not again.cancel_goals
    assert again.status == d.status


def test_a_stream_that_never_comes_up_gets_the_startup_grace(dog):
    dog.started(now=0.0)
    dog.heard('depth', now=44.8)
    assert not dog.decide(now=44.9).stop
    d = dog.decide(now=45.1)
    assert d.stop and d.status == 'restarting: grid not up 45 s after start'


def test_the_next_start_waits_for_the_restart_delay(dog):
    healthy_at(dog, 10.0)
    assert dog.decide(now=16.0).stop
    dog.exited(now=20.0, returncode=0)
    d = dog.decide(now=22.9)
    assert d.hold and not d.start and not d.cancel_goals
    assert d.status == 'down: depth silent for 5 s'
    assert dog.decide(now=23.0).start


def test_an_unexpected_exit_cancels_goals_then_restarts(dog):
    healthy_at(dog, 10.0)
    dog.exited(now=11.0, returncode=-11)
    d = dog.decide(now=11.05)
    assert d.cancel_goals and d.hold and not d.start
    assert d.status == 'down: perception exited with code -11'
    later = dog.decide(now=14.0)
    assert later.start and not later.cancel_goals


def test_a_command_that_cannot_start_is_retried(dog):
    dog.decide(now=0.0)
    dog.started(now=0.0)
    dog.exited(now=0.0, returncode=None)
    assert dog.decide(now=1.0).status == 'down: perception could not start'
    assert dog.decide(now=3.0).start


def test_streams_heard_before_a_restart_do_not_count(dog):
    healthy_at(dog, 10.0)
    dog.decide(now=16.0)
    dog.exited(now=17.0, returncode=0)
    dog.started(now=20.0)
    d = dog.decide(now=20.1)
    assert d.hold and d.status == 'starting: waiting for depth, grid'


def test_streams_heard_while_stopping_do_not_release_the_car(dog):
    healthy_at(dog, 10.0)
    dog.decide(now=16.0)
    dog.heard('depth', now=16.5)
    dog.heard('grid', now=16.5)
    d = dog.decide(now=16.6)
    assert d.hold and d.status.startswith('restarting')


def test_no_start_asks_for_a_camera_reset(dog):
    # v3: the camera is not perception any more (#59, #60).
    assert 'reset_camera' not in dog.decide(now=0.0)._fields


def test_a_link_down_holds_and_says_so_without_restarting(dog):
    healthy_at(dog, 10.0)
    assert dog.decide(now=10.1).status == 'healthy'
    dog.link('L2 link down (no carrier on enP8p1s0)')
    d = dog.decide(now=10.2)
    assert d.hold and d.cancel_goals and not d.stop and not d.start
    assert d.status == 'stale: L2 link down (no carrier on enP8p1s0)'
    for now in (12.0, 30.0, 100.0):   # far past restart_after_s and the startup grace
        d = dog.decide(now=now)
        assert d.hold and not d.stop and not d.cancel_goals


def test_after_the_link_returns_the_silence_restarts_the_bring_up(dog):
    healthy_at(dog, 10.0)
    dog.decide(now=10.1)
    dog.link('L2 link down')
    dog.decide(now=10.2)
    dog.link(None)
    d = dog.decide(now=30.0)
    assert d.stop and d.status.startswith('restarting: ')


def test_a_link_down_before_a_start_cancels_nothing_and_still_starts(dog):
    dog.link('L2 link down')
    d = dog.decide(now=0.0)
    assert d.start and not d.cancel_goals


def test_unknown_stream_is_rejected(dog):
    with pytest.raises(KeyError):
        dog.heard('lidar', now=0.0)


@pytest.mark.parametrize('streams, timing', [
    ([], TIMING),
    ([DEPTH, Stream('depth', 1.0)], TIMING),
    ([Stream('depth', 0.0)], TIMING),
    ([Stream('slow', 6.0)], TIMING),
    ([DEPTH], Timing(restart_after_s=5.0, startup_grace_s=4.0)),
    ([DEPTH], Timing(restart_delay_s=-1.0)),
])
def test_inconsistent_configuration_is_rejected(streams, timing):
    with pytest.raises(ValueError):
        WatchdogPolicy(streams, timing)


def test_a_pose_jump_holds_cancels_and_restarts_perception(dog):
    healthy_at(dog, 10.0)
    dog.decide(now=10.1)
    dog.jumped('pose jumped 1.65 m')
    d = dog.decide(now=10.15)
    assert d.hold and d.stop and d.cancel_goals
    assert d.status == 'restarting: pose jumped 1.65 m'
    again = dog.decide(now=10.2)
    assert again.hold and not again.stop and not again.cancel_goals


def test_a_pose_jump_before_perception_came_up_is_ignored(dog):
    dog.started(now=0.0)
    dog.jumped('pose jumped')
    dog.heard('depth', now=1.0)
    dog.heard('grid', now=1.0)
    assert dog.decide(now=1.1).status == 'healthy'


def test_a_jump_still_restarts_when_a_stream_has_gone_stale(dog):
    healthy_at(dog, 10.0)
    dog.decide(now=10.1)
    dog.jumped('pose jumped')
    assert dog.decide(now=11.0).stop


def test_no_motion_cancels_once_and_stays_held_until_reset(dog):
    healthy_at(dog, 10.0)
    dog.decide(now=10.1)
    dog.latch('no motion')
    d = dog.decide(now=10.2)
    assert d.hold and d.cancel_goals and not d.stop
    assert d.status.startswith('latched: no motion')
    for now in (10.3, 10.4):
        d = dog.decide(now=now)
        assert d.hold and not d.cancel_goals
    assert dog.reset()
    assert dog.decide(now=10.45) == (False, False, False, False, 'healthy')
    assert not dog.reset()


def test_a_perception_restart_does_not_release_the_latch(dog):
    healthy_at(dog, 10.0)
    dog.decide(now=10.1)
    dog.latch('no motion')
    dog.decide(now=10.2)
    dog.exited(now=11.0, returncode=1)
    dog.started(now=15.0)
    dog.heard('depth', now=16.0)
    dog.heard('grid', now=16.0)
    d = dog.decide(now=16.1)
    assert d.hold and d.status.startswith('latched')


def test_a_glitch_holds_briefly_without_cancelling_or_restarting(dog):
    healthy_at(dog, 10.0)
    assert dog.decide(now=10.0).status == 'healthy'
    dog.glitched('pose jumped 0.12 m (1.8 m/s)', now=10.0)
    d = dog.decide(now=10.05)
    assert d.hold and not d.stop and not d.cancel_goals and not d.start
    assert d.status.startswith('glitch: pose jumped 0.12 m')
    dog.heard('depth', 11.1)
    dog.heard('grid', 11.1)
    d = dog.decide(now=11.1)
    assert not d.hold and d.status == 'healthy'


def test_a_glitch_before_perception_came_up_is_ignored(dog):
    dog.started(now=0.0)
    dog.glitched('pose jumped 0.12 m (1.8 m/s)', now=0.5)
    healthy_at(dog, 1.0)
    assert dog.decide(now=1.0).status == 'healthy'


def test_a_jump_during_a_glitch_hold_still_restarts(dog):
    healthy_at(dog, 10.0)
    dog.decide(now=10.0)
    dog.glitched('pose jumped 0.12 m (1.8 m/s)', now=10.0)
    dog.jumped('pose jumped 0.50 m (7.5 m/s)')
    d = dog.decide(now=10.1)
    assert d.stop and d.cancel_goals
