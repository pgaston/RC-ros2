"""Low battery (#64): one event after the hold, none for a sag, none repeated,
again only after recovery past the hysteresis. Pure Python."""
import pytest

from rc_hardware_control.low_battery_policy import Limits, LowBatteryPolicy

LIMITS = Limits(threshold_v=7.0, hold_s=5.0, hysteresis_v=0.3)


def feed(policy, readings):
    """(time, volts) pairs; the times at which Low battery was announced."""
    return [t for t, v in readings if policy.reading(v, t)]


def test_no_event_above_the_threshold():
    assert feed(LowBatteryPolicy(LIMITS), [(t, 7.4) for t in range(60)]) == []


def test_one_event_after_the_hold_time_below_it():
    assert feed(LowBatteryPolicy(LIMITS), [(t, 6.8) for t in range(20)]) == [5]


def test_no_event_for_a_short_sag():
    readings = [(t, 6.5 if 10 <= t < 14 else 7.4) for t in range(40)]
    assert feed(LowBatteryPolicy(LIMITS), readings) == []


def test_a_sag_restarts_the_hold():
    # Below 0-3, back up at 4, below again from 5: the hold counts from 5.
    readings = [(t, 7.2 if t == 4 else 6.8) for t in range(20)]
    assert feed(LowBatteryPolicy(LIMITS), readings) == [10]


def test_not_repeated_while_low():
    policy = LowBatteryPolicy(LIMITS)
    assert feed(policy, [(t, 6.8) for t in range(100)]) == [5]
    assert policy.low


def test_wobbling_back_over_the_threshold_is_not_a_recovery():
    policy = LowBatteryPolicy(LIMITS)
    readings = [(t, 6.8) for t in range(10)] + [(t, 7.2) for t in range(10, 15)] + \
               [(t, 6.8) for t in range(15, 40)]
    assert feed(policy, readings) == [5]


def test_a_new_event_only_after_recovery_past_the_hysteresis():
    policy = LowBatteryPolicy(LIMITS)
    readings = [(t, 6.8) for t in range(10)] + [(t, 7.4) for t in range(10, 15)] + \
               [(t, 6.8) for t in range(15, 30)]
    assert feed(policy, readings) == [5, 20]


def test_zero_hold_announces_at_once():
    policy = LowBatteryPolicy(Limits(threshold_v=7.0, hold_s=0.0))
    assert policy.reading(6.9, 0.0)


@pytest.mark.parametrize('bad', [dict(threshold_v=0.0), dict(threshold_v=7.0, hold_s=-1.0),
                                 dict(threshold_v=7.0, hysteresis_v=-0.1)])
def test_limits_are_checked(bad):
    with pytest.raises(ValueError):
        Limits(**bad)
