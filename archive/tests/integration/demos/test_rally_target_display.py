"""A target stays visible until the ball aimed at it lands."""

from ping_pong_sim.demos.rally_demo import TARGET_HOLD_S, targets_in_flight, visible_targets

FIRST, REPLY, NEXT = dict(x=-0.8, y=0.3), dict(x=0.7, y=-0.2), dict(x=-0.5, y=0.1)
LEGS = [
    dict(side=1, origin_s=0.0, target=FIRST),
    dict(side=-1, origin_s=1.02, target=REPLY),
    dict(side=1, origin_s=2.02, target=NEXT),
]
HIT = dict(object='racket_geom', time_s=1.0)
REPLY_HIT = dict(object='racket_negative_geom', time_s=2.0)


def event(name, time_s):
    return dict(object=name, time_s=time_s)


def shown(time_s, events):
    return visible_targets(time_s, LEGS, targets_in_flight(events, LEGS))


def test_target_survives_the_hit_until_just_after_landing():
    events = [HIT, event('table', 1.5), REPLY_HIT]
    assert shown(0.9, events) == [FIRST]
    assert shown(1.01, events) == [FIRST]
    assert shown(1.4, events) == [REPLY, FIRST]
    assert shown(1.5, events) == [REPLY, FIRST]
    assert shown(1.5 + TARGET_HOLD_S, events) == [REPLY]


def test_next_hit_removes_the_old_target_before_that_side_aims_again():
    events = [HIT, event('table', 1.9), REPLY_HIT, event('table', 2.4)]
    assert shown(1.99, events) == [REPLY, FIRST]
    assert shown(2.03, events) == [NEXT, REPLY]


def test_net_touch_does_not_end_the_flight():
    events = [HIT, event('net', 1.2), event('table', 1.6)]
    assert shown(1.5, events) == [REPLY, FIRST]


def test_ball_leaving_the_table_keeps_its_target_until_the_floor():
    events = [HIT, event('floor', 1.6)]
    assert shown(1.59, events) == [REPLY, FIRST]
    assert shown(1.9, events) == [REPLY]


def test_without_a_hit_only_the_newest_aim_is_shown():
    assert shown(0.5, []) == [FIRST]
    assert shown(1.5, []) == [REPLY]
