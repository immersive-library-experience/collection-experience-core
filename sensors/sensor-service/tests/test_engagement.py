from collectionkit_sensors.config import Config
from collectionkit_sensors.engagement import Engagement
from collectionkit_sensors.ld2450 import Target


def T(x, y, v=0.0):
    return Target(x, y, v, 200)


def states(msgs):
    return [a[0] for addr, a in msgs if addr == "/engage/state"]


def test_positional_slots_and_lock_survives_slot0_leaving():
    e = Engagement(Config())
    t = 0.0
    e.update([T(0.0, 1.0), T(0.5, 1.5), None], t)          # two people, nearest = slot 0
    assert e.user == 0
    for _ in range(8):
        t += 0.1
        m = e.update([T(0.0, 1.0), T(0.5, 1.5), None], t, False)
    assert e.state == "engaged"
    m = e.update([None, T(0.5, 1.5), None], t + 0.1, False)  # slot 0 disappears → lock moves to slot 1
    assert e.user == 1 and ("/engage/user", [1]) in m
    assert ("/person/0/present", [0]) in m


def test_close_to_the_glass_is_engaged_at_once_further_away_only_when_still():
    c = Config(); c.engage_within = 1.0
    e = Engagement(c)
    m = e.update([T(0.2, 0.8, 0.6), None, None], 0.0)           # walking, but within a metre
    assert e.state == "engaged" and ("/engage/state", ["engaged"]) in m
    e2 = Engagement(c)
    e2.update([T(0.2, 1.8, 0.6), None, None], 0.0)              # walking at 1.8 m: present
    assert e2.state == "present"
    t = 0.0
    for _ in range(8):
        t += 0.1
        e2.update([T(0.2, 1.8, 0.0), None, None], t)            # standing still: engaged after half a second
    assert e2.state == "engaged"
    c0 = Config(); c0.engage_within = 0.0
    e3 = Engagement(c0)
    e3.update([T(0.2, 0.8, 0.6), None, None], 0.0)              # rule off: walking close is only present
    assert e3.state == "present"


def test_moving_hysteresis():
    e = Engagement(Config())
    t = 0.0
    for _ in range(8):
        t += 0.1
        e.update([T(0.0, 1.0, 0.0), None, None], t, False)
    assert e.state == "engaged"
    m = e.update([T(0.0, 1.0, 0.6), None, None], t + 0.1, False)   # one noisy fast sample
    assert e.state == "engaged" and not states(m)
    for _ in range(7):
        t += 0.1
        e.update([T(0.0, 1.0, 0.6), None, None], t + 0.1, False)
    assert e.state == "present"


def test_hands_make_active_and_stale_radar_idles():
    e = Engagement(Config())
    t = 0.0
    for _ in range(8):
        t += 0.1
        e.update([T(0.0, 1.0), None, None], t, True)
    assert e.state == "active"
    m = e.update([], t + 0.2, True)
    assert e.state == "idle" and ("/person/0/present", [0]) in m
