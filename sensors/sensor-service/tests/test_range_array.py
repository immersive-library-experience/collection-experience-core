import math

import numpy as np

from collectionkit_sensors.ld2450 import Target
from collectionkit_sensors.range_array import RangeArray, parse_array


def seen(q, p, bearing_deg=0.0, speed=0.0):
    """A person at floor point p as radar q reports it: the right range, a bearing that sticks near
    straight ahead (what the LD2450s did in the trial)."""
    r = math.hypot(p[0] - q.x, p[1] - q.y)
    a = math.radians(bearing_deg)
    return Target(r * math.sin(a), r * math.cos(a), speed, 0)


def test_two_radars_find_the_person_from_ranges_alone():
    poses = parse_array("COM21:0,0;COM22:1.56,0")
    arr = RangeArray(poses)
    person = (0.3, 2.0)                                     # 0.48 m left of the centre, 2 m out
    out = None
    for k in range(20):
        out = arr.update([[seen(poses[0], person, -5), None, None], [seen(poses[1], person, -3), None, None]], k * 0.1)
    p = [t for t in out if t is not None]
    assert len(p) == 1
    assert math.isclose(p[0].x, 0.3 - 0.78, abs_tol=0.02) and math.isclose(p[0].y, 2.0, abs_tol=0.02)


def test_a_reflection_listed_first_does_not_replace_the_person():
    # 23-09 indoors: both radars listed a reflection at ~7 m first; it may meet, but as a second
    # person far out (outside the engagement zone), never instead of the person at 1.5 m
    poses = parse_array("COM21:0,0;COM22:1.56,0")
    arr = RangeArray(poses)
    person = (0.78, 1.5)
    ghost_a, ghost_b = Target(0.05, 7.5, 0.0, 0), Target(0.6, 6.7, 0.0, 0)
    out = arr.update([[ghost_a, seen(poses[0], person), None], [ghost_b, seen(poses[1], person), None]], 0.0)
    near = min((t for t in out if t is not None), key=lambda t: t.distance)
    assert math.isclose(near.x, 0.0, abs_tol=0.03) and math.isclose(near.y, 1.5, abs_tol=0.03)


def test_speeds_that_disagree_do_not_pair():
    poses = parse_array("COM21:0,0;COM22:1.56,0")
    arr = RangeArray(poses, single_fallback=False)
    p = (0.78, 2.0)
    out = arr.update([[seen(poses[0], p, speed=0.8), None, None], [seen(poses[1], p, speed=-0.6), None, None]], 0.0)
    assert out == [None, None, None]


def test_slot_stays_with_the_person_and_frees_after_keep():
    poses = parse_array("COM21:0,0;COM22:1.56,0")
    arr = RangeArray(poses, keep_s=0.5)
    t = 0.0
    for k in range(10):
        p = (0.2 + 0.05 * k, 2.0)                           # walking to the right, 0.5 m/s
        t = k * 0.1
        out = arr.update([[seen(poses[0], p), None, None], [seen(poses[1], p), None, None]], t)
    slots = [i for i, x in enumerate(out) if x is not None]
    assert slots == [0]
    assert arr.update([[], []], t + 0.3)[0] is not None     # a short gap: held
    assert arr.update([[], []], t + 0.7) == [None, None, None]


def test_one_radar_only_falls_back_to_its_own_position():
    poses = parse_array("COM21:0,0;COM22:1.56,0")
    arr = RangeArray(poses)
    out = arr.update([[Target(0.0, 1.0, 0.0, 0), None, None], []], 0.0)
    assert out[0] is not None and math.isclose(out[0].x, -0.78, abs_tol=1e-6)


def test_array_radar_has_the_reader_interface(monkeypatch):
    # the service swaps one LD2450Reader for this: latest() -> (slots, ts, frames), close()
    import time
    import collectionkit_sensors.ld2450 as ld
    from collectionkit_sensors.range_array import ArrayRadar
    person = (0.3, 2.0)
    class Fake:
        def __init__(self, port, baud=256000, on_frame=None):
            self.x0 = {"COM21": 0.0, "COM22": 1.56}[port]; self.n = 0; self.closed = False
        def latest(self):
            self.n += 1
            r = math.hypot(person[0] - self.x0, person[1])
            return [Target(0.0, r, 0.0, 0), None, None], time.perf_counter(), self.n
        def close(self): self.closed = True
    monkeypatch.setattr(ld, "LD2450Reader", Fake)
    radar = ArrayRadar("COM21:0,0;COM22:1.56,0")
    slots, ts, n = radar.latest()
    assert n == 2 and slots[0] is not None
    assert math.isclose(slots[0].x, 0.3 - 0.78, abs_tol=0.02) and math.isclose(slots[0].y, 2.0, abs_tol=0.02)
    radar.close()
    assert all(r.closed for r in radar.readers)
