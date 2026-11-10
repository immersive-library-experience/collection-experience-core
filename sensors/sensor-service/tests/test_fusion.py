import math

import pytest

from collectionkit_sensors.fusion import PersonFusion
from collectionkit_sensors.ld2450 import Target
from collectionkit_sensors.pose import PersonObs, bearing_from_x


def T(x, y, v=0.0):
    return Target(x, y, v, 300)


def P(bearing_deg, conf=0.9):
    return PersonObs(math.radians(bearing_deg), 0.5, conf)


def test_bearing_from_x_pinhole():
    assert bearing_from_x(0.5, 70) == pytest.approx(0.0)
    assert math.degrees(bearing_from_x(1.0, 70)) == pytest.approx(35.0, abs=0.1)
    assert math.degrees(bearing_from_x(0.0, 70)) == pytest.approx(-35.0, abs=0.1)
    # pinhole: halfway across the image is NOT half the angle
    assert math.degrees(bearing_from_x(0.75, 70)) == pytest.approx(math.degrees(math.atan(0.5 * math.tan(math.radians(35)))))


def test_matched_slot_takes_camera_bearing_and_radar_range():
    f = PersonFusion()
    # radar sees someone at 2 m, bearing +10° (wobbly); camera says +4°
    tg = T(2.0 * math.sin(math.radians(10)), 2.0 * math.cos(math.radians(10)))
    out = None
    for k in range(30):                        # let the light filters settle
        out = f.fuse([tg, None, None], [P(4.0)], k * 0.033)
    assert f.stats.matched == 1
    brg = math.degrees(math.atan2(out[0].x, out[0].y))
    rng = math.hypot(out[0].x, out[0].y)
    assert brg == pytest.approx(4.0, abs=0.5)          # camera bearing wins
    assert rng == pytest.approx(2.0, abs=0.05)         # radar range wins


def test_single_person_single_target_always_matches():
    """Radar bearing walked off far outside the gate — with one person and one target the
    pairing must survive on the camera bearing."""
    f = PersonFusion(gate_deg=20)
    tg = T(2.0 * math.sin(math.radians(45)), 2.0 * math.cos(math.radians(45)))   # radar way off
    out = None
    for k in range(30):
        out = f.fuse([tg, None, None], [P(4.0)], k * 0.033)
    assert f.stats.matched == 1
    assert math.degrees(math.atan2(out[0].x, out[0].y)) == pytest.approx(4.0, abs=0.7)


def test_gate_rejects_far_association_when_ambiguous():
    f = PersonFusion(gate_deg=20)
    a_ = T(0.0, 2.0)                                    # two radar targets → gate applies
    b_ = T(2.0 * math.sin(math.radians(50)), 2.0 * math.cos(math.radians(50)))
    out = f.fuse([a_, b_, None], [P(-45.0)], 0.0)       # camera person near neither… wait, -45 vs 0/50
    assert f.stats.matched == 0 and f.stats.radar_only == 2 and f.stats.camera_only == 1
    assert out[0] is not None


def test_two_persons_two_slots_nearest_wins():
    f = PersonFusion()
    a = T(2.0 * math.sin(math.radians(-20)), 2.0 * math.cos(math.radians(-20)))
    b = T(3.0 * math.sin(math.radians(25)), 3.0 * math.cos(math.radians(25)))
    out = None
    for k in range(30):
        out = f.fuse([a, b, None], [P(-18.0), P(28.0)], k * 0.033)
    assert f.stats.matched == 2
    assert math.degrees(math.atan2(out[0].x, out[0].y)) == pytest.approx(-18.0, abs=0.7)
    assert math.degrees(math.atan2(out[1].x, out[1].y)) == pytest.approx(28.0, abs=0.7)
    assert math.hypot(out[1].x, out[1].y) == pytest.approx(3.0, abs=0.06)


def test_bearing_offset_compensates_mounting():
    f = PersonFusion(bearing_offset_deg=5.0)
    tg = T(0.0, 2.0)
    out = None
    for k in range(30):
        out = f.fuse([tg, None, None], [P(-5.0)], k * 0.033)   # camera says -5°, offset +5° → 0°
    assert f.stats.matched == 1
    assert math.degrees(math.atan2(out[0].x, out[0].y)) == pytest.approx(0.0, abs=0.5)


def test_slot_without_camera_keeps_radar_identity():
    f = PersonFusion()
    tg = T(1.0, 1.0)
    out = f.fuse([None, tg, None], [], 0.0)
    assert out[0] is None and out[1] is not None and out[2] is None
