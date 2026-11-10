"""The arithmetic of the radar-array experiment: known geometry in, the right position out."""
import math

import numpy as np

from collectionkit_sensors import radar_array as ra


def poses_line():
    return ra.parse_poses("COM8:0,0,0;COM10:1,0,0;COM11:2,0,0")


def poses_cross():
    # two radars 2 m apart looking along +y, a third at the right end looking along -x (turned left)
    return ra.parse_poses("COM8:0,0,0;COM10:2,0,0;COM11:3,1.5,90")


def test_parse_poses_names_and_defaults():
    p = ra.parse_poses("COM8;COM10:1")
    assert [q.name for q in p] == ["A", "B"] and p[0].port == "COM8"
    assert p[1].x == 1.0 and p[1].y == 0.0 and p[1].yaw_deg == 0.0


def test_to_world_of_a_turned_radar():
    q = ra.Pose("C", "COM11", 3.0, 1.5, 90.0)          # looks along -x: 2 m ahead is world (1, 1.5)
    x, y = ra.to_world([0.0], [2.0], q)
    assert math.isclose(float(x[0]), 1.0, abs_tol=1e-9) and math.isclose(float(y[0]), 1.5, abs_tol=1e-9)


def test_radial_fusion_of_crossed_radars_is_as_sharp_as_their_ranges():
    poses = poses_cross()
    truth = np.array([1.0, 1.5])
    rng = np.random.default_rng(3)
    n = 3000
    meas = []
    for q in poses:
        d = truth - np.array([q.x, q.y]); r = np.hypot(*d); ang = math.atan2(d[0], d[1])
        r_n = r + rng.normal(0, 0.03, n)
        ang_n = ang + rng.normal(0, math.radians(4.0), n)
        meas.append(np.c_[q.x + r_n * np.sin(ang_n), q.y + r_n * np.cos(ang_n)])
    meas = np.array(meas)
    plain = ra.fuse_mean(meas)
    radial = ra.fuse_radial(meas, poses)
    # the plain average keeps the bearing noise (~10 cm at 1.5-2 m); the radial fusion is close to the range noise
    assert np.nanstd(plain[:, 0]) > 0.05
    assert np.nanstd(radial[:, 0]) < 0.035 and np.nanstd(radial[:, 1]) < 0.035
    assert np.allclose(np.nanmean(radial, axis=0), truth, atol=0.02)


def test_ranges_alone_find_the_point_when_the_radars_stand_apart():
    poses = poses_line()
    truth = np.array([0.7, 2.0])
    r = np.array([[np.hypot(truth[0] - q.x, truth[1] - q.y)] for q in poses])
    p = ra.fuse_ranges(r, poses)
    assert np.allclose(p[0], truth, atol=1e-3)
    # geometry: 1-m spacing at 2 m gives a modest gain, 35 cm gives a large one
    assert ra.range_gain(poses, truth) < 3.0
    assert ra.range_gain(ra.parse_poses("COM8:0,0;COM10:0.35,0"), truth) > 6.0


def test_ranges_that_cannot_meet_give_nan_not_kilometres():
    # 23-09: A ranged a ghost at 7.5 m while B and C ranged the person at ~1.5 m; Gauss-Newton on a
    # row of radars then ran off to 1e13 cm. Now: no position where the ranges do not meet.
    poses = poses_line()
    p = ra.fuse_ranges(np.array([[7.5], [1.5], [1.6]]), poses, start=np.array([[0.8, 3.0]]))
    assert np.isnan(p[0]).all()


def test_pick_consistent_skips_the_reflection_listed_first():
    # 23-09: A and C listed a reflection at ~7 m first and the person second, with bearings that were
    # wrong anyway; the person's three ranges meet in one point, the reflections' do not
    poses = poses_line()
    person = np.array([0.7, 2.0])
    def own(q, bearing_off_deg=-20.0):              # the person as the radar reports it: right range, wrong bearing
        r = float(np.hypot(*(person - [q.x, q.y]))); a = math.atan2(person[0] - q.x, person[1] - q.y) + math.radians(bearing_off_deg)
        return (r * math.sin(a), r * math.cos(a))
    cands = [[(0.05, 7.5), own(poses[0])], [own(poses[1])], [(0.6, 6.7), own(poses[2])]]
    choice, point = ra.pick_consistent(cands, poses)
    assert choice == [1, 0, 1]
    assert np.allclose(point, person, atol=0.02)
    # nothing fits: fall back to the target nearest the previous point
    choice, point = ra.pick_consistent([[(0.0, 7.5), (0.0, 1.0)], [], []], poses, prev=np.array([0.0, 1.2]))
    assert point is None and choice == [1, None, None]


def test_yaw_from_a_walk():
    rng = np.random.default_rng(4)
    world = np.c_[rng.uniform(-1.5, 1.5, 200), rng.uniform(1.0, 3.0, 200)]
    a = math.radians(-6.0)                              # the radar is mounted 6 degrees off
    own = np.c_[world[:, 0] * math.cos(a) + world[:, 1] * math.sin(a), -world[:, 0] * math.sin(a) + world[:, 1] * math.cos(a)]
    assert math.isclose(ra.yaw_from_walk(own[:, 0], own[:, 1], world[:, 0], world[:, 1]), -6.0, abs_tol=0.01)
