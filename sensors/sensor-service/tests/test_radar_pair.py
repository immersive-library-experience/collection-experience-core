"""The arithmetic of the two-radar experiment: known noise in, the right numbers out."""
import math

import numpy as np

from collectionkit_sensors import radar_pair as rp


def test_to_world_shifts_and_turns():
    x, y = rp.to_world([0.0], [2.0], offset_x=-0.175)
    assert math.isclose(float(x[0]), -0.175) and math.isclose(float(y[0]), 2.0)
    x, y = rp.to_world([0.0], [2.0], offset_x=0.0, yaw_deg=90.0)      # turned to its left: ahead becomes -x
    assert math.isclose(float(x[0]), -2.0, abs_tol=1e-9) and math.isclose(float(y[0]), 0.0, abs_tol=1e-9)


def test_trilaterate_recovers_the_point_and_magnifies_range_noise():
    b, px, py = 0.35, 0.6, 2.0
    ra, rb = math.hypot(px + b / 2, py), math.hypot(px - b / 2, py)
    x, y = rp.trilaterate([ra], [rb], b)
    assert math.isclose(float(x[0]), px, abs_tol=1e-9) and math.isclose(float(y[0]), py, abs_tol=1e-9)
    rng = np.random.default_rng(1)
    noise = 0.02
    x, _ = rp.trilaterate(ra + rng.normal(0, noise, 4000), rb + rng.normal(0, noise, 4000), b)
    # 2 cm of range noise becomes roughly range/baseline * sqrt(2) as much sideways: about 17 cm here
    assert 0.12 < np.nanstd(x) < 0.22
    x, _ = rp.trilaterate([1.0], [3.0], b)                             # ranges that cannot meet
    assert np.isnan(x[0])


def test_rigid_fit_finds_the_mounting_difference():
    rng = np.random.default_rng(2)
    a = np.c_[rng.uniform(-1.5, 1.5, 300), rng.uniform(0.8, 3.0, 300)]
    ang = math.radians(-4.0)
    r = np.array([[math.cos(ang), -math.sin(ang)], [math.sin(ang), math.cos(ang)]])
    b = (r @ a.T).T + np.array([0.08, -0.03])
    rot, tx, ty, rms = rp.rigid_fit(b, a)                              # lay B back over A
    assert math.isclose(rot, 4.0, abs_tol=0.01) and rms < 1e-6
    back = (np.array([[math.cos(math.radians(rot)), -math.sin(math.radians(rot))],
                      [math.sin(math.radians(rot)), math.cos(math.radians(rot))]]) @ b.T).T + [tx, ty]
    assert np.allclose(back, a, atol=1e-6)


def test_describe_separates_slow_wander_from_fast_noise():
    t = np.arange(0, 40, 0.1)
    rng = np.random.default_rng(3)
    slow = 0.10 * np.sin(2 * np.pi * t / 20.0)                         # a 20 s sway of 10 cm amplitude
    d = rp.describe(t, slow + rng.normal(0, 0.03, len(t)))
    assert 0.06 < d["wander"] < 0.08                                   # 0.10 / sqrt(2)
    assert 0.025 < d["fast"] < 0.035
    assert d["present"] == 1.0


def test_averaging_gains_nothing_when_the_errors_are_shared():
    rng = np.random.default_rng(4)
    n = 5000
    shared = rng.normal(0, 0.05, n)
    own_a, own_b = rng.normal(0, 0.05, n), rng.normal(0, 0.05, n)
    independent = rp.fuse_mean(own_a, own_b)
    assert math.isclose(independent.std() / own_a.std(), 1 / math.sqrt(2), abs_tol=0.03)
    together = rp.fuse_mean(shared + 0.2 * own_a, shared + 0.2 * own_b)
    rho = rp.correlation(shared + 0.2 * own_a, shared + 0.2 * own_b)
    assert rho > 0.9 and together.std() / (shared + 0.2 * own_a).std() > 0.95
    assert math.isclose(rp.expected_gain(rho), together.std() / (shared + 0.2 * own_a).std(), abs_tol=0.03)


def test_a_radar_without_a_target_does_not_get_a_made_up_position():
    t = np.array([0.0, 0.1, 0.2, 1.5, 1.6])
    v = np.array([1.0, 1.0, 1.0, 2.0, 2.0])
    out = rp.resample(t, v, np.arange(0.0, 1.7, 0.1))
    assert np.isnan(out[8]) and not np.isnan(out[1]) and not np.isnan(out[15])   # 0.8 s lies in the gap
    fused = rp.fuse_mean(np.array([1.0, np.nan]), np.array([3.0, 5.0]))
    assert fused[0] == 2.0 and fused[1] == 5.0
    w = rp.fuse_weighted(np.array([1.0]), np.array([3.0]), 0.01, 0.03)
    assert math.isclose(float(w[0]), 1.5)
