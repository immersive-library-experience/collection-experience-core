"""Calibration on synthetic rooms and cameras whose truth is known (design camera + lidar §3.2)."""
import math

import numpy as np
import pytest

from collectionkit_sensors.calibration import (UP_HINTS, Correspondence, Projection, back_project, camera_matrix,
                                               fit_floor, fit_pose, fov_coverage, look_at, measure_latency,
                                               mount_from_floor, mount_hash, screen_from_touches)
from collectionkit_sensors.pointcloud import Mount

DESK_MOUNT = Mount.dome_down(0.0, 0.0, 2.4)


def room(rng, mount=DESK_MOUNT):
    """Floor, the wall behind the monitor and a desk top: the desk and the wall carry more points."""
    floor = np.c_[rng.uniform(-3, 3, 1500), rng.uniform(0.2, 4.5, 1500), np.zeros(1500)]
    wall = np.c_[rng.uniform(-3, 3, 3000), np.full(3000, -0.4), rng.uniform(0.0, 2.6, 3000)]
    desk = np.c_[rng.uniform(-0.6, 0.6, 3000), rng.uniform(-0.3, 0.4, 3000), np.full(3000, 0.75)]
    w = np.concatenate([floor, wall, desk]) + rng.normal(0, 0.01, (7500, 3))
    return mount.to_sensor(w)


def test_the_floor_is_found_not_the_wall_or_the_desk():
    fit = fit_floor(room(np.random.default_rng(1)), up_hint_sensor=UP_HINTS["domeDown"])
    assert fit is not None and fit.height == pytest.approx(2.4, abs=0.02) and fit.tilt_deg < 2.0
    assert np.allclose(fit.normal_sensor, [0, 0, -1], atol=0.02) and fit.inliers > 1200


def test_the_mount_comes_back_from_the_floor_and_two_touches():
    fit = fit_floor(room(np.random.default_rng(2)), up_hint_sensor=UP_HINTS["domeDown"])
    centre_w, corner_w = np.array([0.0, 0.0, 1.17]), np.array([0.30, 0.0, 1.35])
    centre_s, corner_s = DESK_MOUNT.to_sensor(centre_w), DESK_MOUNT.to_sensor(corner_w)
    prop = mount_from_floor(fit, x_axis_sensor=corner_s - centre_s, origin_sensor=centre_s)
    m = prop.mount
    assert prop.positioned and prop.touch_z == pytest.approx(1.17, abs=0.02)
    assert np.linalg.det(m.rows) == pytest.approx(-1.0, abs=1e-6)
    assert np.allclose(m.rows, DESK_MOUNT.rows, atol=0.02) and np.allclose(m.t, DESK_MOUNT.t, atol=0.03)
    s = screen_from_touches(m.to_world(centre_s), m.to_world(corner_s))
    assert (s.x0, s.x1, s.z0, s.z1) == pytest.approx((-0.30, 0.30, 0.99, 1.35), abs=0.03)


def test_towards_the_person_gives_the_same_frame_as_the_presets():
    """Y towards the person and X = Z x Y reproduce both presets: the frame stays left-handed, so a point
    to the right of the person (as the visitor sees it) keeps +X and pans do not mirror."""
    for preset, mount in (("domeDown", DESK_MOUNT), ("axisToStreet", Mount.axis_to_street(0, 0.6, 3.4)),
                          ("axisToStreetCableUp", Mount.axis_to_street_cable_up(0, 0.0, 2.4))):
        up = np.array(UP_HINTS[preset])
        fit_like = type("F", (), {"normal_sensor": up, "height": float(mount.t[2])})()
        forward = mount.rows[1]                      # the sensor direction of +Y
        m = mount_from_floor(fit_like, forward_sensor=forward).mount
        assert np.allclose(m.rows, mount.rows, atol=1e-9)
        right = mount.to_sensor(np.array([0.5, 1.5, 1.2]))
        assert m.to_world(right)[0] > 0


def test_the_lidar_must_see_the_zone_and_never_point_its_axis_at_the_person():
    zone = (0.8, 1.0, 3.3)
    assert fov_coverage(DESK_MOUNT, zone)["ok"]
    # the rotation axis aimed at the middle of the zone: the person sits in the blind cone
    t = np.array([0.0, 0.0, 2.4])
    d = np.array([0.0, 2.15, 1.125]) - t
    d /= np.linalg.norm(d)
    a = np.cross(d, [1.0, 0.0, 0.0]); a /= np.linalg.norm(a)
    b = np.cross(d, a)
    cols = np.stack([a, b, d], axis=1)                  # sensor x, y, z in the window frame
    if np.linalg.det(cols) > 0:
        cols[:, 0] = -cols[:, 0]
    cov = fov_coverage(Mount(cols, t), zone)
    assert not cov["ok"] and cov["centreFromAxisDeg"] < 5 and any("blinde kegel" in r for r in cov["reasons"])


def test_the_hash_follows_the_mount():
    assert mount_hash(DESK_MOUNT) == mount_hash(Mount.dome_down(0.0, 0.0, 2.4))
    assert mount_hash(DESK_MOUNT) != mount_hash(Mount.dome_down(0.0, 0.0, 2.41))


def _postures(rng):
    """Still heads and fingertips of someone seated at two distances, as the 'ijken-camera' script asks."""
    pts, kinds = [], []
    for dist in (1.5, 2.5):
        pts.append([0.0, dist, 1.20]); kinds.append("head")
        pts.append([0.05, dist, 1.22]); kinds.append("head")
        for u, v in ((-0.35, 1.0), (0.35, 1.0), (0.0, 1.25), (-0.30, 1.45), (0.30, 1.45)):
            pts.append([u, dist - 0.45, v]); kinds.append("index")
    return np.array(pts, dtype=float), kinds


def test_pnp_recovers_a_known_camera_from_two_distances():
    rng = np.random.default_rng(3)
    K = camera_matrix(1920, 1080, 70.0)
    truth = look_at(K, (0.35, 0.05, 2.35), (0.0, 2.0, 1.1))
    world, kinds = _postures(rng)
    px, depth = truth.project(world)
    assert (depth > 0).all()
    corr = [Correspondence(0.0, w, p + rng.normal(0, 1.0, 2), k) for w, p, k in zip(world, px, kinds)]
    proj = fit_pose(corr, K, mount_hash="abc", size=(1920, 1080), near=(0.0, 0.0, 2.4), target=(0.0, 2.15, 1.2),
                    tape_m=0.355, lidar_position=(0.0, 0.0, 2.4))
    assert np.linalg.norm(proj.centre() - truth.centre()) < 0.03
    assert proj.rms_px < 2.5 and proj.inliers == len(corr) and proj.checks["tapeOk"]
    again = Projection.from_dict(proj.to_dict())
    assert np.allclose(again.project(world)[0], proj.project(world)[0], atol=1e-3)


def test_back_projection_puts_the_points_on_their_rays():
    K = camera_matrix(1920, 1080, 70.0)
    proj = look_at(K, (0.35, 0.05, 2.35), (0.0, 2.0, 1.1))
    world = np.array([[0.2, 1.8, 1.0], [-0.4, 2.6, 1.3], [0.0, 1.2, 0.8]])
    px, _ = proj.project(world)
    for w, p in zip(world, px):
        c, d = back_project(proj, p)
        v = w - c
        assert np.linalg.norm(v - (v @ d) * d) < 1e-6 and v @ d > 0


def test_the_latency_comes_back_from_a_slow_wave():
    K = camera_matrix(1920, 1080, 70.0)
    proj = look_at(K, (0.35, 0.05, 2.35), (0.0, 2.0, 1.1))
    lag = 0.08

    def hand(t):
        return np.array([0.30 * math.sin(2 * math.pi * 0.25 * t), 1.55, 1.15 + 0.03 * math.cos(2 * math.pi * 0.25 * t)])

    lidar = [(t, hand(t)) for t in np.arange(0.0, 10.0, 0.1)]
    cam = []
    for t_cap in np.arange(0.05, 10.0, 1 / 30):
        tip = hand(t_cap) + np.array([0.0, -0.06, 0.02])          # the fingertip is not the top of the hand
        cam.append((t_cap + lag, float(proj.project(tip)[0][0, 0])))
    found = measure_latency(cam, lidar, proj)
    assert found is not None and found[0] == pytest.approx(lag, abs=0.012)


def test_the_field_of_view_goes_with_the_cameras_own_width_after_a_quarter_turn():
    K = camera_matrix(3840, 2160, 70.0)
    for rot in ("cw", "ccw"):
        Kr = camera_matrix(2160, 3840, 70.0, rot)                     # the same camera on its side
        assert Kr[0, 0] == pytest.approx(K[0, 0]) and Kr[1, 1] == pytest.approx(K[1, 1])
        assert (Kr[0, 2], Kr[1, 2]) == (1080.0, 1920.0)
    assert camera_matrix(3840, 2160, 70.0, "180")[0, 0] == pytest.approx(K[0, 0])


def test_the_field_of_view_search_finds_a_wide_lens():
    """19-10: the config's 70 degrees on a ~100 degree lens put the camera 1.7x too far with half the
    correspondences inlying; the search over the field of view finds the lens again."""
    from collectionkit_sensors.calibration import fit_pose_search
    size = (3840, 2160)
    K_true = camera_matrix(size[0], size[1], 100.0)
    truth = look_at(K_true, (0.3, 0.05, 2.3), (0.0, 0.9, 1.1))
    rng = np.random.default_rng(4)
    pts = np.c_[rng.uniform(-0.5, 0.5, 16), np.r_[np.full(8, 0.5), np.full(8, 1.0)] + rng.normal(0, 0.03, 16),
                rng.uniform(0.9, 1.4, 16)]
    px, _ = truth.project(pts)
    corr = [Correspondence(float(k), w, p + rng.normal(0, 3.0, 2), "index", 0.0) for k, (w, p) in enumerate(zip(pts, px))]
    kw = dict(mount_hash="x", near=np.array([0.0, 0.0, 2.3]), target=(0.0, 0.8, 1.1), lidar_position=np.array([0.0, 0.0, 2.3]))
    best = fit_pose_search(corr, size, **kw)
    assert abs(best.checks["hfovSearch"]["best"] - 100.0) <= 4.0 and best.inliers == 16
    assert np.linalg.norm(best.centre() - np.array([0.3, 0.05, 2.3])) < 0.1


def test_a_slanted_plane_that_dips_under_the_floor_is_not_the_floor():
    """15-10, the desk with the axis level at 2.3 m: a slanted surface (here a ramp rising away from the
    lidar) extends under the floor at the lidar's foot, so 'the lowest plane' picked it (26-30 degrees,
    2.2-2.6 m). The floor has nothing under it; that slanted plane has the floor beyond it under it."""
    mount = Mount.axis_to_street_cable_up(0.0, 0.0, 2.3)
    rng = np.random.default_rng(5)
    floor = np.c_[rng.uniform(-2.5, 2.5, 6000), rng.uniform(0.3, 4.5, 6000), np.zeros(6000)]
    y = rng.uniform(2.0, 3.0, 3000)
    ramp = np.c_[rng.uniform(-1.0, 1.0, 3000), y, (y - 2.0) * math.tan(math.radians(28))]
    wall = np.c_[rng.uniform(-2.5, 2.5, 3000), np.full(3000, -0.3), rng.uniform(0.0, 2.6, 3000)]
    w = np.concatenate([floor, ramp, wall]) + rng.normal(0, 0.01, (12000, 3))
    fit = fit_floor(mount.to_sensor(w), up_hint_sensor=UP_HINTS["axisToStreetCableUp"])
    assert fit is not None and fit.height == pytest.approx(2.3, abs=0.02) and fit.tilt_deg < 2.0
    assert fit.below <= 0.01 * fit.inliers
