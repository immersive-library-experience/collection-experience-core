import numpy as np
import pytest

from collectionkit_sensors.mid360_sim import ArmPose, SimMid360, SimPerson, body_spheres
from collectionkit_sensors.pointcloud import (Background, BodyModel, Mount, Pipeline, Roi, Screen, Track, Tracker,
                                              blobs, measure, pointing_uv)


def test_the_planned_mount_maps_sensor_axes_onto_the_window():
    m = Mount.axis_to_street(0.0, 0.6, 3.4)
    # the sensor's +x points up, +z into the street, -y to the right as the visitor sees it
    assert np.allclose(m.to_world(np.array([[1.0, 0, 0]])), [[0.0, 0.6, 4.4]])
    assert np.allclose(m.to_world(np.array([[0, 0, 2.0]])), [[0.0, 2.6, 3.4]])
    assert np.allclose(m.to_world(np.array([[0, -1.0, 0]])), [[1.0, 0.6, 3.4]])
    w = np.array([[0.3, 1.5, 1.2], [-2.0, 4.0, 0.1]])
    assert np.allclose(m.to_world(m.to_sensor(w)), w)
    assert np.allclose(Mount.from_dict({"position": [0.1, 0.5, 3.3]}).t, [0.1, 0.5, 3.3])
    assert np.allclose(Mount.from_dict(m.to_dict()).rows, m.rows)
    with pytest.raises(ValueError):
        Mount.from_dict({"preset": "upsideDown"})


def test_screen_positions_and_the_pointing_ray():
    s = Screen()
    assert s.uv(*s.point(0.25, 0.75)) == pytest.approx((0.25, 0.75))
    eye = np.array([0.0, 1.4, 1.6])
    u, v = pointing_uv(eye, np.array([0.0, 1.0, 1.6]), s)          # straight ahead, level
    assert u == pytest.approx(0.5) and v == pytest.approx((2.04 - 1.6) / 1.18)
    u, v = pointing_uv(eye, np.array([0.1, 1.0, 1.5]), s)          # a quarter: 0.35 m right, 0.35 m lower at the glass
    assert s.point(u, v) == pytest.approx((0.35, 1.25))
    assert pointing_uv(eye, np.array([0.0, 1.35, 1.6]), s) is None   # hardly in front of the eye
    assert pointing_uv(eye, np.array([0.0, 1.8, 1.6]), s) is None    # behind


def test_the_background_learns_the_street_but_not_a_visitor():
    roi = Roi()
    bg = Background(roi, warmup=1.0, tau=5.0)
    rng = np.random.default_rng(1)
    pole = np.c_[rng.normal(2.0, 0.02, 200), rng.normal(3.0, 0.02, 200), rng.uniform(0.1, 2.4, 200)]
    t = 0.0
    for _ in range(20):
        fg = bg.update(pole, t); t += 0.1
    assert not bg.learning(t) and fg.mean() < 0.05
    person = np.c_[rng.normal(0.0, 0.1, 150), rng.normal(1.5, 0.1, 150), rng.uniform(0.1, 1.7, 150)]
    pts = np.concatenate([pole, person])
    for _ in range(600):                                          # a minute standing still, protected
        fg = bg.update(pts, t, protect=[(0.0, 1.5)]); t += 0.1
    assert fg[len(pole):].mean() > 0.95 and fg[:len(pole)].mean() < 0.05
    for _ in range(300):                                          # not protected: absorbed in time
        fg = bg.update(pts, t); t += 0.1
    assert fg[len(pole):].mean() < 0.5


def test_blobs_are_people_sized():
    rng = np.random.default_rng(2)
    a = np.c_[rng.normal(-1.0, 0.12, 200), rng.normal(1.5, 0.1, 200), rng.uniform(0.3, 1.75, 200)]
    b = np.c_[rng.normal(1.0, 0.12, 200), rng.normal(2.5, 0.1, 200), rng.uniform(0.3, 1.6, 200)]
    bench = np.c_[rng.uniform(-2, -1.5, 100), rng.uniform(3, 3.4, 100), rng.uniform(0.3, 0.5, 100)]
    out = blobs(np.concatenate([a, b, bench]))
    assert sorted(len(i) for i in out) == [200, 200]
    def person(x, depth=0.1):                                     # a body and a head on it (the split looks for heads)
        body = np.c_[rng.normal(x, 0.12, 170), rng.normal(1.5, depth, 170), rng.uniform(0.3, 1.5, 170)]
        head = np.c_[rng.normal(x, 0.05, 30), rng.normal(1.5, 0.05, 30), rng.uniform(1.5, 1.75, 30)]
        return np.concatenate([body, head])
    pair = np.concatenate([person(-1.0), person(-0.4)])           # shoulder to shoulder: one blob, split in two
    out = blobs(pair)
    assert len(out) == 2 and all(abs(len(i) - 200) < 30 for i in out)
    seated = person(0.0, depth=0.05)                              # one person, an arm held out 0.6 m towards the glass:
    arm = np.c_[rng.normal(0.15, 0.03, 40), np.linspace(1.4, 0.8, 40), rng.normal(1.15, 0.02, 40)]
    lap = np.c_[rng.normal(0.0, 0.1, 30), rng.uniform(1.0, 1.3, 30), rng.uniform(0.45, 0.6, 30)]
    one = np.concatenate([seated, arm, lap])
    assert len(blobs(one, split_width=0.6, min_height=9.0)) == 0   # (sanity: no blob is tall enough)
    out = blobs(one, split_width=0.6)
    assert len(out) == 1                                          # its arm is no second person (20-10)


def sample_body(p: SimPerson, n: int = 800, seed: int = 3) -> np.ndarray:
    """Points on the outer surface of the simulated body that face up or towards the glass, evenly
    spread like a lidar from above and in front sees it; no lidar noise."""
    rng = np.random.default_rng(seed)
    spheres = body_spheres(p, Screen())
    c = np.array([s[0] for s in spheres])
    r = np.array([s[1] for s in spheres])
    pts = []
    for ci, ri in spheres:
        d = rng.normal(size=(max(4, int(n * ri * ri / 0.02)), 3))
        d /= np.linalg.norm(d, axis=1)[:, None]
        pts.append(ci + d[(d[:, 2] > -0.2) & (d[:, 1] < 0.3)] * ri)
    pts = np.concatenate(pts)
    inside = (np.linalg.norm(pts[:, None, :] - c[None, :, :], axis=2) < r[None, :] - 1e-4).any(axis=1)
    return pts[~inside]


def test_a_body_has_a_head_axis_a_height_and_the_pointing_arm():
    p = SimPerson("A", 0.3, 1.5)
    p.right = ArmPose("point", 0.7, 0.4)
    b = measure(sample_body(p))
    assert b.x == pytest.approx(0.3, abs=0.04) and b.y == pytest.approx(1.48, abs=0.05)
    assert b.height == pytest.approx(1.75, abs=0.04)
    out = [a for a in b.arms if a.forward > 0.15]
    assert len(out) == 1 and out[0].side == 1
    u, v = pointing_uv(b.eye, out[0].hand, Screen())
    assert u == pytest.approx(0.7, abs=0.06) and v == pytest.approx(0.4, abs=0.08)


def test_a_chair_behind_someone_is_no_second_person():
    """Titus 21-10: the desk chair behind him came and went as a 'person' with an 'arm' in mid-air."""
    rng = np.random.default_rng(7)
    body = np.c_[rng.normal(0.0, 0.12, 300), rng.normal(0.6, 0.06, 300), rng.uniform(0.3, 1.25, 300)]
    head = np.c_[rng.normal(0.0, 0.05, 60), rng.normal(0.6, 0.05, 60), rng.uniform(1.25, 1.42, 60)]
    person = np.concatenate([body, head])
    seat = np.c_[rng.uniform(-0.25, 0.25, 120), rng.uniform(1.0, 1.2, 120), rng.uniform(0.35, 0.55, 120)]
    back = np.c_[rng.uniform(-0.25, 0.25, 120), rng.normal(1.15, 0.02, 120), rng.uniform(0.6, 1.12, 120)]   # a bar on top
    chair = np.concatenate([seat, back])
    out = blobs(np.concatenate([person, chair]))
    assert len(out) == 1 and len(out[0]) == len(person)
    assert len(blobs(chair)) == 1                                # alone (nobody in front) it stays
    kid = np.concatenate([np.c_[rng.normal(0.0, 0.1, 150), rng.normal(0.0, 0.05, 150), rng.uniform(0.3, 1.0, 150)],
                          np.c_[rng.normal(0.0, 0.05, 40), rng.normal(0.0, 0.04, 40), rng.uniform(1.0, 1.15, 40)]])
    far = person + [0.0, 0.55, 0.0]
    assert len(blobs(np.concatenate([kid + [0.0, 0.3, 0.0], far]))) == 2      # a small visitor in front stays
    assert len(blobs(np.concatenate([person, kid + [0.0, 1.15, 0.0]]))) == 1  # behind someone: ignored (Titus)


def test_only_side_by_side_is_tried_as_two_people():
    """21-10, 132511: leaning in with an arm out, the blob was split front to back into two 'persons' with a head
    each, and the tracker gave his id to the back half (3 user switches; 0 now)."""
    rng = np.random.default_rng(3)
    lean = np.c_[rng.normal(0.0, 0.08, 600), rng.uniform(0.2, 1.25, 600), rng.uniform(0.3, 1.42, 600)]
    assert len(blobs(lean)) == 1
    pair = np.c_[lean[:, 1] - 0.72, rng.normal(0.8, 0.08, 600), lean[:, 2]]     # the same turned sideways
    assert len(blobs(pair)) == 2


def test_the_hand_can_be_carried_on_along_the_arm():
    """20-10, S3 benchmark: the lidar's arm end lies short of the fingertip along the arm (body.handExtend)."""
    p = SimPerson("A", 0.0, 1.5, right=ArmPose("point", 0.3, 0.4))
    pts = sample_body(p)
    a0 = measure(pts).arms[0]
    a1 = measure(pts, BodyModel(hand_extend=0.08)).arms[0]
    along = (a0.hand - a0.shoulder) / np.linalg.norm(a0.hand - a0.shoulder)
    assert np.allclose(a1.hand - a0.hand, 0.08 * along, atol=1e-9) and a1.reach == pytest.approx(a0.reach + 0.08)
    assert np.allclose(a1.end, a0.hand)                              # the montage keeps the measured fist
    assert BodyModel.from_dict({"handExtend": 0.08}).hand_extend == 0.08


def test_only_a_hand_in_front_of_the_eye_makes_an_arm():
    """Titus 21-10 (desk): knees, thighs and the armrest of someone seated were 'arms' (55 % of them), and an arm
    hanging down too; none of them points, and they put pluses everywhere in the camera image."""
    p = SimPerson("A", 0.0, 1.5, right=ArmPose("point", 0.3, 0.4))
    rng = np.random.default_rng(5)
    rest = np.c_[rng.uniform(0.28, 0.42, 30), rng.uniform(1.70, 1.85, 30), rng.uniform(0.95, 1.10, 30)]   # an armrest
    pts = np.concatenate([sample_body(p), rest])
    assert len(measure(pts, BodyModel(eye_ahead=-10.0)).arms) == 3       # the pointing arm, the hanging one, the armrest
    b = measure(pts)
    assert len(b.arms) == 1 and b.eye[1] - b.arms[0].hand[1] > 0.2
    assert BodyModel.from_dict({"eyeAhead": 0.1}).eye_ahead == 0.1


def test_a_still_person_takes_only_earlier_points_next_to_his_own():
    """21-10 (desk): seated 0.6-0.8 m from the screens, the earlier frames' sparse returns from their surface joined
    him (everything within 0.9 m of his middle did) and became 'arms' of 3-6 points that pointed."""
    from collectionkit_sensors.pointcloud import Track
    pipe = Pipeline(Mount.axis_to_street(0.0, 0.6, 3.4), Roi(), accumulate=3)
    p = SimPerson("A", 0.0, 0.7, right=ArmPose("point", 0.5, 0.5))
    now_pts, old_pts = sample_body(p, seed=1), sample_body(p, seed=2)
    glass = np.c_[np.linspace(-0.1, 0.1, 5), np.full(5, -0.04), np.linspace(0.85, 0.95, 5)]
    pipe.tracker.slots[0] = Track(0, 0, 0.0, 0.7, 0.0, 0.0)
    pipe.recent.append(np.concatenate([old_pts, glass]))
    pipe.recent_t.append(np.zeros(len(old_pts) + len(glass)))
    (g, _), = pipe._with_past([(now_pts, np.ones(len(now_pts)))])
    assert len(g) > len(now_pts) + 0.9 * len(old_pts)          # his own earlier points come along
    assert g[:, 1].min() > 0.0                                 # the screens' surface does not


def test_the_far_tip_takes_the_points_reaching_furthest_along_the_arm():
    """21-10, the lab's 'verste punt': of the person's points near the arm's end, the three furthest out."""
    p = SimPerson("A", 0.0, 1.5, right=ArmPose("point", 0.3, 0.4))
    pts = sample_body(p)
    head, far = measure(pts).arms[0], measure(pts, BodyModel(tip="far")).arms[0]
    u = (head.hand - far.shoulder) / np.linalg.norm(head.hand - far.shoulder)
    along = (pts - far.shoulder) @ u
    near = np.linalg.norm(pts - head.hand, axis=1) <= 0.25
    assert (far.hand - far.shoulder) @ u >= np.sort(along[near])[-3] - 1e-9      # among the three furthest out
    assert far.reach > head.reach and BodyModel.from_dict({"tip": "far"}).tip == "far"


def test_an_arm_keeps_its_shoulder_until_the_other_side_wins_five_of_seven_frames(monkeypatch):
    """Titus 21-10: hand and shoulder stood still, the line between them swapped sides (154318: 105 swaps a
    minute, 46 for one frame; with the memory 24 and 2, and the side right against the camera 88 -> 93 %)."""
    import collectionkit_sensors.pointcloud as pc
    from collectionkit_sensors.pointcloud import Arm, Body, Track, _hold_sides
    monkeypatch.setattr(pc, "ARM_CONFIRM", 1)                   # every frame's arm shows: the sides alone
    m = BodyModel(hand_extend=0.06)
    shoulders = {1: np.array([0.19, 0.6, 1.15]), -1: np.array([-0.19, 0.6, 1.15])}
    end = np.array([0.05, 0.25, 1.1])
    track = Track(0, 0, 0.0, 0.6, 0.0, 0.0)
    held = []
    for k, side in enumerate([1, 1, -1, 1, -1, -1, -1, -1]):
        sh = shoulders[side]
        arm = Arm(side, sh, end + 0.06 * (end - sh) / np.linalg.norm(end - sh), 0.4, 0.35, 30, None, end.copy(), 0.2)
        track.body = Body(0.0, 0.6, 1.4, np.array([0.0, 0.59, 1.3]), [arm], 300, shoulders=shoulders)
        _hold_sides(track, 0.1 * k, m)
        a = track.body.arms[0]
        held.append(a.side)
        assert np.allclose(a.shoulder, shoulders[a.side]) and np.allclose(a.end, end)
    assert held == [1, 1, 1, 1, 1, 1, 1, -1]     # one frame is no swap; five of the last seven are
    # two followed hands do not share a shoulder: both measured right, the one more to the left gets the left
    track = Track(1, 0, 0.0, 0.6, 0.0, 0.0)
    ends = [np.array([0.15, 0.25, 1.1]), np.array([-0.05, 0.25, 1.1])]
    arms = [Arm(1, shoulders[1], e.copy(), 0.4, 0.35, 30, None, e.copy()) for e in ends]
    track.body = Body(0.0, 0.6, 1.4, np.array([0.0, 0.59, 1.3]), arms, 300, shoulders=shoulders)
    _hold_sides(track, 0.0, m)
    assert sorted((a.side, round(float(a.end[0]), 2)) for a in track.body.arms) == [(-1, -0.05), (1, 0.15)]


def test_an_arm_takes_its_side_from_the_evidence_and_keeps_it_through_a_crossing(monkeypatch):
    """Lab 22-10: the measured side was 82-88 % right, its errors nearly all false crossings; the position was right
    whenever nobody crossed, and at real crossings (a sure arm line) the vote of 21-10 broke (154318: 24 broken)."""
    import collectionkit_sensors.pointcloud as pc
    from collectionkit_sensors.pointcloud import Arm, Body, Track, _hold_sides
    monkeypatch.setattr(pc, "ARM_CONFIRM", 1)
    m = BodyModel()
    shoulders = {1: np.array([0.19, 0.6, 1.15]), -1: np.array([-0.19, 0.6, 1.15])}

    def frame(track, k, x, measured, margin=0.0):
        end = np.array([x, 0.25, 1.1])
        sh = shoulders[measured]
        track.body = Body(0.0, 0.6, 1.4, np.array([0.0, 0.59, 1.3]),
                          [Arm(measured, sh, end.copy(), 0.4, 0.35, 30, None, end.copy(), margin)], 300, shoulders=shoulders)
        _hold_sides(track, 0.1 * k, m)
        return track.body.arms[0].side
    right = Track(0, 0, 0.0, 0.6, 0.0, 0.0)          # on the right; an unsure arm line says left now and then
    assert [frame(right, k, 0.25, s) for k, s in enumerate([-1, 1, -1, -1, -1, -1, -1, -1])] == [1] * 8
    cross = Track(1, 0, 0.0, 0.6, 0.0, 0.0)          # the right hand reaches across to the left: a sure arm line
    assert [frame(cross, k, x, 1, 0.5) for k, x in enumerate([0.25, 0.15, 0.0, -0.15, -0.25, -0.3, -0.3, -0.3])] == [1] * 8
    middle = Track(3, 0, 0.0, 0.6, 0.0, 0.0)         # 121727: born on the left, then in the middle with a sure right line
    assert [frame(middle, k, x, -1 if k == 0 else 1, 0.0 if k == 0 else 0.5)
            for k, x in enumerate([-0.2] + [0.03] * 7)][-1] == 1
    fast = Track(4, 0, 0.0, 0.6, 0.0, 0.0)           # a real crossing begins: two frames of a sure line (not a split)
    assert [frame(fast, k, x, -1 if k >= 3 else 1, 0.5) for k, x in enumerate([0.25, 0.25, 0.25, 0.25, 0.25])] == [1, 1, 1, 1, -1]
    wrong = Track(2, 0, 0.0, 0.6, 0.0, 0.0)          # born in the middle measured right, then plainly a left hand
    assert [frame(wrong, k, x, -1 if k else 1) for k, x in enumerate([0.0] + [-0.25] * 7)][-1] == -1


def test_a_tip_falling_back_to_the_wrist_is_held_and_a_jump_keeps_the_arm():
    """Styling session 22-10: in 150901 10 of 11 hand jumps over 10 cm were a tip falling back to the wrist for a
    frame; and 70-84 % of the arms the 2-frame confirm hid were an end that jumped further than 0.25 m (lab)."""
    from collectionkit_sensors.pointcloud import ARM_CONFIRM, Arm, Body, Track, _hold_sides
    m = BodyModel()
    shoulders = {1: np.array([0.19, 0.6, 1.15]), -1: np.array([-0.19, 0.6, 1.15])}
    track = Track(0, 0, 0.0, 0.6, 0.0, 0.0)

    def frame(k, y):
        end = np.array([0.25, y, 1.1])
        track.body = Body(0.0, 0.6, 1.4, np.array([0.0, 0.59, 1.3]), [Arm(1, shoulders[1], end.copy(), 0.4, 0.35, 30, None, end.copy())],
                          300, shoulders=shoulders)
        _hold_sides(track, 0.1 * k, m)
        return [round(float(a.end[1]), 2) for a in track.body.arms]
    seen = [frame(k, y) for k, y in enumerate([0.25, 0.25, 0.25, 0.45, 0.25, 0.6, 0.62])]
    assert ARM_CONFIRM == 2 and seen[1] == [0.25] and seen[3] == [0.25]     # held where it was for the fallen frame
    assert seen[4] == [0.25] and seen[6] == [0.62]                          # a jump of 0.35 m keeps the arm (no gap)


def test_an_arm_shows_after_two_frames_and_is_kept_through_a_short_dropout():
    """Titus 22-10, flicker: 140409 had 52 arms a minute that lived 1-2 frames and 59 gaps of 1-2 frames
    (now 12 and 12)."""
    from collectionkit_sensors.pointcloud import ARM_HOLD, Arm, Body, Track, _hold_sides
    m = BodyModel()
    shoulders = {1: np.array([0.19, 0.6, 1.15]), -1: np.array([-0.19, 0.6, 1.15])}
    end = np.array([0.15, 0.25, 1.1])
    track = Track(0, 0, 0.0, 0.6, 0.0, 0.0)

    def frame(t, seen):
        arms = [Arm(1, shoulders[1], end.copy(), 0.4, 0.35, 30, None, end.copy())] if seen else []
        track.body = Body(0.0, 0.6, 1.4, np.array([0.0, 0.59, 1.3]), arms, 300, shoulders=shoulders)
        _hold_sides(track, t, m)
        return len(track.body.arms)
    assert [frame(0.0, True), frame(0.1, True), frame(0.2, False), frame(0.1 + ARM_HOLD + 0.05, False)] == [0, 1, 1, 0]


def test_two_hands_close_together_are_split_from_the_front_and_keep_their_shoulders():
    """22-10: two hands close together made one arm; the shoulder-line split cut single bent arms in two instead.
    Now the hands are found at the front (towards the glass) and the shoulders only say which is which."""
    from collectionkit_sensors.pointcloud import _two_hands
    rng = np.random.default_rng(11)
    shoulders = {1: np.array([0.19, 0.6, 1.15]), -1: np.array([-0.19, 0.6, 1.15])}

    def arm(sh, tip, n=40):
        t = rng.uniform(0.0, 1.0, n)[:, None]
        return sh + t * (tip - sh) + rng.normal(0.0, 0.01, (n, 3))
    tl, tr = np.array([-0.09, 0.25, 1.05]), np.array([0.09, 0.25, 1.05])
    straight = np.concatenate([arm(shoulders[-1], tl), arm(shoulders[1], tr)])
    two = _two_hands(straight, shoulders)
    assert two is not None and [s for s, *_ in two] == [-1, 1] and all(m > 0 for _, _, m, _ in two)
    cl, cr = np.array([-0.15, 0.10, 1.05]), np.array([0.15, 0.10, 1.05])          # crossed, the arms crossing behind the
    crossed = np.concatenate([arm(shoulders[1], cl), arm(shoulders[-1], cr)])      # hands (each hand on the other side)
    two = _two_hands(crossed, shoulders)
    assert two is not None and [s for s, *_ in two] == [1, -1]
    bent = np.concatenate([arm(shoulders[1], np.array([0.25, 0.45, 0.95]), 30),        # upper arm out, forearm in
                           arm(np.array([0.25, 0.45, 0.95]), np.array([0.05, 0.25, 1.05]), 30)])
    assert _two_hands(bent, shoulders) is None
    close = np.concatenate([arm(shoulders[-1], tl + [0.05, 0, 0]), arm(shoulders[1], tr - [0.05, 0, 0])])
    assert _two_hands(close, shoulders) is None                                      # touching: one arm


def test_a_carried_on_hand_stops_at_the_glass():
    """21-10: a hand at the glass carried on along the arm went through it, and its plus below the screens."""
    p = SimPerson("B", 0.0, 0.45, right=ArmPose("point", 0.5, 0.5))
    a = measure(sample_body(p), BodyModel(hand_extend=0.5)).arms[0]
    assert a.end[1] > 0.03 and a.hand[1] == pytest.approx(0.0, abs=1e-9)


def test_an_arm_across_the_body_is_still_the_right_one_and_two_arms_side_by_side_are_two():
    p = SimPerson("A", 0.0, 1.5)
    p.right = ArmPose("point", 0.3, 0.4)
    b = measure(sample_body(p))
    out = [a for a in b.arms if a.forward > 0.15]
    assert len(out) == 1 and out[0].side == 1
    q = SimPerson("B", 0.0, 1.4)
    q.right, q.left = ArmPose("push", 0.65, 0.5), ArmPose("push", 0.35, 0.5)
    q.push = {1: 1.0, -1: 1.0}
    b = measure(sample_body(q))
    out = sorted((a for a in b.arms if a.forward > 0.15), key=lambda a: a.side)
    assert [a.side for a in out] == [-1, 1]
    assert out[1].hand[0] > out[0].hand[0]
    q.right, q.left = ArmPose("push", 0.55, 0.5), ArmPose("push", 0.45, 0.5)     # hands that touch: one arm (22-10)
    assert len([a for a in measure(sample_body(q)).arms if a.forward > 0.15]) == 1


def test_resting_arms_do_not_reach_forward():
    b = measure(sample_body(SimPerson("A", 0.0, 1.5)))
    assert all(a.forward < 0.1 for a in b.arms)


def test_tracks_keep_their_slot_and_need_confirmation():
    from collectionkit_sensors.pointcloud import Body
    tr = Tracker(confirm=3, lost_after=0.5)
    def body(x, y):
        return Body(x, y, 1.75, np.array([x, y - 0.07, 1.64]), [], 100)
    out = tr.update([body(0.0, 1.5)], 0.0)
    assert out == [None, None, None]
    for k in range(1, 4):
        out = tr.update([body(0.01 * k, 1.5), body(1.5, 2.5)], 0.1 * k)
    assert out[0] is not None and out[0].id == 0 and out[1] is not None and out[1].id == 1
    out = tr.update([body(1.52, 2.5)], 0.4)                       # the first one is not seen for a moment
    assert out[0] is not None and out[1].x == pytest.approx(1.5, abs=0.05)
    out = tr.update([body(1.54, 2.5)], 1.0)
    assert out[0] is None and out[1] is not None


def test_the_pipeline_finds_a_simulated_visitor():
    mount = Mount.axis_to_street(0.0, 0.6, 3.4)
    sim = SimMid360(mount, Screen(), None, rays=20000, seed=5)
    pipe = Pipeline(mount, Roi(), model=BodyModel())
    t = 0.0
    for _ in range(35):                                           # the empty street first
        pipe.process(sim.frame(t), t); t += 0.1
    sim.set_manual(SimPerson("A", -0.6, 1.8, height=1.62))
    for _ in range(10):
        res = pipe.process(sim.frame(t), t); t += 0.1
    tracks = [x for x in res.tracks if x is not None]
    assert len(tracks) == 1
    assert tracks[0].x == pytest.approx(-0.6, abs=0.08) and tracks[0].y == pytest.approx(1.75, abs=0.1)
    assert tracks[0].body.height == pytest.approx(1.62, abs=0.06)
    assert res.foreground.sum() < 600                             # the street itself is background


@pytest.mark.parametrize("how", ["taken over", "put there", "tracked"])
def test_a_piece_of_the_room_is_no_person_and_the_room_learns_it(how):
    """25-10 (desk): furniture moved in front of the sloped wall after the room was learnt, a surface revealed after the
    room was taken over, the chair pushed back: each became a track, and that track's protectRadius kept the room from
    ever learning it ('phantoms' for whole recordings). Its points all lie next to learnt room; a visitor stands free.
    A still piece starts no track (here: a board against a facade, there when a room learnt without it is taken over),
    and a track on it (one that appeared at once, or was there before) does not protect it: the room learns it."""
    from collectionkit_sensors.pointcloud import Track
    mount = Mount.axis_to_street(0.0, 0.6, 3.4)
    rng = np.random.default_rng(11)

    def wall():                                                   # 3 m out, hit all over in every frame
        return np.c_[rng.uniform(-2.0, 2.0, 4000), rng.normal(3.0, 0.01, 4000), rng.uniform(0.1, 2.4, 4000)]

    def board():                                                  # 10 cm in front of it
        return np.c_[rng.uniform(1.0, 1.5, 300), rng.normal(2.9, 0.01, 300), rng.uniform(0.1, 1.2, 300)]

    pipe = Pipeline(mount, Roi(), Background(Roi(), warmup=1.0, tau=5.0))
    t = 0.0
    for _ in range(20):
        pipe.process(mount.to_sensor(wall()), t); t += 0.1
    if how == "taken over":                                       # a restart that takes over the kept room
        room = pipe.background.state()
        pipe = Pipeline(mount, Roi(), Background(Roi(), warmup=1.0, tau=5.0))
        pipe.background.restore(room, t)
    if how == "tracked":
        pipe.tracker.slots[2] = Track(99, 2, 1.25, 2.9, t - 1.0, t - 0.1, hits=10)
    person = sample_body(SimPerson("A", -0.8, 1.5))
    ids = set()
    for _ in range(60):
        res = pipe.process(mount.to_sensor(np.concatenate([wall(), board(), person])), t); t += 0.1
        ids |= {x.id for x in pipe.tracker.slots if x is not None}
    tracks = [x for x in res.tracks if x is not None]
    assert len(tracks) == 1 and tracks[0].x == pytest.approx(-0.8, abs=0.1)
    if how == "taken over":
        assert ids == {tracks[0].id}                              # the board never had a track
        assert pipe.tracker.refused > 0 and pipe.tracker.released == 0       # /state room.rulesRefused ...
    else:
        assert pipe.tracker.released == 1                         # ... and rulesReleased: the board's track, once
    pipe.tracker.reset_counts()
    assert pipe.tracker.refused == pipe.tracker.released == 0
    w, fg = res.world, res.foreground
    on_board = (w[:, 0] >= 1.0) & (w[:, 0] <= 1.5) & (w[:, 1] < 2.95)
    near_person = np.hypot(w[:, 0] + 0.8, w[:, 1] - 1.5) < 0.5
    assert fg[on_board].mean() < 0.05 and fg[near_person].mean() > 0.95   # the board is room now, the visitor is not


def test_the_room_rules_are_off_while_the_room_holds_someone():
    """Tracker.room_gate off (the service: the learnt room holds someone at head height): a still blob fully against the
    room starts a track and keeps protecting it, as before 25-10 (142801: the user in his own warm-up ghost)."""
    mount = Mount.axis_to_street(0.0, 0.6, 3.4)
    rng = np.random.default_rng(12)

    def wall():
        return np.c_[rng.uniform(-2.0, 2.0, 4000), rng.normal(3.0, 0.01, 4000), rng.uniform(0.1, 2.4, 4000)]

    def board():
        return np.c_[rng.uniform(1.0, 1.5, 300), rng.normal(2.9, 0.01, 300), rng.uniform(0.1, 1.2, 300)]

    pipe = Pipeline(mount, Roi(), Background(Roi(), warmup=1.0, tau=5.0))
    t = 0.0
    for _ in range(20):
        pipe.process(mount.to_sensor(wall()), t); t += 0.1
    pipe.tracker.room_gate = False
    for _ in range(60):
        res = pipe.process(mount.to_sensor(np.concatenate([wall(), board()])), t); t += 0.1
    tracks = [x for x in res.tracks if x is not None]
    assert len(tracks) == 1 and tracks[0].x == pytest.approx(1.25, abs=0.1) and tracks[0].room_score == 0
    w, fg = res.world, res.foreground
    on_board = (w[:, 0] >= 1.0) & (w[:, 0] <= 1.5) & (w[:, 1] < 2.95)
    assert fg[on_board].mean() > 0.95                             # protected: still foreground


def test_attached_follows_the_room():
    """Background.attached keeps one dilated room mask per frame: it must follow the room after update() and restore()."""
    roi = Roi()
    bg = Background(roi, warmup=0.2, tau=0.5, threshold=0.3)
    p = np.array([[0.0, 1.0, 1.0]])
    assert bg.attached(p) == 0.0
    t = 0.0
    for _ in range(10):                                           # a spot 0.1 m beside it becomes room
        bg.update(np.array([[0.1, 1.0, 1.0]]), t); t += 0.1
    assert bg.attached(p) == 1.0
    empty = Background(roi, warmup=0.2, tau=0.5, threshold=0.3).state()
    bg.restore(empty)
    assert bg.attached(p) == 0.0 and bg.steady(p) == 1.0          # the room and the hit history of before are gone


# v3 review 26-10: each of these kills a mutant the tests before let live
ROOM_MOUNT = Mount.axis_to_street(0.0, 0.6, 3.4)


def _room_scene(seed):
    rng = np.random.default_rng(seed)

    def wall():
        return np.c_[rng.uniform(-2.0, 2.0, 4000), rng.normal(3.0, 0.01, 4000), rng.uniform(0.1, 2.4, 4000)]

    def board(x0=1.0):
        return np.c_[rng.uniform(x0, x0 + 0.5, 300), rng.normal(2.9, 0.01, 300), rng.uniform(0.1, 1.2, 300)]
    return wall, board


def _room_learnt(wall):
    pipe = Pipeline(ROOM_MOUNT, Roi(), Background(Roi(), warmup=1.0, tau=5.0))
    t = 0.0
    for _ in range(20):
        pipe.process(ROOM_MOUNT.to_sensor(wall()), t); t += 0.1
    return pipe, t


def test_a_piece_of_the_room_beside_a_visitor_is_learnt_too():
    """The release: a track on a piece of the room within a visitor's protectRadius does not keep it foreground (the
    street simulator's board beside someone); the visitor stays foreground."""
    wall, board = _room_scene(21)
    pipe, t = _room_learnt(wall)
    pipe.tracker.slots[2] = Track(99, 2, 1.25, 2.9, t - 1.0, t - 0.1, hits=10)
    person = SimPerson("A", 0.65, 2.45)
    for k in range(300):
        res = pipe.process(ROOM_MOUNT.to_sensor(np.concatenate([wall(), board(), sample_body(person, seed=100 + k)])), t); t += 0.1
    w, fg = res.world, res.foreground
    on_board = (w[:, 0] >= 1.0) & (w[:, 0] <= 1.5) & (w[:, 1] < 2.95) & (w[:, 1] > 2.85)
    near_person = np.hypot(w[:, 0] - 0.65, w[:, 1] - 2.45) < 0.35
    assert fg[on_board].mean() < 0.05 and fg[near_person].mean() > 0.95


def test_with_the_room_rules_off_a_piece_of_a_taken_over_room_starts_a_track():
    """room_gate off also lifts the birth gate (142801: the user in his own warm-up ghost is attached and steady)."""
    wall, board = _room_scene(22)
    pipe, t = _room_learnt(wall)
    room = pipe.background.state()
    pipe = Pipeline(ROOM_MOUNT, Roi(), Background(Roi(), warmup=1.0, tau=5.0))
    pipe.background.restore(room, t)
    pipe.tracker.room_gate = False
    for _ in range(10):
        res = pipe.process(ROOM_MOUNT.to_sensor(np.concatenate([wall(), board()])), t); t += 0.1
    tracks = [x for x in res.tracks if x is not None]
    assert len(tracks) == 1 and tracks[0].x == pytest.approx(1.25, abs=0.1)


def test_a_moving_thing_against_the_room_still_starts_a_track():
    """ROOM_STEADY: attached but not steady (it moves) is no piece of the room: it starts a track."""
    wall, board = _room_scene(23)
    pipe, t = _room_learnt(wall)
    room = pipe.background.state()
    pipe = Pipeline(ROOM_MOUNT, Roi(), Background(Roi(), warmup=1.0, tau=5.0))
    pipe.background.restore(room, t)
    born = set()
    for k in range(12):
        x0 = 0.0 + 0.25 * (k % 2)                                  # jumps 25 cm back and forth along the wall
        res = pipe.process(ROOM_MOUNT.to_sensor(np.concatenate([wall(), board(x0)])), t); t += 0.1
        born |= {x.id for x in pipe.tracker.slots if x is not None}
    assert born
