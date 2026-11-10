"""The gesture grammar on bodies built by hand: an eye, and hands placed on the line from the eye to
a spot on the screens, nearer (pointing) or further out (pushed)."""
import numpy as np
import pytest

from collectionkit_sensors.arm_gestures import ArmIntents, GestureConfig
from collectionkit_sensors.pointcloud import Arm, Body, Screen

SCREEN = Screen()
EYE = np.array([0.0, 1.33, 1.64])


def arm(side: int, u: float, v: float, out: float = 0.0, eye: np.ndarray = EYE) -> Arm:
    """`out` 0 = pointing (hand 0.32 m from the eye), 1 = pushed (0.17 m further)."""
    x, z = SCREEN.point(u, v)
    d = np.array([x, 0.0, z]) - eye
    hand = eye + d / np.linalg.norm(d) * (0.32 + 0.17 * out)
    shoulder = np.array([eye[0] + side * 0.19, eye[1] + 0.07, 1.43])
    return Arm(side, shoulder, hand, float(np.linalg.norm(hand - shoulder)), float(shoulder[1] - hand[1]), 20)


def body(*arms: Arm) -> Body:
    return Body(0.0, 1.4, 1.75, EYE.copy(), list(arms), 150)


class Run:
    """Feeds frames at 10 Hz and keeps every message."""

    def __init__(self, cfg: GestureConfig | None = None) -> None:
        self.g = ArmIntents(SCREEN, cfg)
        self.t = 0.0
        self.msgs: list = []

    def frames(self, seconds: float, make, user: int | None = 7) -> list:
        out = []
        for _ in range(int(round(seconds * 10))):
            b = make(self.t) if callable(make) else make
            out += self.g.update(b, user, self.t)
            self.t += 0.1
        self.msgs += out
        return out

    def addresses(self, out: list | None = None) -> list:
        return [m[0] for m in (self.msgs if out is None else out) if m[0] not in ("/hand/0/cursor", "/intent/dwell", "/intent/drag")]


def test_pointing_gives_a_cursor_and_holding_still_selects_once():
    r = Run()
    out = r.frames(1.0, body(arm(1, 0.7, 0.4)))
    assert ("/hand/0/present", [1]) in out
    cursor = [m[1] for m in out if m[0] == "/hand/0/cursor"][-1]
    assert cursor == pytest.approx([0.7, 0.4], abs=0.01)
    out = r.frames(2.5, body(arm(1, 0.7, 0.4)))
    sel = [m for m in out if m[0] == "/intent/select"]
    assert len(sel) == 1 and sel[0][1][2] == "dwell" and sel[0][1][:2] == pytest.approx([0.7, 0.4], abs=0.01)
    dwell = [m[1][0] for m in r.msgs if m[0] == "/intent/dwell"]
    filled = dwell[:dwell.index(1.0) + 1]
    assert filled == sorted(filled)                              # the ring fills, then fires
    out = r.frames(0.5, body())
    assert ("/hand/0/present", [0]) in out


def test_a_hanging_arm_or_a_hand_behind_the_eye_points_at_nothing():
    r = Run()
    low = Arm(1, np.array([0.19, 1.4, 1.43]), np.array([0.24, 1.4, 0.8]), 0.63, 0.0, 12)
    assert r.frames(1.0, body(low)) == []
    near = arm(1, 0.5, 0.5)
    near.hand = EYE + np.array([0.05, -0.05, -0.2])               # in front of the chest, not ahead of the eye
    assert "/hand/0/present" not in r.addresses(r.frames(1.0, body(near)))


def test_a_quick_push_selects_where_the_cursor_was():
    r = Run()
    r.frames(1.0, body(arm(1, 0.3, 0.6)))
    out = r.frames(0.3, body(arm(1, 0.3, 0.6, out=1.0)))
    out += r.frames(0.6, body(arm(1, 0.3, 0.6)))
    assert r.addresses(out) == ["/intent/grab", "/intent/grab", "/intent/select"]
    sel = [m for m in out if m[0] == "/intent/select"][0][1]
    assert sel[2] == "push" and sel[:2] == pytest.approx([0.3, 0.6], abs=0.01)


def test_push_and_move_drags_through_time_and_back_releases():
    r = Run()
    r.frames(1.0, body(arm(1, 0.6, 0.5)))
    r.frames(0.3, body(arm(1, 0.6, 0.5, out=1.0)))
    out = r.frames(1.5, lambda t: body(arm(1, 0.6 - 0.3 * min(1.0, (t - 1.3) / 1.4), 0.5, out=1.0)))
    drags = [m[1] for m in out if m[0] == "/intent/drag"]
    assert len(drags) >= 10 and sum(d[0] for d in drags) == pytest.approx(drags[-1][2], abs=1e-6)
    assert drags[-1][2] < -0.2                                    # from 0.6 towards 0.3: dragged left
    out = r.frames(0.6, body(arm(1, 0.3, 0.5)))
    assert r.addresses(out) == ["/intent/grab"] and [m for m in out if m[0] == "/intent/grab"][0][1] == [0, 0]
    assert "/intent/select" not in r.addresses()


def test_a_fast_sweep_then_letting_go_is_a_swipe():
    r = Run()
    r.frames(1.0, body(arm(1, 0.8, 0.5)))
    r.frames(0.3, body(arm(1, 0.8, 0.5, out=1.0)))
    r.frames(0.2, lambda t: body(arm(1, 0.8 - 0.7 * min(1.0, (t - 1.3) / 0.2), 0.5, out=1.0)))
    out = r.frames(0.3, body(arm(1, 0.1, 0.5)))
    assert ("/intent/swipe", [-1, 0]) in out


def test_raising_the_arm_is_not_a_push():
    r = Run()
    out = r.frames(0.6, lambda t: body(arm(1, 0.5, 0.5, out=min(1.0, t / 0.4))))   # the hand still coming up and out
    out += r.frames(1.0, body(arm(1, 0.5, 0.5, out=1.0)))
    assert "/intent/grab" not in r.addresses(out)


def test_two_arms_pushed_out_zoom_without_a_select():
    r = Run()
    r.frames(1.0, body(arm(1, 0.55, 0.5), arm(-1, 0.45, 0.5)))
    r.frames(0.3, body(arm(1, 0.55, 0.5, out=1.0), arm(-1, 0.45, 0.5, out=1.0)))
    out = r.frames(1.0, lambda t: body(arm(1, 0.55 + 0.2 * min(1.0, (t - 1.3) / 0.9), 0.5, out=1.0),
                                       arm(-1, 0.45 - 0.2 * min(1.0, (t - 1.3) / 0.9), 0.5, out=1.0)))
    zooms = [m[1] for m in r.msgs if m[0] == "/intent/zoom"]
    assert ("/intent/zoom_active", [1]) in r.msgs and zooms[-1][0] > 3.0 and zooms[-1][1] == pytest.approx(0.5, abs=0.02)
    out = r.frames(0.6, body(arm(1, 0.75, 0.5), arm(-1, 0.25, 0.5)))
    assert ("/intent/zoom_active", [0]) in out
    assert "/intent/select" not in r.addresses() and "/intent/drag" not in [m[0] for m in r.msgs]


def test_two_hands_that_part_while_pushed_still_zoom():
    """Pushed together the hands look like one arm; the second one appears when they part."""
    r = Run()
    r.frames(1.0, body(arm(1, 0.5, 0.5)))
    r.frames(0.2, body(arm(1, 0.5, 0.5, out=1.0)))
    r.frames(1.0, lambda t: body(arm(1, 0.5 + 0.25 * min(1.0, (t - 1.2) / 0.8), 0.5, out=1.0),
                                 arm(-1, 0.5 - 0.25 * min(1.0, (t - 1.2) / 0.8), 0.5, out=1.0)))
    assert ("/intent/zoom_active", [1]) in r.msgs
    assert "/intent/select" not in r.addresses()


def test_an_arm_is_followed_by_its_hand_not_by_its_side():
    r = Run()
    flip = [1, -1, -1, 1, -1, 1, 1, -1, 1, -1] * 3
    k = iter(flip)
    out = r.frames(2.5, lambda t: body(arm(next(k), 0.3, 0.45)))
    assert [m for m in out if m[0] == "/intent/select"]          # the dwell was not reset by the flips
    assert r.addresses(out).count("/hand/0/present") == 1


def test_a_short_dropout_keeps_the_cursor_and_a_new_visitor_starts_clean():
    r = Run()
    r.frames(1.0, body(arm(1, 0.5, 0.5)))
    out = r.frames(0.2, body())                                  # two frames without the arm
    assert "/hand/0/present" not in r.addresses(out)
    r.frames(0.3, body(arm(1, 0.5, 0.5)))
    out = r.frames(0.1, body(arm(1, 0.5, 0.5)), user=8)         # someone else: the hand starts over
    assert [m[1] for m in out if m[0] == "/hand/0/present"] == [[0], [1]]


def test_settings_come_from_the_config_names():
    g = GestureConfig.from_dict({"dwellSeconds": 2, "pushDelta": 0.12, "twoArmZoom": False, "followGate": 0.4})
    assert g.dwell_seconds == 2.0 and g.push_delta == 0.12 and g.two_arm_zoom is False and g.follow_gate == 0.4


# ---- time instead of frames, the push from outside, the reasons (design camera + lidar §3.5) ---------
def test_at_30_hz_one_stray_frame_does_not_restart_the_dwell_ring():
    g = ArmIntents(SCREEN)
    t, sel = 0.0, []
    for i in range(int(2.4 * 30)):
        u = 0.62 if i == 25 else 0.5                    # one camera frame 12 % off: a twitch, not a move
        sel += [m for m in g.update(body(arm(1, u, 0.5)), 7, t) if m[0] == "/intent/select"]
        t += 1 / 30
    assert len(sel) == 1


def test_the_reach_smoothing_follows_time_not_frames():
    def extension_after(hz: float) -> float:
        g = ArmIntents(SCREEN)
        t = 0.0
        g.update(body(arm(1, 0.5, 0.5)), 7, t)
        while t < 0.3:
            t += 1 / hz
            g.update(body(arm(1, 0.5, 0.5, out=1.0)), 7, t)
        return g.slots[g.primary].extension
    assert extension_after(10) == pytest.approx(extension_after(30), abs=0.01)


def test_a_push_measured_elsewhere_drives_the_grab():
    """While a camera drives the cursor the hand barely moves along its ray; the lidar's hand-to-eye
    distance comes in from outside and makes the grab."""
    g = ArmIntents(SCREEN)
    t, grabs = 0.0, []
    for i in range(30):
        ext = 0.32 if i < 15 else 0.50
        grabs += [m for m in g.update(body(arm(1, 0.5, 0.5)), 7, t, ext_override={1: ext}) if m[0] == "/intent/grab"]
        t += 0.1
    assert grabs and grabs[0][1][0] == 1


def test_the_snapshot_says_why_an_arm_does_not_point():
    g = ArmIntents(SCREEN)
    low = arm(1, 0.5, 0.5)
    low.hand = np.array([0.1, 1.2, 0.7])
    g.update(body(low), 7, 0.0)
    snap = g.snapshot()
    assert snap["seen"][0]["pointing"] is False and snap["seen"][0]["why"].startswith("hand te laag")
    g.update(body(arm(1, 0.5, 0.5)), 7, 0.5)
    a = g.snapshot()["arms"][0]
    assert a["push"]["needed"] == pytest.approx(0.10) and a["why"].startswith("duw ")
