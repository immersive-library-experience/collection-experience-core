"""Intent engine tests with synthetic hands (no MediaPipe needed)."""
import numpy as np

from collectionkit_sensors.config import Config
from collectionkit_sensors.hands import HandObs
from collectionkit_sensors.intents import IntentEngine


def hand(x: float, y: float, pinch: float = 1.0, size: float = 0.10, gesture: str = "") -> HandObs:
    """Synthetic hand: index tip at (x, y); wrist below; thumb tip at pinch*size from index."""
    lm = np.zeros((21, 3), dtype=np.float32)
    lm[:] = (x, y + size, 0)                # unused landmarks sit on the palm (inside the frame)
    lm[8] = (x, y, 0)                       # index tip
    lm[0] = (x, y + 2 * size, 0)            # wrist
    lm[9] = (x, y + size, 0)                # middle MCP → hand size == `size`
    lm[5] = (x - 0.2 * size, y + size, 0)
    lm[17] = (x + 0.2 * size, y + size, 0)
    lm[4] = (x + pinch * size, y, 0)        # thumb tip
    return HandObs("Right", 0.9, lm, None, gesture, 0.9 if gesture else 0.0)


def cfg():
    c = Config()
    c.grab_hold_s = 0.0          # the mechanics tests pinch and expect the grab at once; the hold has its own test
    c.mirror = False
    c.smoothing_min_cutoff = 1e6   # effectively no smoothing in tests
    return c


def addrs(msgs):
    return [a for a, _ in msgs]


def find(msgs, addr):
    return [args for a, args in msgs if a == addr]


def test_cursor_maps_through_box_and_present_events():
    e = IntentEngine(cfg())
    m = e.update([hand(0.15, 0.15)], 0.0)
    assert ("/hand/0/present", [1]) in m
    u, v = find(m, "/hand/0/cursor")[0]
    assert abs(u) < 1e-4 and abs(v) < 1e-4
    m = e.update([hand(0.85, 0.85)], 0.05)
    u, v = find(m, "/hand/0/cursor")[0]
    assert abs(u - 1) < 1e-4 and abs(v - 1) < 1e-4
    # hand disappears → present 0 after hold time (0.5 s)
    e.update([], 0.1)
    m = e.update([], 0.7)
    assert ("/hand/0/present", [0]) in m


def test_pinch_grab_drag_release_and_swipe():
    e = IntentEngine(cfg())
    e.update([hand(0.5, 0.5, pinch=1.0)], 0.0)
    m = e.update([hand(0.5, 0.5, pinch=0.2)], 0.02)
    assert ("/intent/grab", [1, 0]) in m
    m = e.update([hand(0.6, 0.5, pinch=0.2)], 0.04)
    d = find(m, "/intent/drag")[0]
    assert d[0] > 0.1 and abs(d[1]) < 1e-6          # moved right in cursor units
    # release with high rightward velocity → swipe +1
    m = e.update([hand(0.7, 0.5, pinch=1.0)], 0.06)
    assert ("/intent/grab", [0, 0]) in m
    assert ("/intent/swipe", [1, 0]) in m


def test_dwell_selects_after_hold_and_rearms_on_move():
    c = cfg()
    c.dwell_seconds = 0.5
    e = IntentEngine(c)
    t = 0.0
    sel = []
    while t < 1.0:
        sel += find(e.update([hand(0.5, 0.5)], t), "/intent/select")
        t += 0.05
    assert len(sel) == 1 and sel[0][2] == "dwell"
    # holding still longer does not re-fire
    for _ in range(10):
        t += 0.05
        sel += find(e.update([hand(0.5, 0.5)], t), "/intent/select")
    assert len(sel) == 1
    # move away, then hold again → fires again
    for _ in range(3):
        t += 0.05
        e.update([hand(0.7, 0.7)], t)
    for _ in range(14):
        t += 0.05
        sel += find(e.update([hand(0.7, 0.7)], t), "/intent/select")
    assert len(sel) == 2


def test_air_push_selects_once():
    e = IntentEngine(cfg())
    t = 0.0
    for _ in range(20):                                # settled: present > 0.4 s, window full
        e.update([hand(0.5, 0.5, size=0.10)], t)
        t += 0.03
    m = e.update([hand(0.5, 0.5, size=0.15)], t)      # hand 1.5× bigger within the window
    assert find(m, "/intent/select") and find(m, "/intent/select")[0][2] == "push"
    m = e.update([hand(0.5, 0.5, size=0.155)], t + 0.03)
    assert not find(m, "/intent/select")              # not re-armed until the hand retreats


def test_two_hand_zoom():
    e = IntentEngine(cfg())
    m = e.update([hand(0.4, 0.5, pinch=0.2), hand(0.6, 0.5, pinch=0.2)], 0.0)
    m += e.update([hand(0.4, 0.5, pinch=0.2), hand(0.6, 0.5, pinch=0.2)], 0.02)
    assert ("/intent/zoom_active", [1]) in m
    m = e.update([hand(0.3, 0.5, pinch=0.2), hand(0.7, 0.5, pinch=0.2)], 0.04)
    z = find(m, "/intent/zoom")[0]
    assert z[0] > 1.5                                   # hands moved apart → zoom in
    m = e.update([hand(0.3, 0.5, pinch=1.0), hand(0.7, 0.5, pinch=1.0)], 0.06)
    assert ("/intent/zoom_active", [0]) in m


def test_dwell_rearms_after_slow_drift():
    c = cfg()
    c.dwell_seconds = 0.5
    e = IntentEngine(c)
    t, sel = 0.0, []
    for _ in range(14):
        sel += find(e.update([hand(0.5, 0.5)], t), "/intent/select"); t += 0.05
    assert len(sel) == 1
    x = 0.5
    for _ in range(12):                      # drift away slowly: 0.01 per frame (< radius 0.03)
        x += 0.01; t += 0.05
        e.update([hand(x, 0.5)], t)
    for _ in range(14):                      # hold at the new spot → fires again
        sel += find(e.update([hand(x, 0.5)], t), "/intent/select"); t += 0.05
    assert len(sel) == 2


def test_gesture_emitted_on_change_only():
    e = IntentEngine(cfg())
    m = e.update([hand(0.5, 0.5, gesture="Open_Palm")], 0.0)
    assert find(m, "/hand/0/gesture")[0][0] == "Open_Palm"
    m = e.update([hand(0.5, 0.5, gesture="Open_Palm")], 0.02)
    assert not find(m, "/hand/0/gesture")
    m = e.update([hand(0.5, 0.5)], 0.04)
    assert find(m, "/hand/0/gesture")[0][0] == "None"


def test_primary_leaving_does_not_steal_secondary():
    """Two hands; the primary (slot 0) leaves the frame — slot 1 must keep its own hand."""
    e = IntentEngine(cfg())
    e.update([hand(0.3, 0.5), hand(0.7, 0.5)], 0.0)
    e.update([hand(0.3, 0.5), hand(0.7, 0.5)], 0.02)
    assert e.hands[0].present and e.hands[1].present
    m = e.update([hand(0.7, 0.5)], 0.04)             # only the right hand remains
    assert abs(e.hands[1].u - find(m, "/hand/1/cursor")[0][0]) < 1e-6
    assert not find(m, "/hand/0/cursor")            # slot 0 did not jump onto slot 1's hand
    m = e.update([hand(0.7, 0.5)], 0.7)
    assert ("/hand/0/present", [0]) in m


def test_no_drag_while_zooming():
    e = IntentEngine(cfg())
    e.update([hand(0.4, 0.5, pinch=0.2), hand(0.6, 0.5, pinch=0.2)], 0.0)
    m = e.update([hand(0.35, 0.5, pinch=0.2), hand(0.65, 0.5, pinch=0.2)], 0.02)
    assert find(m, "/intent/zoom") and not find(m, "/intent/drag")


def test_swipe_velocity_is_one_frame():
    e = IntentEngine(cfg())
    x, t = 0.3, 0.0
    e.update([hand(x, 0.5, pinch=0.2)], t)
    for _ in range(10):                             # steady 0.7 units/s in cursor space (box 0.7 wide)
        t += 0.05; x += 0.05 * 0.7 * 0.7
        e.update([hand(x, 0.5, pinch=0.2)], t)
    assert abs(e.hands[0].vel_u - 0.7) < 0.05


def test_air_push_not_on_entry_or_partial_hand():
    e = IntentEngine(cfg())
    t = 0.0
    m = e.update([hand(0.5, 0.5, size=0.06)], t)       # hand appears small at the edge …
    for i in range(6):                                  # … and "grows" within 0.2 s (sliding in)
        t += 0.03
        m = e.update([hand(0.5, 0.5, size=0.06 + 0.01 * i)], t)
    assert not find(m, "/intent/select")
    # a partial hand (landmarks touching the border) never pushes even when settled
    e2 = IntentEngine(cfg())
    t = 0.0
    for _ in range(20):
        e2.update([hand(0.5, 0.99, size=0.10)], t); t += 0.03
    m = e2.update([hand(0.5, 0.99, size=0.15)], t)
    assert not find(m, "/intent/select")


def test_push_then_still_does_not_double_select_with_dwell():
    e = IntentEngine(cfg())                                 # dwell 0.8 s
    t = 0.0
    for _ in range(20):                                     # 0.6 s still: settled, dwell not yet fired
        e.update([hand(0.5, 0.5, size=0.10)], t); t += 0.03
    m = e.update([hand(0.5, 0.5, size=0.15)], t)          # push select
    assert find(m, "/intent/select")[0][2] == "push"
    sel = []
    for _ in range(50):                                     # keep still 1.5 s at the same spot
        t += 0.03; sel += find(e.update([hand(0.5, 0.5, size=0.15)], t), "/intent/select")
    assert sel == []                                        # no dwell double-select
    for _ in range(5):                                      # move away → dwell can select again
        t += 0.03; e.update([hand(0.7, 0.7, size=0.15)], t)
    for _ in range(35):
        t += 0.03; sel += find(e.update([hand(0.7, 0.7, size=0.15)], t), "/intent/select")
    assert len(sel) == 1 and sel[0][2] == "dwell"


def test_grab_needs_a_held_pinch():
    # A pinch-like pose passing by (a hand resting at the chin) must not start a drag: the
    # pinch has to hold for grab_hold_s before the grab begins
    c = Config()
    assert c.grab_hold_s > 0
    e = IntentEngine(c)
    m = e.update([hand(0.5, 0.5, pinch=0.2)], 0.0)
    assert not find(m, "/intent/grab")
    m = e.update([hand(0.5, 0.5, pinch=0.2)], 0.05)
    assert not find(m, "/intent/grab")
    m = e.update([hand(0.5, 0.5, pinch=0.2)], c.grab_hold_s + 0.02)
    assert find(m, "/intent/grab")
    # letting go in between resets the clock
    e2 = IntentEngine(c)
    e2.update([hand(0.5, 0.5, pinch=0.2)], 0.0)
    e2.update([hand(0.5, 0.5, pinch=0.9)], 0.05)
    m = e2.update([hand(0.5, 0.5, pinch=0.2)], 0.2)
    assert not find(m, "/intent/grab")
