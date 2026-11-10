"""Arm gestures of the engaged visitor (Mid-360) -> the hand/intent part of the OSC contract.

The grammar is the one the gesture research settled on (docs/beeldengeluid-gebaren-onderzoek.md
§1, §2, §6), in the form a 3D lidar can see: an arm is 15-25 points, a hand 2-4, so there is no
pinch or fist, only where the arm points and how far it reaches.

    point        arm towards the screens  -> cursor where eye-through-hand meets the glass (/hand/0/*)
    hold still   1.5 s on one spot         -> select ("dwell"), with the ring filling (/intent/dwell)
    push         hand quickly further out  -> grab; move sideways while out = drag (/intent/drag):
                                              through time, the same horizontal grammar as touch
    pull back    hand back by a few cm     -> release; a fast release is a swipe (/intent/swipe)
    push + back  without moving            -> select ("push"), the quick synonym of dwell
    two arms     both pushed out           -> zoom by spreading or closing them (/intent/zoom)
    walk closer  (engagement, not here)    -> /engage/proximity: the wall comes closer

The Explorer already maps all of these (select = tap at the cursor, drag = pan, swipe = page,
zoom = camera zoom), so nothing changes on the wall's side.

An arm is followed by where its hand is, not by which side the body measure guessed: an arm that
points across the body is easily taken for the other one for a frame. The push is measured as the
hand's distance from the eye, relative to a moment before, so it works for a child's arm as well as
a tall adult's. A release is a quick pull back (or a long one): an arm sweeping across the body
turns around the shoulder, not the eye, and slowly comes a few centimetres nearer to the eye without
letting go. Raising the arm is not a push: only a movement that starts after the arm has settled on
the screens counts.
"""
from __future__ import annotations

import dataclasses
import math
from collections import deque
from dataclasses import dataclass, field

import numpy as np

from .filters import OneEuro, OneEuro2D
from .pointcloud import Arm, Body, Screen, pointing_uv

Msg = tuple[str, list]


@dataclass
class GestureConfig:
    margin: float = 0.15            # a ray this far outside the screens (as a share) still counts
    min_reach: float = 0.18         # arm reach as a share of body height to count as pointing
    min_hand_height: float = 0.55   # hand at least this share of body height above the pavement
    lost_after: float = 0.35        # keep the cursor this long through a dropout
    follow_gate: float = 0.30       # m: the same arm when its hand is within this of the last frame's
    dwell_seconds: float = 1.5
    dwell_radius: float = 0.06
    select_cooldown: float = 1.0
    push_settle: float = 0.3        # s an arm points before a push can start (raising it is no push)
    push_delta: float = 0.10        # m: the hand must come this much further out ...
    push_window: float = 0.6        # s: ... compared with its nearest point in this window
    release_delta: float = 0.07     # m back within release_window = release (twice as far: at any pace)
    release_window: float = 0.4
    reach_tau_s: float = 0.1 / math.log(2.0)   # time constant of the reach smoothing (a hand is a few points); the old
                                               # reachSmooth 0.5 per 10 Hz frame is the same (0.144 s)
    dwell_out_s: float = 0.1        # outside the dwell circle this long starts the ring again (was: 2 frames)
    tap_seconds: float = 0.7        # a push and release this quick, without moving, is a select
    tap_radius: float = 0.04
    swipe_speed: float = 1.2        # screen widths per second at release
    two_arm_zoom: bool = True
    raw_median: int = 3             # a held cursor first as the median of this many frames: the lidar's arm end
                                    # jumps 2-5 cm up and down from frame to frame (21-10: sd 2.7 -> 1.2 cm, still
                                    # takes 5/18 -> 9/18; 1 = off) ...
    raw_median_jump_m: float = 0.10 # ... but a step of the hand further than this (m) goes through as it is: a
                                    # swipe lasts 2-4 frames and must not lag. In hand metres, not screen: at 1.1 m
                                    # the hand's 4-8 cm jumps are 6-13 cm on the screen and slipped past 0.10
                                    # of the screen (21-10, 113332); a swipe moves the hand 10+ cm a frame
    smooth_cutoff: float = 0.6      # the cursor (One-Euro, Hz) ...
    smooth_beta: float = 0.25
    eye_cutoff: float = 0.4         # ... and the eye, which hardly moves while pointing but sits at
    eye_beta: float = 0.8           # the short end of the lever: 1 cm there is 5 cm on the glass

    @staticmethod
    def from_dict(d: dict) -> "GestureConfig":
        g = GestureConfig()
        names = {"margin": "margin", "minReach": "min_reach", "minHandHeight": "min_hand_height",
                 "lostAfter": "lost_after", "followGate": "follow_gate", "dwellSeconds": "dwell_seconds",
                 "dwellRadius": "dwell_radius", "selectCooldown": "select_cooldown", "pushSettle": "push_settle",
                 "pushDelta": "push_delta", "pushWindow": "push_window", "releaseDelta": "release_delta",
                 "releaseWindow": "release_window", "reachTauS": "reach_tau_s", "dwellOutS": "dwell_out_s",
                 "tapSeconds": "tap_seconds", "tapRadius": "tap_radius", "swipeSpeed": "swipe_speed",
                 "twoArmZoom": "two_arm_zoom", "smoothCutoff": "smooth_cutoff", "smoothBeta": "smooth_beta",
                 "eyeCutoff": "eye_cutoff", "eyeBeta": "eye_beta", "rawMedian": "raw_median",
                 "rawMedianJumpM": "raw_median_jump_m"}
        for key, attr in names.items():
            if key in d:
                setattr(g, attr, type(getattr(g, attr))(d[key]))
        if "reachSmooth" in d and "reachTauS" not in d:     # the old key: a share per 10 Hz frame
            share = min(max(float(d["reachSmooth"]), 1e-6), 1.0 - 1e-9)
            g.reach_tau_s = -0.1 / math.log(1.0 - share)
        return g


@dataclass
class ArmTrack:
    """One pointing arm of the engaged visitor over time, followed by its hand."""
    side: int = 0                               # the body measure's side of the arm it follows (for the view)
    hand: np.ndarray | None = None              # last hand position
    uv: tuple[float, float] | None = None       # smoothed cursor
    raw: tuple[float, float] | None = None
    raw0: tuple[float, float] | None = None       # before the installation's cursor correction (for calibrating it)
    started: float = 0.0
    seen: float = -1e9
    extension: float = 0.0                      # hand's distance from the eye, m, smoothed
    ext_hist: deque = field(default_factory=deque)   # (t, extension)
    raw_hist: deque = field(default_factory=deque)   # the last raw_median (cursor, uncorrected cursor)
    pushed: bool = False
    peak: float = 0.0
    filt: OneEuro2D | None = None
    ext_low: float = 0.0                        # the nearest the hand came in the push window
    points: int = 0


class ArmIntents:
    def __init__(self, screen: Screen, cfg: GestureConfig | None = None) -> None:
        self.screen = screen
        self.cfg = cfg or GestureConfig()
        self.slots = [ArmTrack(), ArmTrack()]
        self.eye_filt = [OneEuro(self.cfg.eye_cutoff, self.cfg.eye_beta) for _ in range(3)]
        self.user_id: int | None = None
        self.primary: int | None = None          # slot of the arm that holds the cursor
        self.present = False
        self.grabbed = False
        self.grab_t = 0.0
        self.grab_uv = (0.0, 0.0)
        self.last_uv = (0.5, 0.5)
        self.history: deque = deque()            # (t, u, v) of the primary cursor, for the swipe
        self.dwell_anchor: tuple[float, float] | None = None
        self.dwell_n = 0
        self.dwell_out_since: float | None = None   # when the cursor left the dwell circle
        self.dwell_start = 0.0
        self.dwell_armed = True
        self.dwell_fired_at: tuple[float, float] | None = None
        self.last_select = -1e9
        self.zoom_active = False
        self.zoom_start = 1.0
        self.diag: list[dict] = []               # per arm of the last body: why it does (not) point
        self.correction: np.ndarray | None = None  # 2x3: (u, v) <- A @ (u, v, 1), from the script cursor-ijken
        self.margin_extra = 0.0                  # while a cursor-ijk dot runs: an uncorrected cursor this much
                                                 # further off the screens still counts (19-10: ~0.17 off at the edge)

    # ---- per arm ---------------------------------------------------------------------------------
    def _observe(self, body: Body, arm: Arm) -> tuple[tuple[float, float] | None, str]:
        """(cursor or None, why in plain words) for one arm."""
        c = self.cfg
        if arm.reach < c.min_reach * body.height:
            return None, f"arm te kort {arm.reach:.2f} < {c.min_reach * body.height:.2f} m"
        if arm.hand[2] < c.min_hand_height * body.height:
            return None, f"hand te laag {arm.hand[2]:.2f} < {c.min_hand_height * body.height:.2f} m"
        uv = pointing_uv(body.eye, arm.hand, self.screen)
        if uv is None:
            return None, "hand niet voor het oog richting de schermen"
        arm.uv0 = uv                                  # uncorrected, for the cursor calibration
        if self.correction is not None:
            uv = tuple(float(x) for x in self.correction @ np.array([uv[0], uv[1], 1.0]))
        u, v = uv
        m = c.margin + self.margin_extra
        if not (-m <= u <= 1 + m and -m <= v <= 1 + m):
            return None, f"wijst buiten de schermen ({u:.2f}, {v:.2f})"
        return (min(max(u, 0.0), 1.0), min(max(v, 0.0), 1.0)), "wijst"

    def _follow(self, body: Body | None, now: float) -> list[tuple[Arm, tuple[float, float]] | None]:
        """The pointing arms of this frame, matched to the two slots by where their hands are."""
        cands = []
        self.diag = []
        for arm in (body.arms if body is not None else []):
            uv, why = self._observe(body, arm)
            self.diag.append({"side": arm.side, "points": arm.points, "hand": [round(float(v), 3) for v in arm.hand],
                              "pointing": uv is not None, "why": why})
            if uv is not None:
                cands.append((arm, uv))
        out: list[tuple[Arm, tuple[float, float]] | None] = [None, None]
        pairs = []
        for i, a in enumerate(self.slots):
            if a.hand is None or a.uv is None:
                continue
            for j, (arm, _) in enumerate(cands):
                d = float(np.linalg.norm(arm.hand - a.hand))
                if d <= self.cfg.follow_gate:
                    pairs.append((d, i, j))
        used_s, used_c = set(), set()
        for _d, i, j in sorted(pairs):
            if i in used_s or j in used_c:
                continue
            used_s.add(i); used_c.add(j)
            out[i] = cands[j]
        for j, cand in enumerate(cands):
            if j in used_c:
                continue
            free = next((i for i in (0, 1) if i not in used_s and self.slots[i].uv is None), None)
            if free is None:
                break
            used_s.add(free)
            self.slots[free] = ArmTrack(side=cand[0].side, started=now)
            out[free] = cand
        return out

    def _pushed_together(self, now: float) -> None:
        """Two hands pushed out together look like one arm until they part. The arm that appears
        then, as far out as the pushed one, is pushed with it."""
        c = self.cfg
        for i in (0, 1):
            a, o = self.slots[i], self.slots[1 - i]
            if (a.uv is not None and not a.pushed and o.pushed and now - a.started <= c.push_window
                    and a.extension >= o.peak - c.release_delta):
                a.pushed, a.peak = True, a.extension
                a.started = min(a.started, now - c.push_settle)
                a.ext_hist.clear()
                a.ext_hist.append((now, a.extension))

    def _update_arm(self, a: ArmTrack, seen: tuple[Arm, tuple[float, float]] | None, body: Body | None,
                    now: float, ext_override: dict[int, float] | None = None) -> bool:
        """Returns True while this arm points at the screens."""
        c = self.cfg
        if seen is None:
            if now - a.seen > c.lost_after:
                a.uv = a.raw = a.hand = None
                a.pushed = False
                a.ext_hist.clear()
                a.raw_hist.clear()
                a.filt = None
            return a.uv is not None
        arm, uv = seen
        first = a.filt is None
        if first:
            a.filt = OneEuro2D(c.smooth_cutoff, c.smooth_beta)
            a.raw_hist.clear()
        a.raw_hist.append((uv, getattr(arm, "uv0", uv)))
        while len(a.raw_hist) > max(1, c.raw_median):
            a.raw_hist.popleft()
        h = np.array([[*p, *q] for p, q in a.raw_hist], dtype=float)
        m = np.median(h, axis=0)
        jump = c.raw_median_jump_m / max(1e-6, self.screen.x1 - self.screen.x0)
        if body is not None:                          # a hand step shows on the screen times the lever eye -> glass / eye -> hand
            jump *= max(1.0, float(body.eye[1]) / max(0.05, float(body.eye[1] - arm.hand[1])))
        if float(np.hypot(uv[0] - m[0], uv[1] - m[1])) <= jump:
            uv = (float(m[0]), float(m[1]))
            a.raw0 = (float(m[2]), float(m[3]))
        else:
            a.raw0 = getattr(arm, "uv0", uv)
        a.raw = uv
        a.uv = a.filt(uv[0], uv[1], now)
        a.hand = arm.hand
        a.side = arm.side                             # the body measure's side now (a slot follows a hand across takes)
        a.points = arm.points
        dt = now - a.seen
        a.seen = now
        # the push is measured on the lidar's hand-to-eye distance even when a camera drives the cursor
        # (design camera + lidar §2.3: in this geometry a push runs along the camera's ray)
        if ext_override and ext_override.get(arm.side) is not None:
            ext = float(ext_override[arm.side])
        else:
            ext = float(np.linalg.norm(arm.hand - body.eye))
        alpha = 1.0 - math.exp(-max(dt, 0.0) / max(c.reach_tau_s, 1e-6))
        a.extension = ext if first else a.extension + alpha * (ext - a.extension)
        if now - a.started < c.push_settle:
            a.ext_low = a.extension
            return True
        a.ext_hist.append((now, a.extension))
        while a.ext_hist and now - a.ext_hist[0][0] > c.push_window:
            a.ext_hist.popleft()
        low = min(e for _, e in a.ext_hist)
        a.ext_low = low
        if not a.pushed and a.extension - low >= c.push_delta:
            a.pushed, a.peak = True, a.extension
        elif a.pushed:
            a.peak = max(a.peak, a.extension)
            recent = max(e for t, e in a.ext_hist if now - t <= c.release_window)
            if a.extension <= recent - c.release_delta or a.extension <= a.peak - 2 * c.release_delta:
                a.pushed = False
                a.ext_hist.clear()
                a.ext_hist.append((now, a.extension))
        return True

    # ---- the frame -------------------------------------------------------------------------------
    def update(self, body: Body | None, user_id: int | None, now: float,
               ext_override: dict[int, float] | None = None) -> list[Msg]:
        """One measurement of the engaged visitor at `now` (the service's loop time, never a sensor's
        own clock). `ext_override`: the hand-to-eye distance per side (+1/-1) from elsewhere, while a
        camera drives the cursor and the lidar still measures the push."""
        msgs: list[Msg] = []
        if user_id != self.user_id:                      # a new visitor (or none): start clean
            msgs += self._reset(now)
            self.user_id = user_id
        if body is not None:
            body = dataclasses.replace(body, eye=np.array([f(float(e), now) for f, e in zip(self.eye_filt, body.eye)]))
        seen = self._follow(body, now)
        pointing = [self._update_arm(self.slots[i], seen[i], body, now, ext_override) for i in (0, 1)]
        self._pushed_together(now)

        # the primary arm: keep it while it points; else the one reaching furthest out
        if self.primary is None or not pointing[self.primary]:
            live = [i for i in (0, 1) if pointing[i]]
            self.primary = max(live, key=lambda i: self.slots[i].extension) if live else None
        if self.primary is None:
            if self.present:
                msgs += self._release(now, swipe=False)
                if self.zoom_active:
                    self.zoom_active = False
                    msgs.append(("/intent/zoom_active", [0]))
                self.present = False
                self.dwell_anchor = None
                msgs.append(("/hand/0/present", [0]))
                msgs.append(("/intent/dwell", [0.0]))
            return msgs

        a = self.slots[self.primary]
        u, v = a.uv
        if not self.present:
            self.present = True
            self.history.clear()
            self.dwell_anchor, self.dwell_armed, self.dwell_fired_at = None, True, None
            self.last_uv = (u, v)
            msgs.append(("/hand/0/present", [1]))
        msgs.append(("/hand/0/cursor", [u, v]))
        self.history.append((now, u, v))
        while self.history and now - self.history[0][0] > 0.3:
            self.history.popleft()

        # two arms out together: zoom (drag and dwell rest meanwhile)
        other = self.slots[1 - self.primary]
        both = self.cfg.two_arm_zoom and other.uv is not None and a.pushed and other.pushed
        if both:
            d = max(math.hypot(a.uv[0] - other.uv[0], a.uv[1] - other.uv[1]), 1e-3)
            if not self.zoom_active:
                msgs += self._release(now, swipe=False, tap=False)
                self.zoom_active, self.zoom_start = True, max(d, 0.12)
                msgs.append(("/intent/zoom_active", [1]))
            cx, cy = (a.uv[0] + other.uv[0]) / 2, (a.uv[1] + other.uv[1]) / 2
            msgs.append(("/intent/zoom", [d / self.zoom_start, cx, cy]))
            self.last_uv = (u, v)
            return msgs
        if self.zoom_active:
            self.zoom_active = False
            msgs.append(("/intent/zoom_active", [0]))
            if a.pushed:                                 # one arm still out: no new grab until it comes back
                a.pushed = False
                a.ext_hist.clear()

        # push = grab, out-and-moving = drag, back = release
        if a.pushed and not self.grabbed:
            self.grabbed, self.grab_t, self.grab_uv = True, now, (u, v)
            self.dwell_anchor = None
            msgs.append(("/intent/grab", [1, 0]))
        elif self.grabbed and not a.pushed:
            msgs += self._release(now, swipe=True)
        if self.grabbed:
            lu, lv = self.last_uv
            msgs.append(("/intent/drag", [u - lu, v - lv, u - self.grab_uv[0], v - self.grab_uv[1], 0]))
        else:
            msgs += self._dwell(u, v, now)
        self.last_uv = (u, v)
        return msgs

    # ---- helpers ---------------------------------------------------------------------------------
    def _release(self, now: float, swipe: bool, tap: bool = True) -> list[Msg]:
        if not self.grabbed:
            return []
        self.grabbed = False
        msgs: list[Msg] = [("/intent/grab", [0, 0])]
        u, v = self.last_uv
        moved = math.hypot(u - self.grab_uv[0], v - self.grab_uv[1])
        if tap and now - self.grab_t <= self.cfg.tap_seconds and moved <= self.cfg.tap_radius:
            if now - self.last_select >= self.cfg.select_cooldown:
                self.last_select = now
                msgs.append(("/intent/select", [self.grab_uv[0], self.grab_uv[1], "push"]))
                self.dwell_armed, self.dwell_fired_at = False, self.grab_uv
        elif swipe and len(self.history) >= 2:
            t0, u0, v0 = self.history[0]
            t1, u1, v1 = self.history[-1]
            dt = max(t1 - t0, 1e-3)
            vu, vv = (u1 - u0) / dt, (v1 - v0) / dt
            if abs(vu) >= self.cfg.swipe_speed and abs(vu) > 2 * abs(vv):
                msgs.append(("/intent/swipe", [1 if vu > 0 else -1, 0]))
        self.dwell_anchor = None
        return msgs

    def _dwell(self, u: float, v: float, now: float) -> list[Msg]:
        """Dwell on the mean of the cursor since it settled: lidar cursors tremble by a few percent,
        and a moment outside the circle does not start the ring again; `dwell_out_s` outside does
        (0.1 s: at 10 Hz that is the second frame in a row, as it was)."""
        c = self.cfg
        if not self.dwell_armed and self.dwell_fired_at is not None:
            fu, fv = self.dwell_fired_at
            if math.hypot(u - fu, v - fv) > 2 * c.dwell_radius:
                self.dwell_armed, self.dwell_fired_at = True, None
        outside = self.dwell_anchor is not None and math.hypot(u - self.dwell_anchor[0], v - self.dwell_anchor[1]) > c.dwell_radius
        if not outside:
            self.dwell_out_since = None
        elif self.dwell_out_since is None:
            self.dwell_out_since = now
        if self.dwell_anchor is None or (outside and now - self.dwell_out_since >= c.dwell_out_s - 1e-6):
            self.dwell_anchor, self.dwell_n, self.dwell_start, self.dwell_out_since = (u, v), 1, now, None
            return [("/intent/dwell", [0.0])]
        if outside:
            p = min((now - self.dwell_start) / c.dwell_seconds, 1.0)
            return [("/intent/dwell", [p if self.dwell_armed else 0.0])]
        self.dwell_n += 1
        au, av = self.dwell_anchor
        self.dwell_anchor = (au + (u - au) / self.dwell_n, av + (v - av) / self.dwell_n)
        p = min((now - self.dwell_start) / c.dwell_seconds, 1.0)
        if p >= 1.0 and self.dwell_armed:
            self.dwell_armed, self.dwell_fired_at = False, self.dwell_anchor
            if now - self.last_select < c.select_cooldown:
                return [("/intent/dwell", [0.0])]
            self.last_select = now
            su, sv = self.dwell_anchor
            return [("/intent/dwell", [1.0]), ("/intent/select", [su, sv, "dwell"])]
        return [("/intent/dwell", [p if self.dwell_armed else 0.0])]

    def _reset(self, now: float) -> list[Msg]:
        msgs: list[Msg] = []
        msgs += self._release(now, swipe=False)
        if self.zoom_active:
            self.zoom_active = False
            msgs.append(("/intent/zoom_active", [0]))
        if self.present:
            self.present = False
            msgs.append(("/hand/0/present", [0]))
            msgs.append(("/intent/dwell", [0.0]))
        self.slots = [ArmTrack(), ArmTrack()]
        for f in self.eye_filt:
            f.reset()
        self.primary = None
        self.dwell_anchor = None
        self.history.clear()
        return msgs

    def reset_smoothing(self) -> None:
        """Another source drives the cursor now (camera <-> lidar): start the cursor and eye filters
        again, so the switch is not smeared over a second. Grabs, pushes and the dwell stay."""
        for t in self.slots:
            if t.filt is not None:
                t.filt.reset()
        for f in self.eye_filt:
            f.reset()

    def primary_raw0(self, now: float | None = None) -> tuple[float, float] | None:
        """The primary arm's cursor before the correction (None when no arm points). With `now`: only when
        the arm was seen at `now`, not the last value an arm keeps for lost_after (19-10: two cursor-ijk dots
        were 'taken' on 11 and on 1 real frame, the rest repeats)."""
        a = self.slots[self.primary] if self.primary is not None else None
        if a is None or a.uv is None or (now is not None and a.seen < now - 1e-9):
            return None
        return a.raw0

    def snapshot(self) -> dict:
        a = self.slots[self.primary] if self.primary is not None else None
        c = self.cfg
        return {"present": self.present, "grabbed": self.grabbed, "zoom": self.zoom_active,
                "cursor": list(a.uv) if a is not None and a.uv is not None else None,
                "arms": [{"side": t.side, "uv": list(t.uv) if t.uv else None, "pushed": t.pushed,
                          "primary": i == self.primary, "extension": round(t.extension, 3), "extLow": round(t.ext_low, 3),
                          "peak": round(t.peak, 3) if t.pushed else None,
                          "points": t.points,
                          "push": {"delta": round(t.extension - t.ext_low, 3), "needed": c.push_delta, "pushed": t.pushed},
                          "why": ("vast" if t.pushed else
                                  f"duw {max(0.0, t.extension - t.ext_low):.2f} van {c.push_delta:.2f} m")}
                         for i, t in enumerate(self.slots) if t.uv is not None],
                "seen": list(self.diag)}
