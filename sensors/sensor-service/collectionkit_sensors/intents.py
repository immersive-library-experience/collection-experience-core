"""Intent engine: hand observations → cursor + intents (grab/drag, select, zoom, swipe).

Design rules (from the mid-air interaction research, Aug 2026):
- one clutch gesture (pinch, or closed fist) and translations only — no wrist rotation;
- select by air-push (hand towards the screen) OR dwell (0.8 s) — both always active;
- two hands pinched = zoom; release with velocity = swipe;
- everything is emitted as plain (address, args) tuples so the OSC layer stays trivial and the
  engine is unit-testable with synthetic landmarks (see tests/test_intents.py).

Cursor convention: u = 0 left … 1 right *as seen by the visitor facing the screen*, v = 0 top …
1 bottom. With a camera looking at the visitor this means mirroring the image x-axis.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Iterable

from .config import Config
from .filters import OneEuro2D
from .hands import HandObs

Msg = tuple[str, list]


@dataclass
class HandState:
    slot: int
    present: bool = False
    u: float = 0.5
    v: float = 0.5
    pinch: float = 1.0
    size: float = 0.0
    gesture: str = ""
    grabbed: bool = False
    pinch_since: float = -1.0      # when the current pinch began (-1 = not pinching)
    grab_u: float = 0.0
    grab_v: float = 0.0
    last_u: float = 0.5
    last_v: float = 0.5
    last_t: float = 0.0
    vel_u: float = 0.0
    vel_v: float = 0.0
    filt: OneEuro2D = field(default_factory=lambda: OneEuro2D(1.2, 0.02))
    size_hist: list[tuple[float, float]] = field(default_factory=list)   # (t, size)
    push_armed: bool = True
    dwell_anchor: tuple[float, float] | None = None
    dwell_start: float = 0.0
    dwell_armed: bool = True
    dwell_fired_at: tuple[float, float] | None = None
    last_gesture: str = ""
    missing_since: float | None = None
    raw_u: float = 0.5                 # unclamped mapped x (swipe velocity survives the box edge)
    seen_since: float = 0.0            # when this hand (re)appeared
    fist_frames: int = 0               # consecutive frames with a confident closed fist


class IntentEngine:
    def __init__(self, cfg: Config) -> None:
        self.cfg = cfg
        self.hands = [HandState(0), HandState(1)]
        for h in self.hands:
            h.filt = OneEuro2D(cfg.smoothing_min_cutoff, cfg.smoothing_beta)
        self.zoom_active = False
        self.zoom_start_dist = 0.0
        self.zoom_scale = 1.0
        self.hold_ms = 0.5           # keep a hand "present" this long after it disappears
        self.select_cooldown = 0.8   # after any select (push or dwell) no second one for this long
        self.last_select_t = -1e9
        self.last_msgs: list[Msg] = []

    # ------------------------------------------------------------------ mapping helpers
    def _to_cursor_raw(self, x: float, y: float) -> tuple[float, float]:
        b = self.cfg.box
        u = (x - b.x0) / max(b.x1 - b.x0, 1e-6)
        v = (y - b.y0) / max(b.y1 - b.y0, 1e-6)
        if self.cfg.mirror:
            u = 1.0 - u
        return u, v

    def _to_cursor(self, x: float, y: float) -> tuple[float, float]:
        u, v = self._to_cursor_raw(x, y)
        return min(max(u, 0.0), 1.0), min(max(v, 0.0), 1.0)

    def _assign(self, obs: list[HandObs]) -> list[HandObs | None]:
        """Keep slot identity stable: match observations to slots by nearest previous cursor."""
        slots: list[HandObs | None] = [None, None]
        # 1) global nearest assignment over (present slot, observation) pairs — a greedy per-slot
        #    loop would let slot 0 steal slot 1's hand when the primary hand leaves the frame
        present = [h for h in self.hands if h.present]
        allow_far = len(obs) <= len(present)          # no new hands possible → accept far jumps
        pairs = []
        for h in present:
            for j, o in enumerate(obs):
                u, v = self._to_cursor(*o.index_tip)
                pairs.append((math.hypot(u - h.u, v - h.v), h.slot, j))
        pairs.sort()
        used: set[int] = set()
        for d, s, j in pairs:
            if slots[s] is not None or j in used:
                continue
            if d < 0.35 or allow_far:
                slots[s] = obs[j]
                used.add(j)
        remaining = [o for j, o in enumerate(obs) if j not in used]
        # 2) new hands fill free slots (leftmost-on-screen first → slot 0 if free)
        remaining.sort(key=lambda o: self._to_cursor(*o.index_tip)[0])
        for o in remaining:
            for i in range(2):
                if slots[i] is None and not self.hands[i].present:
                    slots[i] = o
                    break
        return slots

    # ------------------------------------------------------------------ main update
    def update(self, obs: list[HandObs], t: float) -> list[Msg]:
        cfg = self.cfg
        msgs: list[Msg] = []
        drags: list[Msg] = []          # per-hand drags; dropped while both hands zoom
        slots = self._assign(obs)

        for h, o in zip(self.hands, slots):
            if o is None:
                if h.present:
                    if h.missing_since is None:
                        h.missing_since = t
                    elif t - h.missing_since > self.hold_ms:
                        self._release(h, t, msgs, swipe=False)
                        h.present = False
                        h.filt.reset()
                        h.size_hist.clear()
                        h.dwell_anchor = None
                        msgs.append((f"/hand/{h.slot}/present", [0]))
                continue
            h.missing_since = None
            ru, rv = self._to_cursor(*o.index_tip)
            raw_u, _ = self._to_cursor_raw(*o.index_tip)
            if not h.present:
                h.present = True
                h.filt.reset()
                h.dwell_anchor = None
                h.dwell_armed = True
                h.dwell_fired_at = None
                h.last_gesture = ""
                h.push_armed = True
                h.u = h.last_u = ru
                h.v = h.last_v = rv
                h.raw_u = raw_u
                h.last_t = t
                h.vel_u = h.vel_v = 0.0
                h.seen_since = t
                msgs.append((f"/hand/{h.slot}/present", [1]))

            # cursor (index tip through the interaction box, mirrored, smoothed)
            u, v = h.filt(ru, rv, t)
            dt = max(t - h.last_t, 1e-3)
            # velocity over exactly one frame, x on the *unclamped* mapping (a fling across the
            # box edge still counts as a swipe)
            h.vel_u, h.vel_v = (raw_u - h.raw_u) / dt, (v - h.v) / dt
            h.raw_u = raw_u
            h.last_u, h.last_v, h.last_t = h.u, h.v, t
            h.u, h.v = u, v
            h.pinch = o.pinch
            h.size = o.size
            h.gesture = o.gesture
            msgs.append((f"/hand/{h.slot}/cursor", [u, v]))
            msgs.append((f"/hand/{h.slot}/pinch", [h.pinch]))
            if o.gesture != h.last_gesture:          # on change only ("None" when it clears)
                h.last_gesture = o.gesture
                msgs.append((f"/hand/{h.slot}/gesture", [o.gesture or "None", o.gesture_score]))

            # clutch: pinch (with hysteresis) or a confident closed fist held for 2+ frames
            h.fist_frames = h.fist_frames + 1 if (o.gesture == "Closed_Fist" and o.gesture_score >= 0.7) else 0
            fist = h.fist_frames >= 2
            # A pinch must hold for grab_hold_s before it counts: a hand passing through a
            # pinch-like pose (resting at the chin, turning) must not start a drag
            if h.pinch < cfg.pinch_on:
                if h.pinch_since < 0:
                    h.pinch_since = t
            else:
                h.pinch_since = -1.0
            pinched = h.pinch_since >= 0 and t - h.pinch_since >= cfg.grab_hold_s
            if not h.grabbed and (pinched or fist):
                h.grabbed = True
                h.grab_u, h.grab_v = u, v
                h.dwell_anchor = None
                msgs.append((f"/intent/grab", [1, h.slot]))
            elif h.grabbed and h.pinch > cfg.pinch_off and not fist:
                self._release(h, t, msgs, swipe=True)
            if h.grabbed:
                du, dv = u - h.last_u, v - h.last_v
                drags.append(("/intent/drag", [du, dv, u - h.grab_u, v - h.grab_v, h.slot]))

            # air-push select: hand scale grows quickly (hand moves towards the screen/camera).
            # Guards against a hand sliding into the frame (a half hand "grows" too): the hand
            # must have been present for a while, the history window must be full, and all
            # landmarks must lie inside the image.
            h.size_hist.append((t, o.size))
            h.size_hist = [(tt, s) for tt, s in h.size_hist if t - tt <= cfg.push_window + 0.05]
            ref = h.size_hist[0][1] if h.size_hist else o.size
            ratio = o.size / max(ref, 1e-6)
            settled = (t - h.seen_since >= 0.4 and t - h.size_hist[0][0] >= cfg.push_window * 0.8
                       and bool(o.inside_frame))
            if (h.push_armed and settled and not h.grabbed and ratio > cfg.push_gain and h.slot == 0
                    and t - self.last_select_t >= self.select_cooldown):
                h.push_armed = False
                self.last_select_t = t
                msgs.append(("/intent/select", [u, v, "push"]))
                h.dwell_anchor = None
                h.dwell_armed = False              # dwell re-arms only after the cursor moves away
                h.dwell_fired_at = (u, v)
            elif ratio < 1.1:
                h.push_armed = True

            # dwell select (primary hand only, when not grabbed)
            if h.slot == 0 and not h.grabbed:
                msgs.extend(self._dwell(h, t))
            else:
                h.dwell_anchor = None

        # two-hand zoom: both hands present and grabbed (per-hand drags are suppressed then —
        # /intent/zoom carries the centre for panning)
        h0, h1 = self.hands
        both = h0.present and h1.present and h0.grabbed and h1.grabbed
        if not both:
            msgs.extend(drags)
        if both:
            d = math.hypot(h0.u - h1.u, h0.v - h1.v)
            if not self.zoom_active:
                self.zoom_active = True
                self.zoom_start_dist = max(d, 1e-3)
                msgs.append(("/intent/zoom_active", [1]))
            self.zoom_scale = d / self.zoom_start_dist
            cx, cy = (h0.u + h1.u) / 2, (h0.v + h1.v) / 2
            msgs.append(("/intent/zoom", [self.zoom_scale, cx, cy]))
        elif self.zoom_active:
            self.zoom_active = False
            msgs.append(("/intent/zoom_active", [0]))

        self.last_msgs = msgs
        return msgs

    # ------------------------------------------------------------------ helpers
    def _release(self, h: HandState, t: float, msgs: list[Msg], swipe: bool) -> None:
        if not h.grabbed:
            return
        h.grabbed = False
        msgs.append(("/intent/grab", [0, h.slot]))
        if swipe and abs(h.vel_u) > 1.5 and abs(h.vel_u) > 2 * abs(h.vel_v):
            msgs.append(("/intent/swipe", [1 if h.vel_u > 0 else -1, h.slot]))
        h.dwell_anchor = None

    def _dwell(self, h: HandState, t: float) -> Iterable[Msg]:
        cfg = self.cfg
        if h.dwell_anchor is None:
            h.dwell_anchor = (h.u, h.v)
            h.dwell_start = t
            return []
        au, av = h.dwell_anchor
        # re-arm once the cursor has left the spot where the last dwell fired
        if not h.dwell_armed and h.dwell_fired_at is not None:
            fu, fv = h.dwell_fired_at
            if math.hypot(h.u - fu, h.v - fv) > 2 * cfg.dwell_radius:
                h.dwell_armed = True
                h.dwell_fired_at = None
        if math.hypot(h.u - au, h.v - av) > cfg.dwell_radius:
            h.dwell_anchor = (h.u, h.v)
            h.dwell_start = t
            return [("/intent/dwell", [0.0])]
        p = min((t - h.dwell_start) / cfg.dwell_seconds, 1.0)
        if p >= 1.0 and h.dwell_armed:
            h.dwell_armed = False
            h.dwell_fired_at = (h.u, h.v)
            if t - self.last_select_t < self.select_cooldown:      # a push just selected here
                return [("/intent/dwell", [0.0])]
            self.last_select_t = t
            return [("/intent/dwell", [1.0]), ("/intent/select", [h.u, h.v, "dwell"])]
        return [("/intent/dwell", [p if h.dwell_armed else 0.0])]
