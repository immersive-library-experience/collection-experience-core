"""Debug preview window: camera image (mirrored like the visitor sees it), landmarks, cursor,
interaction box, dwell ring, engagement state and fps. Keys: q quit · m mirror · b set box from
current hand span (hold both hands at the desired extremes) · r reset box."""
from __future__ import annotations

import cv2
import numpy as np

from .config import Config
from .hands import HandObs
from .intents import IntentEngine

CONN = [(0, 1), (1, 2), (2, 3), (3, 4), (0, 5), (5, 6), (6, 7), (7, 8), (5, 9), (9, 10), (10, 11), (11, 12),
        (9, 13), (13, 14), (14, 15), (15, 16), (13, 17), (17, 18), (18, 19), (19, 20), (0, 17)]

MAGENTA = (122, 46, 255)   # BGR of #FF2E7A
CYAN = (255, 217, 52)      # BGR of #34D9FF
LILA = (255, 163, 239)
WHITE = (245, 243, 240)


_EVENT_ADDRS = ("/intent/select", "/intent/swipe", "/intent/grab", "/intent/zoom_active", "/hand/0/gesture", "/hand/1/gesture")
_recent: list[tuple[float, str]] = []      # (expiry time, text) — events stay readable ~2 s
EVENT_HOLD = 2.0


def _fmt(addr: str, args: list) -> str:
    if addr == "/intent/select":
        return f"SELECT ({args[2]})  u={args[0]:.2f} v={args[1]:.2f}"
    if addr == "/intent/grab":
        return f"GRAB {'start' if args[0] else 'end'}  hand {args[1]}"
    if addr == "/intent/swipe":
        return f"SWIPE {'right' if args[0] > 0 else 'left'}"
    if addr == "/intent/zoom_active":
        return "ZOOM " + ("start" if args[0] else "end")
    if addr.endswith("/gesture") and args[0] != "None":
        return f"gesture {args[0]} ({args[1]:.2f})"
    return ""


def draw(frame_bgr: np.ndarray, cfg: Config, obs: list[HandObs], eng: IntentEngine, engage_state: str,
         fps: float, radar_txt: str = "", now: float = 0.0) -> np.ndarray:
    img = cv2.flip(frame_bgr, 1) if cfg.mirror else frame_bgr.copy()
    h, w = img.shape[:2]

    def px(x: float, y: float) -> tuple[int, int]:
        if cfg.mirror:
            x = 1.0 - x
        return int(x * w), int(y * h)

    # interaction box
    b = cfg.box
    p0, p1 = px(b.x0, b.y0), px(b.x1, b.y1)
    cv2.rectangle(img, (min(p0[0], p1[0]), p0[1]), (max(p0[0], p1[0]), p1[1]), LILA, 1)

    # landmarks
    for o in obs:
        pts = [px(float(p[0]), float(p[1])) for p in o.lm]
        for a, c in CONN:
            cv2.line(img, pts[a], pts[c], WHITE, 1, cv2.LINE_AA)
        for p in pts:
            cv2.circle(img, p, 2, CYAN, -1, cv2.LINE_AA)
        tag = f"{o.gesture} {o.gesture_score:.2f}" if o.gesture else ""
        cv2.putText(img, tag, (pts[0][0] + 6, pts[0][1] + 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, LILA, 1, cv2.LINE_AA)

    # cursors from the engine (already in visitor space: u right, v down)
    for hs in eng.hands:
        if not hs.present:
            continue
        cx, cy = int(hs.u * w), int(hs.v * h)
        col = MAGENTA if hs.grabbed else CYAN
        cv2.circle(img, (cx, cy), 14, col, 2, cv2.LINE_AA)
        cv2.circle(img, (cx, cy), 3, col, -1, cv2.LINE_AA)
        # dwell ring for the primary hand
        if hs.slot == 0 and hs.dwell_anchor is not None:
            p = 0.0
            for addr, args in eng.last_msgs:
                if addr == "/intent/dwell":
                    p = float(args[0])
            if p > 0:
                cv2.ellipse(img, (cx, cy), (22, 22), -90, 0, int(360 * p), MAGENTA, 3, cv2.LINE_AA)
        cv2.putText(img, f"h{hs.slot} pinch {hs.pinch:.2f}", (cx + 18, cy - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.45, WHITE, 1, cv2.LINE_AA)

    # events: big, and kept on screen for EVENT_HOLD seconds
    for addr, args in eng.last_msgs:
        if addr in _EVENT_ADDRS:
            txt = _fmt(addr, args)
            if txt:
                _recent.append((now + EVENT_HOLD, txt))
    _recent[:] = [(t, s) for t, s in _recent if t > now][-5:]
    y = 30
    if eng.zoom_active:
        cv2.putText(img, f"zoom x{eng.zoom_scale:.2f}", (14, h - y), cv2.FONT_HERSHEY_SIMPLEX, 1.1, MAGENTA, 3, cv2.LINE_AA)
        y += 44
    for _, txt in reversed(_recent):
        cv2.putText(img, txt, (14, h - y), cv2.FONT_HERSHEY_SIMPLEX, 1.0, MAGENTA, 3, cv2.LINE_AA)
        y += 40

    cv2.putText(img, f"{fps:4.1f} fps  engage:{engage_state}  {radar_txt}", (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, WHITE, 2, cv2.LINE_AA)
    cv2.putText(img, "q quit  m mirror  b box from hands  r reset box", (10, 44), cv2.FONT_HERSHEY_SIMPLEX, 0.45, LILA, 1, cv2.LINE_AA)
    return img
