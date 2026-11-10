"""MediaPipe hand tracking wrapper (GestureRecognizer or HandLandmarker, VIDEO mode).

Produces plain HandObs objects so the rest of the service never touches MediaPipe types.
Landmark indices (MediaPipe): 0 wrist, 4 thumb tip, 5 index MCP, 8 index tip, 9 middle MCP,
12 middle tip, 17 pinky MCP.
"""
from __future__ import annotations

import logging
import math
from dataclasses import dataclass, field

import numpy as np

log = logging.getLogger(__name__)


@dataclass
class HandObs:
    handedness: str                 # "Left" / "Right" (as seen in the *unmirrored* camera image)
    score: float
    lm: np.ndarray                  # (21, 3) normalised image coords (x, y in 0-1; z relative)
    world: np.ndarray | None        # (21, 3) metres, wrist-relative (None for some engines)
    gesture: str = ""               # canned gesture name from GestureRecognizer ("" if none)
    gesture_score: float = 0.0
    extras: dict = field(default_factory=dict)

    # --- derived quantities ---------------------------------------------------------------
    @property
    def palm(self) -> tuple[float, float]:
        """Palm centre: mean of wrist, index MCP, middle MCP, pinky MCP."""
        pts = self.lm[[0, 5, 9, 17], :2]
        c = pts.mean(axis=0)
        return float(c[0]), float(c[1])

    @property
    def index_tip(self) -> tuple[float, float]:
        return float(self.lm[8, 0]), float(self.lm[8, 1])

    @property
    def size(self) -> float:
        """Hand scale in normalised image units: wrist → middle-MCP distance. Grows as the hand
        approaches the camera; used for the air-push detector and to normalise the pinch."""
        d = self.lm[9, :2] - self.lm[0, :2]
        return float(math.hypot(d[0], d[1])) + 1e-6

    @property
    def inside_frame(self) -> bool:
        """All landmarks at least 2 % away from the image border (no partial hand)."""
        xy = self.lm[:, :2]
        return bool((xy > 0.02).all() and (xy < 0.98).all())

    @property
    def pinch(self) -> float:
        """Thumb-tip ↔ index-tip distance divided by hand size (≈0.2 pinched … ≈1.2 open)."""
        d = self.lm[4, :2] - self.lm[8, :2]
        return float(math.hypot(d[0], d[1])) / self.size


class HandTracker:
    """engine = "gestures" (GestureRecognizer: landmarks + canned gestures) or "hands"
    (HandLandmarker only, a little cheaper)."""

    def __init__(self, engine: str = "gestures", num_hands: int = 2) -> None:
        import mediapipe as mp
        from mediapipe.tasks import python as mpp
        from mediapipe.tasks.python import vision
        from .models import model_path

        self._mp = mp
        self.engine = engine
        if engine == "gestures":
            opts = vision.GestureRecognizerOptions(
                base_options=mpp.BaseOptions(model_asset_path=str(model_path("gesture_recognizer.task"))),
                running_mode=vision.RunningMode.VIDEO, num_hands=num_hands,
                min_hand_detection_confidence=0.5, min_hand_presence_confidence=0.5,
                min_tracking_confidence=0.5)
            self._task = vision.GestureRecognizer.create_from_options(opts)
        elif engine == "hands":
            opts = vision.HandLandmarkerOptions(
                base_options=mpp.BaseOptions(model_asset_path=str(model_path("hand_landmarker.task"))),
                running_mode=vision.RunningMode.VIDEO, num_hands=num_hands,
                min_hand_detection_confidence=0.5, min_hand_presence_confidence=0.5,
                min_tracking_confidence=0.5)
            self._task = vision.HandLandmarker.create_from_options(opts)
        else:
            raise ValueError(engine)
        self._last_ts = -1
        log.info("hand tracker ready (engine=%s, hands=%d)", engine, num_hands)

    def process(self, rgb: np.ndarray, ts_ms: int) -> list[HandObs]:
        """rgb: HxWx3 uint8 (RGB!). ts_ms must be monotonically increasing."""
        if ts_ms <= self._last_ts:
            ts_ms = self._last_ts + 1
        self._last_ts = ts_ms
        img = self._mp.Image(image_format=self._mp.ImageFormat.SRGB, data=rgb)
        if self.engine == "gestures":
            res = self._task.recognize_for_video(img, ts_ms)
        else:
            res = self._task.detect_for_video(img, ts_ms)
        out: list[HandObs] = []
        for i, lms in enumerate(res.hand_landmarks or []):
            lm = np.array([[p.x, p.y, p.z] for p in lms], dtype=np.float32)
            world = None
            if getattr(res, "hand_world_landmarks", None):
                wl = res.hand_world_landmarks[i]
                world = np.array([[p.x, p.y, p.z] for p in wl], dtype=np.float32)
            hd = res.handedness[i][0] if res.handedness and res.handedness[i] else None
            handed = hd.category_name if hd else "?"
            score = float(hd.score) if hd else 0.0
            g, gs = "", 0.0
            gestures = getattr(res, "gestures", None)
            if gestures and gestures[i]:
                g, gs = gestures[i][0].category_name, float(gestures[i][0].score)
            out.append(HandObs(handed, score, lm, world, g, gs))
        return out

    def close(self) -> None:
        try:
            self._task.close()
        except Exception:  # noqa: BLE001
            pass
