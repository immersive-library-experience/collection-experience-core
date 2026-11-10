"""Body bearing from the camera: MediaPipe PoseLandmarker (lite) → horizontal angle per person.

The camera measures *bearing* far better than the radar (sub-degree at 30-60 Hz vs several degrees
at 10 Hz) but has no range; the fusion layer combines the two. Bearing convention matches the
radar: 0 = straight ahead, positive = sensor's right (unmirrored image, x > 0.5).
"""
from __future__ import annotations

import logging
import math
from dataclasses import dataclass

import numpy as np

log = logging.getLogger(__name__)


def bearing_from_x(x_norm: float, hfov_deg: float) -> float:
    """Horizontal image position (0-1) → bearing in radians using the pinhole model.
    0.5 → 0; 1.0 → +hfov/2 towards the tangent edge (NOT linear in angle)."""
    return math.atan((x_norm - 0.5) * 2.0 * math.tan(math.radians(hfov_deg) / 2.0))


@dataclass
class PersonObs:
    bearing: float          # radians, + = sensor's right
    x_norm: float           # horizontal centre in the image (0-1)
    confidence: float       # mean landmark visibility of the torso points


class PoseTracker:
    """MediaPipe PoseLandmarker (lite, VIDEO mode). Bearing comes from the torso centre
    (shoulders 11/12 + hips 23/24) — the steadiest part of a body."""

    TORSO = (11, 12, 23, 24)

    def __init__(self, num_poses: int = 2, hfov_deg: float = 70.0) -> None:
        import mediapipe as mp
        from mediapipe.tasks import python as mpp
        from mediapipe.tasks.python import vision
        from .models import model_path

        self._mp = mp
        self.hfov_deg = hfov_deg
        opts = vision.PoseLandmarkerOptions(
            base_options=mpp.BaseOptions(model_asset_path=str(model_path("pose_landmarker_lite.task"))),
            running_mode=vision.RunningMode.VIDEO, num_poses=num_poses,
            min_pose_detection_confidence=0.5, min_pose_presence_confidence=0.5,
            min_tracking_confidence=0.5)
        self._task = vision.PoseLandmarker.create_from_options(opts)
        self._last_ts = -1
        log.info("pose tracker ready (poses=%d, hfov=%.1f deg)", num_poses, hfov_deg)

    def process(self, rgb: np.ndarray, ts_ms: int) -> list[PersonObs]:
        if ts_ms <= self._last_ts:
            ts_ms = self._last_ts + 1
        self._last_ts = ts_ms
        img = self._mp.Image(image_format=self._mp.ImageFormat.SRGB, data=rgb)
        res = self._task.detect_for_video(img, ts_ms)
        out: list[PersonObs] = []
        for lms in res.pose_landmarks or []:
            pts = [lms[i] for i in self.TORSO]
            x = float(np.mean([p.x for p in pts]))
            conf = float(np.mean([getattr(p, "visibility", 1.0) or 1.0 for p in pts]))
            out.append(PersonObs(bearing_from_x(x, self.hfov_deg), x, conf))
        return out

    def close(self) -> None:
        try:
            self._task.close()
        except Exception:  # noqa: BLE001
            pass
