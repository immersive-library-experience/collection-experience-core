"""MediaPipe model files: downloaded once into sensors/sensor-service/models/."""
from __future__ import annotations

import logging
import shutil
import urllib.request
from pathlib import Path

log = logging.getLogger(__name__)

MODELS_DIR = Path(__file__).resolve().parent.parent / "models"

_URLS = {
    "gesture_recognizer.task": "https://storage.googleapis.com/mediapipe-models/gesture_recognizer/gesture_recognizer/float16/latest/gesture_recognizer.task",
    "hand_landmarker.task": "https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/latest/hand_landmarker.task",
    "pose_landmarker_lite.task": "https://storage.googleapis.com/mediapipe-models/pose_landmarker/pose_landmarker_lite/float16/latest/pose_landmarker_lite.task",
    "pose_landmarker_full.task": "https://storage.googleapis.com/mediapipe-models/pose_landmarker/pose_landmarker_full/float16/latest/pose_landmarker_full.task",
    "pose_landmarker_heavy.task": "https://storage.googleapis.com/mediapipe-models/pose_landmarker/pose_landmarker_heavy/float16/latest/pose_landmarker_heavy.task",
}


def model_path(name: str) -> Path:
    """Return the local path of a model, downloading it on first use."""
    MODELS_DIR.mkdir(parents=True, exist_ok=True)
    p = MODELS_DIR / name
    if not p.exists():
        url = _URLS[name]
        log.info("downloading %s → %s", url, p)
        tmp = p.with_suffix(".part")
        try:
            with urllib.request.urlopen(url, timeout=20) as r, open(tmp, "wb") as f:
                shutil.copyfileobj(r, f)
            tmp.replace(p)
        except Exception as e:  # noqa: BLE001
            tmp.unlink(missing_ok=True)
            raise RuntimeError(f"model {name} missing and download failed ({e}); copy it into {MODELS_DIR}") from e
    return p
