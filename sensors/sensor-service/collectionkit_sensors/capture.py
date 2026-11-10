"""Camera capture with latest-frame semantics (a background thread keeps only the newest frame,
so a slow consumer never processes stale video). Works with a webcam index or a video file."""
from __future__ import annotations

import logging
import threading
import time

import cv2
import numpy as np

log = logging.getLogger(__name__)

_BACKENDS = {"dshow": cv2.CAP_DSHOW, "msmf": cv2.CAP_MSMF, "any": cv2.CAP_ANY}


class Capture:
    def __init__(self, source: int | str, width: int, height: int, fps: int, backend: str = "auto") -> None:
        self.source = source
        self.is_file = isinstance(source, str)
        self._cap = self._open(source, width, height, fps, backend)
        self._lock = threading.Lock()
        self._frame: np.ndarray | None = None
        self._ts: float = 0.0
        self._seq = 0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._loop, name="capture", daemon=True)
        self._thread.start()

    def _open(self, source, width, height, fps, backend):
        if isinstance(source, str):
            cap = cv2.VideoCapture(source)
            if not cap.isOpened():
                raise RuntimeError(f"cannot open video file {source}")
            log.info("video file %s: %dx%d @ %.1f fps", source, cap.get(cv2.CAP_PROP_FRAME_WIDTH),
                     cap.get(cv2.CAP_PROP_FRAME_HEIGHT), cap.get(cv2.CAP_PROP_FPS))
            return cap
        order = ["dshow", "msmf", "any"] if backend == "auto" else [backend]
        for name in order:
            cap = cv2.VideoCapture(int(source), _BACKENDS[name])
            if not cap.isOpened():
                cap.release()
                continue
            # MJPG lets USB2 webcams reach 60 fps at 720p; harmless when the cam only does YUY2.
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            cap.set(cv2.CAP_PROP_FPS, fps)
            # DirectShow forgets the pixel format when the size changes → set MJPG again after it
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            ok, _ = cap.read()
            if not ok:
                cap.release()
                continue
            fc = int(cap.get(cv2.CAP_PROP_FOURCC))
            fcs = "".join(chr((fc >> 8 * i) & 0xFF) for i in range(4))
            log.info("camera %s via %s: %dx%d @ %.0f fps (%s)", source, name, cap.get(cv2.CAP_PROP_FRAME_WIDTH),
                     cap.get(cv2.CAP_PROP_FRAME_HEIGHT), cap.get(cv2.CAP_PROP_FPS), fcs.replace(chr(0), "") or "?")
            return cap
        raise RuntimeError(f"cannot open camera {source} (tried {order})")

    def _loop(self) -> None:
        period = 1.0 / max(self._cap.get(cv2.CAP_PROP_FPS) or 30.0, 1.0) if self.is_file else 0.0
        while not self._stop.is_set():
            ok, frame = self._cap.read()
            if not ok:
                if self.is_file:  # loop video files
                    self._cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                    continue
                time.sleep(0.01)
                continue
            with self._lock:
                self._frame = frame
                self._ts = time.perf_counter()
                self._seq += 1
            if period:
                time.sleep(period)

    def latest(self) -> tuple[np.ndarray | None, float, int]:
        """Returns (frame BGR, capture timestamp, sequence number)."""
        with self._lock:
            return self._frame, self._ts, self._seq

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=1.0)
        self._cap.release()
