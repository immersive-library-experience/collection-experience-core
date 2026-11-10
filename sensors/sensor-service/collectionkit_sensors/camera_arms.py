"""The camera as a second source in the Mid-360 service: 2D joints per frame, never an image out.
(docs/beeldengeluid-camera-lidar-gebaren.md §3.1; the RTMW source of docs/handover-gebaren-leren-2026-10.md §2.)

Capture and pose run on their own threads; `latest()` hands out the newest observation once and never
blocks. Only keypoints leave this module: a frame lives in the capture and pose threads and is
dropped when the next one comes (werkinstructie camera, design §2.6). The one exception is the
development preview (`preview: true`, localhost only, off by default): a small JPEG of the last frame
with the joints on it, kept in memory for the live view, never written or sent elsewhere.

Two pose models, chosen with `model`:
- MediaPipe pose ("lite", "full", "heavy"): CPU, in VIDEO mode (one instance per thread, timestamps
  strictly increasing). From 2.4 m up with the person small in the frame it finds the person in about
  half the frames; a crop around the person (`crop`, later the lidar's person) helps.
- RTMW whole-body ("rtmw", rtmlib on onnxruntime-directml): GPU, each frame on its own. Measured at
  the desk on 14-10-2026 on the same frames: person found 97 % against 60 %, index fingertips scored
  0.73-0.75 against 0.26-0.73, 49 ms a frame. It also gives 21 keypoints per hand (`hands`), from a
  second model that looks at each wrist at full resolution. Its scores are not MediaPipe visibilities:
  visible wrists score about 0.75, so `minVisibility` wants its own value.

Sides are the person's own: l_wrist is the person's left wrist, which a camera facing them sees on the
right of the image. Pixels are in the ROTATED image (`rotation`), the one the projection is made for.
MediaPipe and rtmlib are imported when a camera is made, so the tests import this module without them.
"""
from __future__ import annotations

import logging
import math
import threading
import time
from collections import deque
from dataclasses import dataclass, field

import numpy as np

log = logging.getLogger("camera")
STALL_S = 1.0       # s: a frame read or a pose pass this slow is logged and counted (25-10: the keypoints stood still for
                    # ~5 s while the lidar ran, and the log said nothing; a read that hangs never reaches the reopen check)

JOINTS = ("nose", "l_eye", "r_eye", "l_ear", "r_ear", "l_shoulder", "r_shoulder", "l_elbow", "r_elbow",
          "l_wrist", "r_wrist", "l_index", "r_index", "l_hip", "r_hip")
MP_INDEX = {"nose": 0, "l_eye": 2, "r_eye": 5, "l_ear": 7, "r_ear": 8, "l_shoulder": 11, "r_shoulder": 12,
            "l_elbow": 13, "r_elbow": 14, "l_wrist": 15, "r_wrist": 16, "l_index": 19, "r_index": 20,
            "l_hip": 23, "r_hip": 24}
ROTATION_NAMES = ("none", "cw", "ccw", "180")


# ---- what the camera sees ---------------------------------------------------------------------------
@dataclass
class Joint:
    x: float                    # pixels, rotated image
    y: float
    visibility: float           # 0..1 (MediaPipe visibility, or the RTMW keypoint score)


@dataclass
class CamPerson:
    joints: dict[str, Joint]
    score: float                # mean visibility of shoulders and hips
    bbox: tuple[float, float, float, float]
    hands: dict[str, np.ndarray] = field(default_factory=dict)      # RTMW: 'l'/'r' -> (21, 3) x, y, score
    refined: dict[str, np.ndarray] = field(default_factory=dict)    # RTMW hand model, per side it ran on (21, 3):
    # recorded for the model lab only; hands/joints stay the whole-body model's (20-10: the hand model missed
    # the hand in 42-73 % of the hands, its fingertip 250-550 px from the S3's touch, the body model's 94-100)

    def xy(self, name: str, min_visibility: float = 0.0) -> np.ndarray | None:
        j = self.joints.get(name)
        if j is None or j.visibility < min_visibility:
            return None
        return np.array([j.x, j.y])

    def head_xy(self, min_visibility: float = 0.3) -> np.ndarray | None:
        pts = [p for p in (self.xy(n, min_visibility) for n in ("nose", "l_eye", "r_eye", "l_ear", "r_ear")) if p is not None]
        return np.mean(pts, axis=0) if pts else None


@dataclass
class CamObs:
    t_read: float               # perf_counter right after cap.read() (raw: this is what is recorded)
    t: float                    # t_read - latency_s: the estimated capture time, only for the fusion
    seq: int                    # capture counter; gaps are frames the pose had no time for
    width: int                  # of the rotated image
    height: int
    persons: list[CamPerson]
    crop: tuple[int, int, int, int] | None = None
    cost_ms: float = 0.0
    model: str = ""


def _r(v: float, nd: int) -> float:
    return round(float(v), nd)


def person_to_row(p: CamPerson) -> dict:
    row = {"score": _r(p.score, 3), "bbox": [_r(v, 1) for v in p.bbox],
           "joints": {k: [_r(j.x, 1), _r(j.y, 1), _r(j.visibility, 3)] for k, j in p.joints.items()}}
    if p.hands:
        row["hands"] = {s: [[_r(x, 1), _r(y, 1), _r(c, 3)] for x, y, c in kp] for s, kp in p.hands.items()}
    if p.refined:
        row["handsRefined"] = {s: [[_r(x, 1), _r(y, 1), _r(c, 3)] for x, y, c in kp] for s, kp in p.refined.items()}
    return row


def person_from_row(row: dict) -> CamPerson:
    joints = {k: Joint(float(v[0]), float(v[1]), float(v[2])) for k, v in row.get("joints", {}).items()}
    hands = {s: np.asarray(kp, dtype=float).reshape(-1, 3) for s, kp in (row.get("hands") or {}).items()}
    refined = {s: np.asarray(kp, dtype=float).reshape(-1, 3) for s, kp in (row.get("handsRefined") or {}).items()}
    return CamPerson(joints, float(row.get("score", 0.0)), tuple(row.get("bbox", (0, 0, 0, 0))), hands, refined)


def obs_to_row(obs: CamObs) -> dict:
    """A row of a session's camera.jsonl (design §3.4): raw tRead, the latency is in the manifest."""
    return {"tRead": _r(obs.t_read, 6), "seq": obs.seq, "w": obs.width, "h": obs.height,
            "crop": list(obs.crop) if obs.crop else None, "model": obs.model, "costMs": _r(obs.cost_ms, 2),
            "persons": [person_to_row(p) for p in obs.persons]}


def obs_from_row(row: dict, latency_s: float) -> CamObs:
    t_read = float(row["tRead"])
    return CamObs(t_read, t_read - latency_s, int(row.get("seq", 0)), int(row.get("w", 0)), int(row.get("h", 0)),
                  [person_from_row(p) for p in row.get("persons", [])],
                  tuple(row["crop"]) if row.get("crop") else None, float(row.get("costMs", 0.0)), str(row.get("model", "")))


# ---- configuration ------------------------------------------------------------------------------------
@dataclass
class CameraConfig:      # config block "camera"
    enabled: bool = False
    index: int = 0
    width: int = 1920
    height: int = 1080
    fps: int = 30
    backend: str = "msmf"                 # "msmf" | "dshow" | "any"
    rotation: str = "none"                # "none" | "cw" | "ccw" | "180" | "auto" (diagnostic: tries all four)
    model: str = "full"                   # "lite" | "full" | "heavy" (MediaPipe) | "rtmw"
    rtmw_mode: str = "performance"        # rtmlib Wholebody mode
    device: str = "dml"                   # RTMW: "dml" (DirectML, any GPU on Windows) | "cpu" | "cuda"
    hand_refine: bool = True              # RTMW: the hand model at each wrist
    num_poses: int = 2
    fallback_ms: float = 40.0             # MediaPipe: cost above this for 2 s -> lite on the crop
    latency_s: float = 0.06               # capture -> read, first guess; measured by /camcal/lag
    min_visibility: float = 0.5
    crop: tuple[int, int, int, int] | None = None   # static crop (rotated image) until there is a projection
    hfov_deg: float = 70.0                # for K while `intrinsics` is missing
    intrinsics: list[list[float]] | None = None
    distortion: list[float] | None = None           # OpenCV k1 k2 p1 p2 [k3] from a chessboard lens calibration
    calibrated_size: tuple[int, int] | None = None  # the (rotated) image size intrinsics + distortion belong to
    reopen_s: float = 5.0                 # watchdog: 2 s without a frame -> release and reopen, every reopen_s
    idle_hz: float = 5.0                  # pose rate while nobody is in the zone and nothing is calibrated
    preview: bool = False                 # dev only: a small image in the live view (localhost)
    preview_width: int = 640

    @staticmethod
    def from_dict(d: dict | None) -> "CameraConfig":
        c = CameraConfig()
        if not d:
            return c
        names = {"enabled": "enabled", "index": "index", "width": "width", "height": "height", "fps": "fps",
                 "backend": "backend", "rotation": "rotation", "model": "model", "rtmwMode": "rtmw_mode",
                 "device": "device", "handRefine": "hand_refine", "numPoses": "num_poses", "fallbackMs": "fallback_ms",
                 "latencyS": "latency_s", "minVisibility": "min_visibility", "hfovDeg": "hfov_deg",
                 "reopenS": "reopen_s", "idleHz": "idle_hz", "preview": "preview", "previewWidth": "preview_width"}
        for key, attr in names.items():
            if key in d and d[key] is not None:
                setattr(c, attr, type(getattr(c, attr))(d[key]))
        if d.get("crop"):
            c.crop = tuple(int(v) for v in d["crop"])
        if d.get("intrinsics"):
            c.intrinsics = [[float(v) for v in r] for r in d["intrinsics"]]
        if d.get("distortion"):
            c.distortion = [float(v) for v in d["distortion"]]
            if len(c.distortion) not in (4, 5):
                raise ValueError("camera.distortion: k1, k2, p1, p2 and optionally k3")
        if d.get("calibratedSize"):
            c.calibrated_size = tuple(int(v) for v in d["calibratedSize"])
        if c.rotation not in ROTATION_NAMES + ("auto",):
            raise ValueError(f"camera.rotation {c.rotation!r}: one of {', '.join(ROTATION_NAMES)} or auto")
        if c.model not in ("lite", "full", "heavy", "rtmw"):
            raise ValueError(f"camera.model {c.model!r}: lite, full, heavy or rtmw")
        return c

    def to_dict(self) -> dict:
        return {"enabled": self.enabled, "index": self.index, "width": self.width, "height": self.height, "fps": self.fps,
                "backend": self.backend, "rotation": self.rotation, "model": self.model, "rtmwMode": self.rtmw_mode,
                "device": self.device, "handRefine": self.hand_refine, "numPoses": self.num_poses,
                "fallbackMs": self.fallback_ms, "latencyS": self.latency_s, "minVisibility": self.min_visibility,
                "crop": list(self.crop) if self.crop else None, "hfovDeg": self.hfov_deg, "intrinsics": self.intrinsics,
                "distortion": self.distortion, "calibratedSize": list(self.calibrated_size) if self.calibrated_size else None,
                "reopenS": self.reopen_s, "idleHz": self.idle_hz, "preview": self.preview, "previewWidth": self.preview_width}


@dataclass
class Lens:
    """The camera's own distortion, from a chessboard lens calibration (camera.intrinsics + camera.distortion
    on the rotated image at camera.calibratedSize). The service moves every keypoint to where a pinhole camera
    with K would see it, before the projection, the camera calibration and the fusion (19-10: the 100 degree
    lens taken as a pinhole put the hands at the edge of the image tens of cm off, so the fused depth fell
    back to 'bone'); the crop for the pose goes the other way (distort). Recordings keep the keypoints as
    the model saw them, so a later lens calibration still applies to them."""
    K: np.ndarray
    dist: np.ndarray
    size: tuple[int, int]

    @staticmethod
    def from_config(cfg: "CameraConfig") -> "Lens | None":
        if not cfg.intrinsics or not cfg.distortion:
            return None
        size = cfg.calibrated_size or ((cfg.height, cfg.width) if cfg.rotation in ("cw", "ccw") else (cfg.width, cfg.height))
        return Lens(np.asarray(cfg.intrinsics, dtype=float), np.asarray(cfg.distortion, dtype=float), size)

    def K_at(self, w: int, h: int) -> np.ndarray:
        """K for an image of w x h (the same lens at another capture size)."""
        return np.diag([w / self.size[0], h / self.size[1], 1.0]) @ self.K

    def undistort(self, px, w: int, h: int) -> np.ndarray:
        """The inverse of distort: OpenCV's fixed-point iteration, but run to convergence (undistortPoints
        stops after 5 steps, which at the corners of a 100 degree lens leaves pixels; and its signature
        differs between OpenCV 4 and 5)."""
        px = np.asarray(px, dtype=float).reshape(-1, 2)
        if len(px) == 0:
            return px
        K = self.K_at(w, h)
        xd, yd = (px[:, 0] - K[0, 2]) / K[0, 0], (px[:, 1] - K[1, 2]) / K[1, 1]
        k1, k2, p1, p2, k3 = (list(self.dist) + [0.0])[:5]
        x, y = xd.copy(), yd.copy()
        for _ in range(100):
            r2 = x * x + y * y
            radial = 1 + k1 * r2 + k2 * r2 ** 2 + k3 * r2 ** 3
            nx = (xd - 2 * p1 * x * y - p2 * (r2 + 2 * x * x)) / radial
            ny = (yd - p1 * (r2 + 2 * y * y) - 2 * p2 * x * y) / radial
            done = max(np.abs(nx - x).max(), np.abs(ny - y).max()) < 1e-9
            x, y = nx, ny
            if done:
                break
        return np.stack([x * K[0, 0] + K[0, 2], y * K[1, 1] + K[1, 2]], axis=1)

    def distort(self, px, w: int, h: int) -> np.ndarray:
        """Pinhole pixels -> where this lens puts them (OpenCV's model, k1 k2 p1 p2 k3)."""
        K = self.K_at(w, h)
        px = np.asarray(px, dtype=float).reshape(-1, 2)
        x, y = (px[:, 0] - K[0, 2]) / K[0, 0], (px[:, 1] - K[1, 2]) / K[1, 1]
        k1, k2, p1, p2, k3 = (list(self.dist) + [0.0])[:5]
        r2 = x * x + y * y
        radial = 1 + k1 * r2 + k2 * r2 ** 2 + k3 * r2 ** 3
        xd = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
        yd = y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
        return np.stack([xd * K[0, 0] + K[0, 2], yd * K[1, 1] + K[1, 2]], axis=1)

    def distort_box(self, box, w: int, h: int) -> tuple[int, int, int, int]:
        """A pinhole box -> the box around it in the camera's own image (corners and edge middles: barrel
        distortion bows the edges)."""
        x0, y0, x1, y1 = box
        xm, ym = (x0 + x1) / 2, (y0 + y1) / 2
        d = self.distort([(x0, y0), (xm, y0), (x1, y0), (x1, ym), (x1, y1), (xm, y1), (x0, y1), (x0, ym)], w, h)
        return (int(max(0, d[:, 0].min())), int(max(0, d[:, 1].min())), int(min(w, d[:, 0].max())), int(min(h, d[:, 1].max())))


def undistort_obs(obs: CamObs, lens: Lens) -> CamObs:
    """Every keypoint (joints, hands, the hand model's hands) and the box of each person to the pinhole image."""
    w, h = obs.width, obs.height
    persons = []
    for p in obs.persons:
        names = list(p.joints)
        parts = [np.array([[p.joints[n].x, p.joints[n].y] for n in names], dtype=float).reshape(-1, 2)]
        parts += [np.asarray(kp, dtype=float)[:, :2] for kp in p.hands.values()]
        parts += [np.asarray(kp, dtype=float)[:, :2] for kp in p.refined.values()]
        x0, y0, x1, y1 = p.bbox
        parts.append(np.array([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], dtype=float))
        und = lens.undistort(np.concatenate(parts), w, h)
        k = len(names)
        joints = {n: Joint(float(und[i, 0]), float(und[i, 1]), p.joints[n].visibility) for i, n in enumerate(names)}
        hands, refined = {}, {}
        for side, kp in p.hands.items():
            hands[side] = np.concatenate([und[k:k + len(kp)], np.asarray(kp, dtype=float)[:, 2:3]], axis=1)
            k += len(kp)
        for side, kp in p.refined.items():
            refined[side] = np.concatenate([und[k:k + len(kp)], np.asarray(kp, dtype=float)[:, 2:3]], axis=1)
            k += len(kp)
        box = und[k:k + 4]
        persons.append(CamPerson(joints, p.score, (float(box[:, 0].min()), float(box[:, 1].min()), float(box[:, 0].max()),
                                                   float(box[:, 1].max())), hands, refined))
    return CamObs(obs.t_read, obs.t, obs.seq, w, h, persons, obs.crop, obs.cost_ms, obs.model)


def rotate(img: np.ndarray, rotation: str) -> np.ndarray:
    import cv2
    code = {"cw": cv2.ROTATE_90_CLOCKWISE, "ccw": cv2.ROTATE_90_COUNTERCLOCKWISE, "180": cv2.ROTATE_180}.get(rotation)
    return img if code is None else cv2.rotate(img, code)


def _clip_crop(crop, w: int, h: int) -> tuple[int, int, int, int] | None:
    if crop is None:
        return None
    x0, y0, x1, y1 = (int(round(v)) for v in crop)
    x0, y0, x1, y1 = max(0, x0), max(0, y0), min(w, x1), min(h, y1)
    if x1 - x0 < 32 or y1 - y0 < 32:
        return None
    return x0, y0, x1, y1


# ---- the pose models ------------------------------------------------------------------------------
class MediaPipePose:
    """MediaPipe PoseLandmarker in VIDEO mode (or IMAGE mode for the rotation diagnostic)."""

    def __init__(self, model: str = "full", num_poses: int = 2, model_path: str | None = None, video: bool = True) -> None:
        import mediapipe as mp
        from mediapipe.tasks import python as mpp
        from mediapipe.tasks.python import vision

        from .models import model_path as fetch
        self._mp = mp
        self.video = video
        path = model_path or str(fetch(f"pose_landmarker_{model}.task"))
        opts = vision.PoseLandmarkerOptions(
            base_options=mpp.BaseOptions(model_asset_path=path),
            running_mode=vision.RunningMode.VIDEO if video else vision.RunningMode.IMAGE, num_poses=num_poses,
            min_pose_detection_confidence=0.4, min_pose_presence_confidence=0.4, min_tracking_confidence=0.4)
        self._task = vision.PoseLandmarker.create_from_options(opts)
        self._last_ts = -1
        self.name = model

    def __call__(self, img: np.ndarray, crop, ts_ms: int | None = None) -> list[CamPerson]:
        import cv2
        x0, y0 = 0, 0
        region = img
        if crop is not None:
            x0, y0, x1, y1 = crop
            region = img[y0:y1, x0:x1]
        h, w = region.shape[:2]
        rgb = cv2.cvtColor(region, cv2.COLOR_BGR2RGB)
        image = self._mp.Image(image_format=self._mp.ImageFormat.SRGB, data=np.ascontiguousarray(rgb))
        if self.video:
            ts = int(ts_ms if ts_ms is not None else time.perf_counter() * 1000)
            if ts <= self._last_ts:
                ts = self._last_ts + 1
            self._last_ts = ts
            res = self._task.detect_for_video(image, ts)
        else:
            res = self._task.detect(image)
        out = []
        for lms in res.pose_landmarks or []:
            joints = {}
            for name, i in MP_INDEX.items():
                lm = lms[i]
                vis = getattr(lm, "visibility", None)
                joints[name] = Joint(x0 + float(lm.x) * w, y0 + float(lm.y) * h, 1.0 if vis is None else float(vis))
            seen = [j for j in joints.values() if j.visibility >= 0.3] or list(joints.values())
            xs, ys = [j.x for j in seen], [j.y for j in seen]
            score = float(np.mean([joints[n].visibility for n in ("l_shoulder", "r_shoulder", "l_hip", "r_hip")]))
            out.append(CamPerson(joints, score, (min(xs), min(ys), max(xs), max(ys))))
        return out

    def close(self) -> None:
        try:
            self._task.close()
        except Exception:  # noqa: BLE001
            pass


RTMW_BODY = {"nose": 0, "l_eye": 1, "r_eye": 2, "l_ear": 3, "r_ear": 4, "l_shoulder": 5, "r_shoulder": 6,
             "l_elbow": 7, "r_elbow": 8, "l_wrist": 9, "r_wrist": 10, "l_hip": 11, "r_hip": 12}
RTMW_HAND_START = {"l": 91, "r": 112}          # COCO-WholeBody: 21 keypoints per hand from here
RTMW_HAND_MODEL = ("https://download.openmmlab.com/mmpose/v1/projects/rtmposev1/onnx_sdk/"
                   "rtmpose-m_simcc-hand5_pt-aic-coco_210e-256x256-74fb594_20230320.zip")
WEAK_BOX = 0.4      # a person box lower than this share of the tallest is no user (a poster, someone far behind)


def _rtmlib():
    """rtmlib with a DirectML device ('dml') next to its cpu/cuda ones."""
    try:
        import onnxruntime as ort
        from rtmlib.tools import base
    except ImportError as e:
        raise RuntimeError("camera.model 'rtmw' needs onnxruntime-directml and rtmlib in the venv "
                           "(pip install onnxruntime-directml==1.24.4; pip install --no-deps rtmlib==0.0.16)") from e
    ort.set_default_logger_severity(3)
    base.RTMLIB_SETTINGS["onnxruntime"].setdefault("dml", "DmlExecutionProvider")
    from rtmlib import YOLOX, RTMPose, Wholebody
    return YOLOX, RTMPose, Wholebody


class RtmwPose:
    """RTMW whole-body on the GPU (from the model lab's rtm_pose.py, the session
    "Local AI models for installations"): a person detector, the whole-body model on each person, and
    the hand model on a square around each wrist at full resolution, recorded apart ('refined'; the
    service keeps the whole-body hand, 20-10). The models come from download.openmmlab.com on first use
    (~385 MB into %USERPROFILE%\\.cache\\rtmlib): fetch them before the machine goes on site."""

    def __init__(self, mode: str = "performance", device: str = "dml", hand_refine: bool = True,
                 num_poses: int = 2) -> None:
        YOLOX, RTMPose, Wholebody = _rtmlib()
        spec = Wholebody.MODE[mode]
        self.det = YOLOX(spec["det"], model_input_size=spec["det_input_size"], backend="onnxruntime", device=device)
        self.pose = RTMPose(spec["pose"], model_input_size=spec["pose_input_size"], backend="onnxruntime", device=device)
        self.hand = RTMPose(RTMW_HAND_MODEL, model_input_size=(256, 256), backend="onnxruntime", device=device) if hand_refine else None
        self.name = f"rtmw-{mode}" + ("+hand" if hand_refine else "")
        self.num_poses = num_poses
        self.hands_wanted = True        # set per frame by CameraArms (set_hands): the hand model costs ~20 ms
        self.last = {"boxes": 0, "kept": 0, "hands": 0}

    @staticmethod
    def keep_boxes(boxes: np.ndarray, max_n: int, min_rel: float = WEAK_BOX) -> np.ndarray:
        """The person boxes worth the whole-body model (~13 ms each): at most max_n, the biggest first, none
        lower than min_rel of the tallest (19-10: a poster on the wall was a second 'person' in every frame)."""
        if len(boxes) <= 1:
            return boxes
        h = boxes[:, 3] - boxes[:, 1]
        order = [int(i) for i in np.argsort(-(h * (boxes[:, 2] - boxes[:, 0])), kind="stable") if h[i] >= min_rel * h.max()]
        return boxes[order[:max(1, max_n)]]

    def __call__(self, img: np.ndarray, crop, ts_ms: int | None = None) -> list[CamPerson]:
        x0, y0 = 0, 0
        region = img
        if crop is not None:
            x0, y0, x1, y1 = crop
            region = img[y0:y1, x0:x1]
        found = np.asarray(self.det(region), dtype=float).reshape(-1, 4)
        boxes = self.keep_boxes(found, self.num_poses)
        self.last = {"boxes": len(found), "kept": len(boxes), "hands": 0}
        if len(boxes) == 0:
            return []
        kps, scores = self.pose(region, bboxes=boxes)
        persons: list[CamPerson] = []
        hand_boxes, owners = [], []
        for i in range(len(kps)):
            kp = np.asarray(kps[i], dtype=float) + (x0, y0)
            sc = np.clip(np.asarray(scores[i], dtype=float), 0.0, 1.0)
            joints = {name: Joint(float(kp[j, 0]), float(kp[j, 1]), float(sc[j])) for name, j in RTMW_BODY.items()}
            hands = {}
            for side, start in RTMW_HAND_START.items():
                hk = np.concatenate([kp[start:start + 21], sc[start:start + 21, None]], axis=1)
                hands[side] = hk
                joints[f"{side}_index"] = Joint(float(hk[8, 0]), float(hk[8, 1]), float(hk[8, 2]))
            box = tuple(float(v) for v in boxes[i] + (x0, y0, x0, y0))
            persons.append(CamPerson(joints, float(np.mean(sc[[5, 6, 11, 12]])), box, hands))
            if self.hand is not None and self.hands_wanted:
                for side in ("l", "r"):
                    hb = self.hand_box(joints, side, box)
                    if hb is not None:
                        hand_boxes.append(hb)
                        owners.append((len(persons) - 1, side))
        if hand_boxes:
            self.last["hands"] = len(hand_boxes)
            hk, hs = self.hand(img, bboxes=hand_boxes)
            for (pi, side), k, s in zip(owners, hk, hs):
                refined = np.concatenate([np.asarray(k, dtype=float), np.clip(np.asarray(s, dtype=float), 0, 1)[:, None]], axis=1)
                persons[pi].refined[side] = refined          # recorded as it came; the body model's hand stays
        return persons

    @staticmethod
    def hand_box(joints: dict[str, Joint], side: str, person_box) -> list[float] | None:
        """A square around the hand: beyond the wrist along the forearm, as big as the forearm (or a
        tenth of the person when the elbow is not seen)."""
        w, e = joints[f"{side}_wrist"], joints[f"{side}_elbow"]
        if w.visibility < 0.3:
            return None
        height = max(1.0, person_box[3] - person_box[1])
        if e.visibility >= 0.3:
            fx, fy = w.x - e.x, w.y - e.y
            cx, cy = w.x + 0.5 * fx, w.y + 0.5 * fy
            half = max(0.9 * float(math.hypot(fx, fy)), 0.06 * height)
        else:
            cx, cy, half = w.x, w.y, 0.10 * height
        return [cx - half, cy - half, cx + half, cy + half]

    def close(self) -> None:
        pass


def make_pose(cfg: CameraConfig, model_path: str | None = None, model: str | None = None, video: bool = True):
    model = model or cfg.model
    if model == "rtmw":
        return RtmwPose(cfg.rtmw_mode, cfg.device, cfg.hand_refine, cfg.num_poses)
    return MediaPipePose(model, cfg.num_poses, model_path, video)


# ---- capture ----------------------------------------------------------------------------------------
class OpenCvCapture:
    """cv2.VideoCapture with MJPG at the configured size (DirectShow forgets the format when the size
    changes, so it is set again). The camera at cfg.index only when it gives that size: after its USB came
    loose Windows numbered the cameras anew and index 0 was the laptop's webcam (21-10), so then the other
    indices are tried for one that does; which one it became is logged."""

    MAX_INDEX = 4

    def __init__(self, cfg: CameraConfig) -> None:
        import cv2
        backend = {"dshow": cv2.CAP_DSHOW, "msmf": cv2.CAP_MSMF, "any": cv2.CAP_ANY}.get(cfg.backend, cv2.CAP_ANY)
        opened: dict[int, object] = {}

        def probe(i: int):
            cap = cv2.VideoCapture(i, backend)
            if not cap.isOpened():
                cap.release()
                return None
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, cfg.width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg.height)
            cap.set(cv2.CAP_PROP_FPS, cfg.fps)
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            opened[i] = cap
            return int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))

        self.index, sizes = self.pick_index(cfg, probe, self.MAX_INDEX)
        for i, cap in opened.items():
            if i != self.index:
                cap.release()
        self.cap = opened.get(self.index) or cv2.VideoCapture(self.index, backend)
        size = sizes.get(self.index)
        if size != (cfg.width, cfg.height):
            log.error("camera: no camera gives %dx%d (seen: %s); index %d as configured, at %s", cfg.width, cfg.height,
                      sizes, self.index, size)
        elif self.index != cfg.index:
            log.warning("camera: index %d gives %s, not %dx%d: using index %d", cfg.index, sizes.get(cfg.index),
                        cfg.width, cfg.height, self.index)
        else:
            log.info("camera: index %d at %dx%d", self.index, *size)

    @staticmethod
    def pick_index(cfg: CameraConfig, probe, max_index: int = 4) -> tuple[int, dict]:
        """The configured index if it gives the configured size, else the first index that does, else the
        configured one. probe(i) -> (width, height) or None (no camera there). Returns (index, sizes seen)."""
        want = (cfg.width, cfg.height)
        sizes: dict[int, tuple[int, int] | None] = {cfg.index: probe(cfg.index)}
        if sizes[cfg.index] == want:
            return cfg.index, sizes
        for i in range(max_index):
            if i == cfg.index:
                continue
            sizes[i] = probe(i)
            if sizes[i] == want:
                return i, sizes
        return cfg.index, sizes

    def read(self):
        return self.cap.read()

    def release(self) -> None:
        self.cap.release()


# ---- the source ---------------------------------------------------------------------------------------
class CameraArms:
    """Capture + pose on their own threads; latest() gives the newest CamObs once.

    `capture_factory` and `pose_factory` are for tests (frames and joints made up in the test); by
    default a cv2 camera and the configured model."""

    def __init__(self, cfg: CameraConfig, model_path: str | None = None, *, capture_factory=None, pose_factory=None,
                 clock=time.perf_counter) -> None:
        self.cfg = cfg
        self.clock = clock
        self._capture_factory = capture_factory or (lambda: OpenCvCapture(cfg))
        self._pose_factory = pose_factory or (lambda model=None, video=True: make_pose(cfg, model_path, model, video))
        self.rotation = cfg.rotation
        self.model = cfg.model
        self._lock = threading.Lock()
        self._new = threading.Event()
        self._run = True
        self._frame: tuple[np.ndarray, float, int] | None = None
        self._obs: CamObs | None = None
        self._crop = cfg.crop
        self._idle = False
        self._hands = True
        self._preview: tuple[bytes, int] | None = None
        self._taken = -1
        self.reopens, self.drops, self.errors, self.stalls = 0, 0, 0, 0
        self.last_error = ""
        self.pose_alive = False
        self._done: deque = deque(maxlen=120)          # (t, found any person, cost, hand model ran)
        self.skipped = 0                                # person boxes the whole-body model never saw
        self._reads: deque = deque(maxlen=90)           # read times of captured frames: the camera's own rate
        self._cost = 0.0
        self._slow_since: float | None = None
        self.fallback_hold_s = 2.0
        self._cap = self._capture_factory()
        self._threads = [threading.Thread(target=self._capture_loop, daemon=True, name="camera-capture"),
                         threading.Thread(target=self._pose_loop, daemon=True, name="camera-pose")]
        for t in self._threads:
            t.start()
        log.info("camera %d: %dx%d@%d, model %s, rotation %s%s", cfg.index, cfg.width, cfg.height, cfg.fps,
                 cfg.model, cfg.rotation, " (PREVIEW ON: images stay on this machine, localhost only)" if cfg.preview else "")

    # ---- control (from the service's main loop) ----
    def set_focus(self, box: tuple[int, int, int, int] | None) -> None:
        """The crop pose runs in (rotated image); None = cfg.crop or the whole image. The service moves
        it with hysteresis (design §3.1)."""
        with self._lock:
            self._crop = box if box is not None else self.cfg.crop

    def set_idle(self, idle: bool) -> None:
        """Nobody in the zone and no calibration: pose at idle_hz instead of every frame (CPU/GPU)."""
        self._idle = bool(idle)

    def set_hands(self, wanted: bool) -> None:
        """The RTMW hand model (~20 ms of ~50 a frame) only while the lidar sees an arm or the camera is
        being calibrated (its fingertip comes only from the hand model); the whole-body hand stays."""
        self._hands = bool(wanted)

    def latest(self) -> CamObs | None:
        with self._lock:
            obs, self._obs = self._obs, None
        return obs

    def preview_jpeg(self) -> tuple[bytes, int] | None:
        with self._lock:
            return self._preview

    def stats(self) -> dict:
        now = self.clock()
        with self._lock:
            recent = [d for d in self._done if now - d[0] <= 2.0]
            last = self._done[-1][0] if self._done else 0.0
            crop = list(self._crop) if self._crop else None
            reads = [t for t in self._reads if now - t <= 2.0]
        span = (recent[-1][0] - recent[0][0]) if len(recent) >= 2 else 0.0
        rspan = (reads[-1] - reads[0]) if len(reads) >= 2 else 0.0
        return {"alive": self.pose_alive and last > 0 and now - last <= 2.0,
                "fps": round((len(recent) - 1) / span, 1) if span > 0 else 0.0,
                # what the camera delivers: on 19-10 afternoon it fell to 15 (auto exposure in less light?),
                # which halves the pose rate and adds latency (modellab, seq over tRead in camera.jsonl)
                "captureFps": round((len(reads) - 1) / rspan, 1) if rspan > 0 else 0.0,
                "costMs": round(self._cost, 1), "model": self.model, "rotation": self.rotation,
                "found": round(sum(1 for d in recent if d[1]) / len(recent), 2) if recent else 0.0,
                "crop": crop, "reopens": self.reopens, "drops": self.drops, "errors": self.errors,
                "lastError": self.last_error, "idle": self._idle, "preview": self.cfg.preview, "stalls": self.stalls,
                "hands": round(sum(1 for d in recent if d[3]) / len(recent), 2) if recent else 0.0, "skipped": self.skipped}

    def close(self) -> None:
        self._run = False
        self._new.set()
        for t in self._threads:
            t.join(timeout=2.0)
        try:
            self._cap.release()
        except Exception:  # noqa: BLE001
            pass

    # ---- threads ----
    def _capture_loop(self) -> None:
        seq, last_ok, last_try = 0, self.clock(), 0.0
        while self._run:
            t0 = self.clock()
            try:
                ok, frame = self._cap.read()
            except Exception as e:  # noqa: BLE001
                ok, frame = False, None
                self.last_error = f"read: {e}"
            now = self.clock()
            if now - t0 > STALL_S:
                self._stall("read", now - t0)
            if ok and frame is not None:
                seq += 1
                last_ok = now
                with self._lock:
                    self._reads.append(now)
                    if self._frame is not None and self._frame[2] != self._taken:
                        self.drops += 1
                    self._frame = (frame, now, seq)
                self._new.set()
            elif now - last_ok > 2.0 and now - last_try > self.cfg.reopen_s:
                last_try = now
                self.last_error = f"no frame for {now - last_ok:.1f} s: reopening camera {self.cfg.index}"
                log.warning(self.last_error)
                try:
                    self._cap.release()
                except Exception:  # noqa: BLE001
                    pass
                try:
                    self._cap = self._capture_factory()
                    self.reopens += 1
                except Exception as e:  # noqa: BLE001
                    self.last_error = f"reopen: {e}"
            else:
                time.sleep(0.005)

    def _stall(self, what: str, seconds: float) -> None:
        self.stalls += 1
        self.last_error = f"{what} took {seconds:.1f} s"
        log.warning("camera: %s took %.1f s (stall %d)", what, seconds, self.stalls)

    def _next_frame(self, timeout: float = 0.5):
        if not self._new.wait(timeout):
            return None
        self._new.clear()
        with self._lock:
            if self._frame is None:
                return None
            frame, t_read, seq = self._frame
            self._taken = seq
            return frame, t_read, seq, self._crop

    def _choose_rotation(self) -> str:
        """rotation 'auto' (diagnostic): 15 frames per rotation through an IMAGE-mode model, the best
        mean score of shoulders and hips wins; logged and shown in the state. Never put 'auto' in a
        config: the projection belongs to one rotation."""
        try:
            probe = self._pose_factory(None, False)
        except Exception as e:  # noqa: BLE001
            self.last_error = f"rotation auto: {e}"
            return "none"
        scores = {}
        for rot in ROTATION_NAMES:
            vals = []
            while len(vals) < 15 and self._run:
                got = self._next_frame()
                if got is None:
                    continue
                img = rotate(got[0], rot)
                persons = probe(img, None, None)
                vals.append(max((p.score for p in persons), default=0.0))
            scores[rot] = float(np.mean(vals)) if vals else 0.0
        if hasattr(probe, "close"):
            probe.close()
        best = max(scores, key=scores.get)
        log.info("camera rotation auto: %s wins (%s)", best, ", ".join(f"{k} {v:.2f}" for k, v in scores.items()))
        return best

    def _pose_loop(self) -> None:
        if self.rotation == "auto":
            self.rotation = self._choose_rotation()
        pose, retry_at = None, 0.0               # after a failure a new model at most every 10 s
        last_run = 0.0
        while self._run:
            if pose is None:
                if self.clock() < retry_at:
                    time.sleep(0.05)
                    continue
                try:
                    pose = self._pose_factory(self.model, True)
                    self.pose_alive = True
                except Exception as e:  # noqa: BLE001
                    self.last_error = f"pose model: {e}"
                    self.errors += 1
                    self.pose_alive = False
                    retry_at = self.clock() + 10.0
                    log.error("camera: %s", self.last_error)
                    continue
            got = self._next_frame()
            if got is None:
                continue
            frame, t_read, seq, crop = got
            if self._idle and t_read - last_run < 1.0 / max(self.cfg.idle_hz, 0.1):
                continue
            last_run = t_read
            img = rotate(frame, self.rotation)
            h, w = img.shape[:2]
            crop = _clip_crop(crop, w, h)
            if hasattr(pose, "hands_wanted"):
                pose.hands_wanted = self._hands
            t0 = self.clock()
            try:
                persons = pose(img, crop, int(t_read * 1000))
            except Exception as e:  # noqa: BLE001 - the source stays up; a new model after 10 s
                self.last_error = f"pose: {e}"
                self.errors += 1
                self.pose_alive = False
                log.warning("camera %s", self.last_error)
                if hasattr(pose, "close"):
                    pose.close()
                pose = None
                retry_at = self.clock() + 10.0
                continue
            cost = 1000.0 * (self.clock() - t0)
            if cost > 1000.0 * STALL_S:
                self._stall("pose", cost / 1000.0)
            obs = CamObs(t_read, t_read - self.cfg.latency_s, seq, w, h, persons, crop, cost, getattr(pose, "name", self.model))
            self._cost = cost if not self._done else 0.9 * self._cost + 0.1 * cost
            preview = self._make_preview(img, persons, crop, seq) if self.cfg.preview else None
            with self._lock:
                self._obs = obs
                info = getattr(pose, "last", None) or {}
                self.skipped += max(0, info.get("boxes", 0) - info.get("kept", 0))
                self._done.append((t_read, bool(persons), cost, bool(info.get("hands"))))
                if preview is not None:
                    self._preview = preview
            pose = self._maybe_fall_back(pose)

    def _maybe_fall_back(self, pose):
        """MediaPipe full/heavy slower than fallback_ms for 2 s: lite instead (logged, in the state)."""
        if self.model not in ("full", "heavy"):
            return pose
        now = self.clock()
        if self._cost <= self.cfg.fallback_ms:
            self._slow_since = None
            return pose
        self._slow_since = self._slow_since or now
        if now - self._slow_since < self.fallback_hold_s:
            return pose
        log.warning("camera: pose %s takes %.0f ms (> %.0f ms for %.0f s): falling back to lite", self.model, self._cost,
                    self.cfg.fallback_ms, self.fallback_hold_s)
        self.model = "lite"
        self._slow_since = None
        if hasattr(pose, "close"):
            pose.close()
        return None                                        # made again on the next pass, now as lite

    def _make_preview(self, img: np.ndarray, persons: list[CamPerson], crop, seq: int) -> tuple[bytes, int] | None:
        import cv2
        h, w = img.shape[:2]
        k = self.cfg.preview_width / float(w)
        small = cv2.resize(img, (self.cfg.preview_width, max(1, int(round(h * k)))), interpolation=cv2.INTER_AREA)
        if crop is not None:
            x0, y0, x1, y1 = (int(round(v * k)) for v in crop)
            cv2.rectangle(small, (x0, y0), (x1, y1), (255, 200, 0), 1)
        for p in persons:
            for name, j in p.joints.items():
                if j.visibility >= self.cfg.min_visibility:
                    color = (60, 60, 255) if name.endswith("index") or name.endswith("wrist") else (80, 220, 80)
                    cv2.circle(small, (int(j.x * k), int(j.y * k)), 3, color, -1)
        ok, buf = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 70])
        return (buf.tobytes(), seq) if ok else None
