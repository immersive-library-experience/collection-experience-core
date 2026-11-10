"""Calibration from the data itself: the lidar's mount from the floor and two touches, the camera's
pose from still postures, and the camera's latency from one slow wave.
(docs/beeldengeluid-camera-lidar-gebaren.md §2.4 and §3.2, with the findings of
docs/handover-gebaren-leren-2026-10.md §3.2-3.4.)

The window frame is left-handed on purpose (X along the screen, + to the right as the visitor sees it;
Y from the screen towards the visitor; Z up; det -1), like every mount in pointcloud.py. OpenCV works
right-handed, so the camera is solved in a helper frame with Y flipped (MIRROR) and its matrix is
P = K [R MIRROR | t]. Then det(P[:, :3]) is negative and says nothing about which side of the camera a
point is on; `depth_sign` does (never det(M)).

Lessons kept here, with numbers from the simulator (the handover):
- a floor fit without an expected up direction picks a wall: only planes within `max_tilt_deg` of it count;
- the lidar measures a surface and the camera a joint: the camera's head (nose, eyes, ears) sits ~5 cm in
  front of the lidar's head, its fingertip ~6 cm beyond the lidar's hand along the arm. Those offsets are
  put on the lidar side before fitting. Even then an exact camera has an rms of ~20 px on 1080p, so rms is
  shown as a bias per kind, not used as the test: the test is the camera's distance to the lidar against a
  tape measure, and that the camera hangs above the floor on the screen's side of the person;
- one chair distance lets PnP fit a mirrored camera under the floor: two distances, plus a second
  solution grown from the obvious guess (the camera hangs by the lidar and looks at the zone);
- the latency is the lag at which the sideways difference between the camera's fingertip and the
  projected lidar hand is the same on the way out as on the way back, with the lidar hand measured on
  the newest frame alone (a merged hand of someone standing still trails by ~170 ms).
"""
from __future__ import annotations

import hashlib
import logging
import math
from dataclasses import dataclass, field

import numpy as np

from .pointcloud import Mount, Screen

log = logging.getLogger("calibration")

MIRROR = np.diag([1.0, -1.0, 1.0])        # window frame <-> a right-handed helper frame (Y flipped)
UP_HINTS = {"domeDown": (0.0, 0.0, -1.0), "axisToStreet": (1.0, 0.0, 0.0), "axisToStreetCableUp": (-1.0, 0.0, 0.0)}   # up, in sensor coordinates
FOV_LOW_DEG, FOV_HIGH_DEG = -7.0, 52.0    # the Mid-360's band, off the plane of its rotation
HEAD_FORWARD = 0.05                       # m: nose, eyes and ears together, in front of the lidar's head
HEAD_BELOW_TOP = 0.11                     # m: ... and below its top
INDEX_REACH = 0.06                        # m: the fingertip beyond the lidar's hand, along the arm


# ---- the lidar's mount --------------------------------------------------------------------------
@dataclass
class FloorFit:
    normal_sensor: np.ndarray   # (3,) unit, points up (towards the sensor)
    height: float               # m sensor above the floor
    tilt_deg: float             # between normal_sensor and the expected up direction
    inliers: int
    total: int
    rms: float
    below: int = 0              # points more than 10 cm under the plane: a floor has (next to) none

    def to_dict(self) -> dict:
        return {"normalSensor": [round(float(v), 5) for v in self.normal_sensor], "height": round(self.height, 4),
                "tiltDeg": round(self.tilt_deg, 2), "inliers": self.inliers, "total": self.total, "rms": round(self.rms, 4),
                "below": self.below}


def _unit(v) -> np.ndarray:
    v = np.asarray(v, dtype=float)
    return v / np.linalg.norm(v)


BELOW_M = 0.10                 # under the floor by more than this: a point the floor cannot have


def fit_floor(sensor_xyz: np.ndarray, *, up_hint_sensor, max_tilt_deg: float = 35.0,
              height_range: tuple[float, float] = (1.5, 4.0), iters: int = 1000, tol: float = 0.04,
              seed: int = 1) -> FloorFit | None:
    """RANSAC plane on raw sensor points. Only planes whose normal is within `max_tilt_deg` of the
    expected up direction, with the sensor `height_range` above them, and with (next to) nothing under
    them take part: the floor has nothing under it, while a desk top has the floor under it and a
    slanted surface that dips under the floor at the lidar's foot has the floor beyond it under it
    (15-10: 'the lowest plane' alone took such a plane, 26-30 degrees off). Of those, the lowest that
    still carries a fair share of points, then the fullest. The three points of a try come from the
    points well below the sensor: at the desk only ~10 % of the points are floor, and three floor
    points at once were then a matter of luck. Deterministic (seed)."""
    p = np.asarray(sensor_xyz, dtype=float)
    p = p[np.isfinite(p).all(axis=1) & (np.linalg.norm(p, axis=1) > 0.2)]
    if len(p) < 50:
        return None
    up = _unit(up_hint_sensor)
    rng = np.random.default_rng(seed)
    cos_max = math.cos(math.radians(max_tilt_deg))
    low = p[p @ up <= -0.5 * height_range[0]]           # could be floor (lenient: the hint may be some degrees off)
    pool = low if len(low) >= 50 else p
    cands = []                                         # (height, inliers, normal, below)
    for _ in range(iters):
        a, b, c = pool[rng.choice(len(pool), 3, replace=False)]
        n = np.cross(b - a, c - a)
        nn = float(np.linalg.norm(n))
        if nn < 1e-9:
            continue
        n /= nn
        if n @ up < 0:
            n = -n
        if n @ up < cos_max:
            continue
        height = -float(n @ a)                         # the sensor (origin) above the plane
        if not height_range[0] <= height <= height_range[1]:
            continue
        d = p @ n + height
        inl = int((np.abs(d) <= tol).sum())
        cands.append((height, inl, n, int((d < -BELOW_M).sum())))
    if not cands:
        return None
    clean = [c for c in cands if c[3] <= max(20, 0.02 * c[1])]
    cands = clean or cands                             # nothing clean: the old choice, and `below` says so
    best = max(c[1] for c in cands)
    share = [c for c in cands if c[1] >= max(50, 0.25 * best)]
    height, _, n, _ = max(share, key=lambda c: (round(c[0] / tol), c[1]))   # the lowest plane, then the fullest
    for _ in range(3):                                 # least squares on the inliers
        mask = np.abs(p @ n + height) <= tol
        q = p[mask]
        if len(q) < 10:
            break
        centre = q.mean(axis=0)
        _, _, vt = np.linalg.svd(q - centre, full_matrices=False)
        n = vt[2] if vt[2] @ up >= 0 else -vt[2]
        height = -float(n @ centre)
    mask = np.abs(p @ n + height) <= tol
    rms = float(np.sqrt(np.mean((p[mask] @ n + height) ** 2))) if mask.any() else float("nan")
    tilt = math.degrees(math.acos(min(1.0, max(-1.0, float(n @ up)))))
    return FloorFit(n, height, tilt, int(mask.sum()), len(p), rms, int((p @ n + height < -BELOW_M).sum()))


def fov_coverage(mount: Mount, zone: tuple[float, float, float], heights=(1.25, 1.0)) -> dict:
    """Can the lidar see the zone? Per zone corner and height (head, hand): the elevation off the
    sensor's rotation plane, which must lie in -7..52 degrees; and the zone's middle must be outside
    the blind cone of 38 degrees around the rotation axis. `zone` = (half-width, y-min, y-max)."""
    hw, y0, y1 = zone
    rows = []
    reasons = []
    for z in heights:
        for x in (-hw, hw):
            for y in (y0, y1):
                s = mount.to_sensor(np.array([x, y, z], dtype=float))
                el = math.degrees(math.asin(float(s[2]) / float(np.linalg.norm(s))))
                ok = FOV_LOW_DEG <= el <= FOV_HIGH_DEG
                rows.append({"x": x, "y": y, "z": z, "elevationDeg": round(el, 1), "ok": ok})
                if not ok:
                    reasons.append(f"({x:+.2f}, {y:.2f}) op {z:.2f} m ligt op {el:.0f}°, buiten {FOV_LOW_DEG:.0f}..{FOV_HIGH_DEG:.0f}°")
    mid = mount.to_sensor(np.array([0.0, (y0 + y1) / 2, float(np.mean(heights))]))
    from_axis = math.degrees(math.acos(float(mid[2]) / float(np.linalg.norm(mid))))
    if from_axis < 90.0 - FOV_HIGH_DEG:
        reasons.append(f"het midden van de zone ligt {from_axis:.0f}° van de draai-as, in de blinde kegel van "
                       f"{90.0 - FOV_HIGH_DEG:.0f}°: richt de as nooit op de persoon")
    return {"ok": not reasons, "corners": rows, "centreFromAxisDeg": round(from_axis, 1), "reasons": reasons}


@dataclass
class MountProposal:
    mount: Mount
    positioned: bool            # True when the touch on the screen's middle fixed X, Y and the yaw
    touch_z: float | None       # height of that touch above the floor


def mount_from_floor(fit: FloorFit, *, forward_sensor=None, x_axis_sensor=None, origin_sensor=None) -> MountProposal:
    """rows: Z = the floor normal; X from x_axis_sensor (screen middle -> top right corner, projected on
    the floor) and Y = X x Z, or Y from forward_sensor (towards the person) and X = Z x Y. Either way the
    left-handed window frame (det -1, like Mount.axis_to_street). t puts origin_sensor (the fist on the
    screen's middle) at (0, 0, its height); without it t = (0, 0, height) and positioned is False."""
    Z = _unit(fit.normal_sensor)
    if x_axis_sensor is not None:
        x = np.asarray(x_axis_sensor, dtype=float)
        X = _unit(x - (x @ Z) * Z)
        Y = np.cross(X, Z)
    elif forward_sensor is not None:
        f = np.asarray(forward_sensor, dtype=float)
        Y = _unit(f - (f @ Z) * Z)
        X = np.cross(Z, Y)
    else:
        raise ValueError("mount_from_floor: give x_axis_sensor (the corner touch) or forward_sensor")
    rows = np.stack([X, Y, Z])
    if origin_sensor is not None:
        o = np.asarray(origin_sensor, dtype=float)
        touch_z = fit.height + float(Z @ o)
        t = np.array([0.0, 0.0, touch_z]) - rows @ o
        return MountProposal(Mount(rows, t), True, touch_z)
    return MountProposal(Mount(rows, np.array([0.0, 0.0, fit.height])), False, None)


def screen_from_touches(centre_world, corner_world) -> Screen:
    """The monitor from the touch on its middle and on its top right corner (window frame)."""
    c, k = np.asarray(centre_world, dtype=float), np.asarray(corner_world, dtype=float)
    hw, hh = abs(k[0] - c[0]), abs(k[2] - c[2])
    if hw < 0.05 or hh < 0.03:
        raise ValueError(f"the two touches are too close together ({hw:.2f} x {hh:.2f} m): touch the middle and the top right corner")
    return Screen(float(c[0] - hw), float(c[0] + hw), float(c[2] - hh), float(c[2] + hh))


def mount_hash(mount: Mount) -> str:
    """A short fingerprint of rows and t (mm and 1e-4): a projection belongs to the mount it was made on."""
    data = np.concatenate([np.round(mount.rows, 4).ravel(), np.round(mount.t, 3)]).tobytes()
    return hashlib.sha1(data).hexdigest()[:10]


# ---- the camera -----------------------------------------------------------------------------------
def camera_matrix(width: int, height: int, hfov_deg: float, rotation: str = "none") -> np.ndarray:
    """K for the (rotated) image of width x height, principal point in the middle. `hfov_deg` is the
    camera's own horizontal field of view, across its own width: after a quarter turn ('cw', 'ccw')
    that is the rotated image's height (15-10: a camera on its side got a focal length 1.8x too short)."""
    across = height if rotation in ("cw", "ccw") else width
    f = (across / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
    return np.array([[f, 0.0, width / 2.0], [0.0, f, height / 2.0], [0.0, 0.0, 1.0]])


@dataclass
class Correspondence:
    t: float
    world: np.ndarray            # (3,) window frame (the offsets already applied: see corr_head, corr_index)
    pixel: np.ndarray            # (2,) rotated image
    kind: str                    # 'head' | 'index'
    speed: float = 0.0           # m/s of the lidar point over the averaging window


def corr_head(t: float, body, head_px, speed: float = 0.0) -> Correspondence:
    """The camera's head (mean of nose, eyes, ears) against the lidar's head, moved to where those sit."""
    w = np.array([body.x, body.y - HEAD_FORWARD, body.height - HEAD_BELOW_TOP])
    return Correspondence(t, w, np.asarray(head_px, dtype=float), "head", speed)


def corr_index(t: float, arm, tip_px, speed: float = 0.0) -> Correspondence:
    """The camera's index fingertip against the lidar's hand, moved along the arm to the fingertip."""
    along = arm.hand - arm.shoulder
    n = float(np.linalg.norm(along))
    w = arm.hand + (INDEX_REACH * along / n if n > 1e-6 else 0.0)
    return Correspondence(t, np.asarray(w, dtype=float), np.asarray(tip_px, dtype=float), "index", speed)


@dataclass
class Projection:
    P: np.ndarray                # 3x4: window frame -> pixels of the rotated image
    K: np.ndarray                # 3x3
    depth_sign: int = 1          # +1/-1: the sign that gives the inliers a positive depth (never det(M))
    rms_px: float = float("nan")
    inliers: int = 0
    samples: int = 0
    mount_hash: str = ""
    rms_by_kind: dict = field(default_factory=dict)
    checks: dict = field(default_factory=dict)

    def to_dict(self) -> dict:
        return {"P": [[round(float(v), 9) for v in r] for r in self.P], "K": [[round(float(v), 6) for v in r] for r in self.K],
                "depthSign": self.depth_sign, "rmsPx": None if math.isnan(self.rms_px) else round(self.rms_px, 2),
                "inliers": self.inliers, "samples": self.samples, "mountHash": self.mount_hash,
                "rmsByKind": self.rms_by_kind, "checks": self.checks}

    @staticmethod
    def from_dict(d: dict) -> "Projection":
        P = np.asarray(d.get("P", d.get("p")), dtype=float).reshape(3, 4)
        K = np.asarray(d.get("K", d.get("k", np.eye(3))), dtype=float).reshape(3, 3)
        rms = d.get("rmsPx", d.get("rms_px"))
        return Projection(P, K, int(d.get("depthSign", d.get("depth_sign", 1))),
                          float("nan") if rms is None else float(rms), int(d.get("inliers", 0)), int(d.get("samples", 0)),
                          str(d.get("mountHash", d.get("mount_hash", ""))), dict(d.get("rmsByKind", {})), dict(d.get("checks", {})))

    def project(self, world) -> tuple[np.ndarray, np.ndarray]:
        """(n, 3) -> pixels (n, 2) and depth (n,), positive in front of the camera."""
        w = np.atleast_2d(np.asarray(world, dtype=float))
        h = w @ self.P[:, :3].T + self.P[:, 3]
        z = h[:, 2] * self.depth_sign
        with np.errstate(divide="ignore", invalid="ignore"):
            px = h[:, :2] / h[:, 2:3]
        return px, z

    def centre(self) -> np.ndarray:
        return np.linalg.solve(self.P[:, :3], -self.P[:, 3])

    def rays(self, pixels) -> tuple[np.ndarray, np.ndarray]:
        """Pixels (n, 2) -> the camera centre (3,) and unit directions (n, 3) into the scene."""
        px = np.atleast_2d(np.asarray(pixels, dtype=float))
        hom = np.concatenate([px, np.ones((len(px), 1))], axis=1)
        d = np.linalg.solve(self.P[:, :3], hom.T).T * self.depth_sign
        return self.centre(), d / np.linalg.norm(d, axis=1, keepdims=True)


def project(proj: Projection, world) -> np.ndarray:
    return proj.project(world)[0]


def back_project(proj: Projection, pixel) -> tuple[np.ndarray, np.ndarray]:
    """One pixel -> (camera centre, unit direction)."""
    c, d = proj.rays(pixel)
    return c, d[0]


def camera_centre(proj: Projection) -> np.ndarray:
    return proj.centre()


def look_at(K: np.ndarray, position, target, up=(0.0, 0.0, 1.0)) -> Projection:
    """A camera at `position` looking at `target`, image upright (the first guess, tests, simulator)."""
    c = MIRROR @ np.asarray(position, dtype=float)
    z = MIRROR @ np.asarray(target, dtype=float) - c
    z /= np.linalg.norm(z)
    down = -(MIRROR @ np.asarray(up, dtype=float))
    y = down - (down @ z) * z
    y /= np.linalg.norm(y)
    x = np.cross(y, z)
    R = np.stack([x, y, z])
    P = K @ np.concatenate([R @ MIRROR, (-R @ c)[:, None]], axis=1)
    return Projection(P, K.copy(), 1)


def _cv2():
    import cv2
    return cv2


def _trimmed(W, X, K, rvec, tvec, tol: float):
    """Iterative PnP from a starting pose, refitting on the points within `tol` until they settle."""
    cv2 = _cv2()
    inl = np.ones(len(W), dtype=bool)
    for _ in range(8):
        _, rvec, tvec = cv2.solvePnP(W[inl], X[inl], K, None, rvec, tvec, useExtrinsicGuess=True,
                                     flags=cv2.SOLVEPNP_ITERATIVE)
        e = np.linalg.norm(cv2.projectPoints(W, rvec, tvec, K, None)[0].reshape(-1, 2) - X, axis=1)
        new = e < tol
        if new.sum() < 4 or (new == inl).all():
            break
        inl = new
    return rvec, tvec, np.nonzero(inl)[0]


def _centre_of(rvec, tvec) -> np.ndarray:
    R, _ = _cv2().Rodrigues(rvec)
    return MIRROR @ (-R.T @ tvec.ravel())


def fit_pose(corr: list[Correspondence], K: np.ndarray, *, mount_hash: str, size: tuple[int, int],
             near=None, target=None, tol_frac: float = 0.02, min_samples: int = 8, refine_focal: bool = False,
             tape_m: float | None = None, lidar_position=None) -> Projection:
    """PnP with known intrinsics on still correspondences: EPnP in RANSAC plus a second solution grown
    from `near` (the lidar) looking at `target` (the zone's middle); the plausible one (camera above the
    floor, on the screen's side of the person) with the most inliers wins. With `refine_focal` and >= 12
    inliers also the focal length (principal point fixed, no distortion). The tolerance is relative to
    the image (`tol_frac` of its width). Checks in `checks`: plausible, and the distance to the lidar
    against a tape measure when `tape_m` is given. Raises ValueError with the numbers when it fails."""
    cv2 = _cv2()
    if len(corr) < min_samples:
        raise ValueError(f"{len(corr)} correspondences, at least {min_samples} needed (hold a pointing hand still at "
                         f"a few places, at two distances, and the head)")
    W = np.array([MIRROR @ c.world for c in corr], dtype=np.float64)
    X = np.array([c.pixel for c in corr], dtype=np.float64)
    tol = tol_frac * size[0]
    person_y = float(np.median([c.world[1] for c in corr]))

    def plausible(rv, tv) -> bool:
        c = _centre_of(rv, tv)
        return 0.3 < c[2] < 6.0 and c[1] < person_y

    cands = []
    ok, rvec, tvec, inl = cv2.solvePnPRansac(W, X, K, None, iterationsCount=1000, reprojectionError=tol,
                                             flags=cv2.SOLVEPNP_EPNP)
    if ok and inl is not None and len(inl) >= 4:
        inl = inl.ravel()
        rvec, tvec = cv2.solvePnPRefineLM(W[inl], X[inl], K, None, rvec, tvec)
        cands.append((rvec, tvec, inl))
    if near is not None and target is not None:
        g = look_at(K, near, target)
        P0 = np.linalg.inv(K) @ g.P
        R0 = P0[:, :3] @ MIRROR
        cands.append(_trimmed(W, X, K, cv2.Rodrigues(R0)[0], P0[:, 3].reshape(3, 1), tol))
    good = [c for c in cands if len(c[2]) >= min_samples and plausible(c[0], c[1])]
    if not good:
        raise ValueError(f"no plausible camera pose: {[len(c[2]) for c in cands]} of {len(corr)} correspondences agree "
                         f"within {tol:.0f} px, and none puts the camera above the floor on the screen's side of the person")
    rvec, tvec, inl = max(good, key=lambda c: len(c[2]))
    if refine_focal and len(inl) >= 12:
        flags = (cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_PRINCIPAL_POINT | cv2.CALIB_FIX_ASPECT_RATIO
                 | cv2.CALIB_ZERO_TANGENT_DIST | cv2.CALIB_FIX_K1 | cv2.CALIB_FIX_K2 | cv2.CALIB_FIX_K3)
        _, K, _, rv, tv = cv2.calibrateCamera([W[inl].astype(np.float32)], [X[inl].astype(np.float32)], size,
                                              K.copy(), None, flags=flags)
        rvec, tvec = rv[0], tv[0]
    R, _ = cv2.Rodrigues(rvec)
    proj = Projection(K @ np.concatenate([R @ MIRROR, tvec.reshape(3, 1)], axis=1), np.asarray(K, dtype=float), 1)
    px, depth = proj.project(np.array([c.world for c in corr]))
    if np.median(depth) < 0:
        proj.depth_sign = -1
    e = np.linalg.norm(px - X, axis=1)
    proj.rms_px = float(np.sqrt(np.mean(e[inl] ** 2)))
    proj.inliers, proj.samples, proj.mount_hash = int(len(inl)), len(corr), mount_hash
    keep = set(int(i) for i in inl)
    for kind in sorted({c.kind for c in corr}):
        idx = [i for i, c in enumerate(corr) if c.kind == kind and i in keep]
        if idx:
            proj.rms_by_kind[kind] = round(float(np.sqrt(np.mean(e[idx] ** 2))), 1)
    centre = proj.centre()
    checks = {"plausible": True, "camera": [round(float(v), 3) for v in centre],
              "hfovDeg": round(math.degrees(2 * math.atan(size[0] / 2 / float(proj.K[0, 0]))), 1)}
    if lidar_position is not None:
        dist = float(np.linalg.norm(centre - np.asarray(lidar_position, dtype=float)))
        checks["toLidarM"] = round(dist, 3)
        if tape_m is not None:
            allowed = max(0.05, 0.05 * tape_m)
            checks["tapeM"] = tape_m
            checks["tapeOk"] = abs(dist - tape_m) <= allowed
            checks["tapeNote"] = (f"camera {dist:.2f} m van de lidar, meetlint {tape_m:.2f} m "
                                  f"({'binnen' if checks['tapeOk'] else 'buiten'} ±{allowed:.2f} m)")
    proj.checks = checks
    return proj


def fit_pose_search(corr: list[Correspondence], size: tuple[int, int], *, rotation: str = "none",
                    hfovs=None, **kw) -> Projection:
    """fit_pose over a range of horizontal fields of view, for when the lens is not what the config says
    (19-10: hfovDeg 70 on what was probably a 90-100 degree lens put the camera 1.7x too far, 8 of 16
    inliers, and refine_focal needs 12): the most inliers wins, then the lowest rms. kw go to fit_pose."""
    hfovs = list(hfovs) if hfovs is not None else [float(h) for h in range(40, 132, 2)]
    best = None
    for h in hfovs:
        try:
            p = fit_pose(corr, camera_matrix(size[0], size[1], h, rotation), size=size, **kw)
        except ValueError:
            continue
        key = (p.inliers, -p.rms_px)
        if best is None or key > best[0]:
            best = (key, h, p)
    if best is None:
        raise ValueError(f"no plausible camera pose at any field of view from {min(hfovs):.0f} to {max(hfovs):.0f} degrees")
    best[2].checks["hfovSearch"] = {"best": best[1], "tried": len(hfovs)}
    return best[2]


# ---- the camera's latency -------------------------------------------------------------------------
def measure_latency(cam: list[tuple[float, float]], lidar: list[tuple[float, np.ndarray]], proj: Projection, *,
                    span: tuple[float, float] = (-0.2, 0.4), step: float = 0.005, max_lag: float = 0.25,
                    max_gap: float = 0.15, min_each: int = 15) -> tuple[float, float, int] | None:
    """The camera's delay (capture -> read), from a slow sideways wave.

    `cam`: (t_read, x pixel of the fingertip); `lidar`: (time the lidar saw the hand, hand (3,) window
    frame), the hand measured on the newest frame alone. For every lag the lidar hand at t_read - lag is
    projected; the median sideways difference with the fingertip is taken separately on the way out and
    on the way back. Differences that depend on the place (the lidar sees the top of the hand, not the
    fingertip) are the same both ways; a wrong lag pushes them apart. The lag where they are equal is the
    latency. (lag s, slope px per ms, samples), or None without a clean crossing in 0..max_lag: a camera
    delivers no frame before it is taken, and a longer lag is something else going wrong."""
    if len(cam) < 2 * min_each or len(lidar) < 10:
        return None
    lt = np.array([t for t, _ in lidar])
    order = np.argsort(lt)
    lt = lt[order]
    lx = np.array([h for _, h in lidar])[order]
    tr = np.array([t for t, _ in cam])
    tx = np.array([x for _, x in cam])
    o = np.argsort(tr)
    tr, tx = tr[o], tx[o]
    speed = np.gradient(tx, tr)
    moving = np.abs(speed) > 0.25 * np.median(np.abs(speed))           # leave the turns out
    rows = []
    for lag in np.arange(span[0], span[1] + 1e-9, step):
        t = tr - lag
        k = np.searchsorted(lt, t)
        valid = (k > 0) & (k < len(lt))
        kk = np.clip(k, 1, len(lt) - 1)
        gap = lt[kk] - lt[kk - 1]
        valid &= gap <= max_gap
        f = np.where(gap > 0, (t - lt[kk - 1]) / np.where(gap > 0, gap, 1.0), 0.0)
        hand = lx[kk - 1] + f[:, None] * (lx[kk] - lx[kk - 1])
        px, depth = proj.project(hand)
        dx = px[:, 0] - tx
        ok = valid & (depth > 0) & np.isfinite(dx)
        out_, back = moving & (speed > 0) & ok, moving & (speed < 0) & ok
        if out_.sum() >= min_each and back.sum() >= min_each:
            rows.append((float(lag), float(np.median(dx[out_]) - np.median(dx[back])), int(out_.sum() + back.sum())))
    for (l0, d0, n0), (l1, d1, n1) in zip(rows, rows[1:]):
        if d0 == 0 or (d0 > 0) != (d1 > 0):
            lag = l0 if d0 == d1 else l0 + (l1 - l0) * d0 / (d0 - d1)
            if not 0.0 <= lag <= max_lag:
                return None
            return float(lag), abs(float(d1 - d0)) / (l1 - l0) / 1000.0, min(n0, n1)
    return None
