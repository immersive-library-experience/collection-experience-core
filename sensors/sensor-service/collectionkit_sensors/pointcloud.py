"""Mid-360 points -> people in front of the window: frame, background, blobs, bodies, tracks.

The window's frame (metres), used everywhere after the mount:
    X  along the facade, + to the right as a visitor on the street sees it, 0 = middle of the screens
    Y  distance from the glass out into the street (+)
    Z  height above the pavement
(left-handed on purpose: these are the numbers people measure on site.)

Per frame: sensor points -> window frame -> region of interest -> background removed (a slow voxel
model that never learns where a tracked person stands) -> blobs on a floor grid -> per blob a body
(axis, head, eye, arms) -> tracks in three positional slots, like the radar's /person/{i}.

Everything is plain numpy and deterministic, so the simulator (mid360_sim.py) and the tests drive
exactly the code that will run on the real unit. The thresholds are first guesses from the body
model; docs/beeldengeluid-mid360-bediening.md says which ones to set on day one.
"""
from __future__ import annotations

import logging
import math
from collections import deque
from dataclasses import dataclass, field

import numpy as np

from .filters import OneEuro2D

log = logging.getLogger("pointcloud")


# ---- the mount ----------------------------------------------------------------------------------
@dataclass
class Mount:
    """world = rows @ sensor + t; rows are the window axes (X, Y, Z) written in sensor coordinates."""
    rows: np.ndarray
    t: np.ndarray

    @staticmethod
    def axis_to_street(x: float = 0.0, y: float = 0.6, z: float = 3.4) -> "Mount":
        """The planned mount (sensoren-hoog §6): rotation axis level and square to the glass, pointing
        into the street; the connector side down so the sensor's +x points up. Then sensor z = Y,
        sensor x = Z and sensor -y = X."""
        return Mount(np.array([[0.0, -1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]]), np.array([x, y, z]))

    @staticmethod
    def axis_to_street_cable_up(x: float = 0.0, y: float = 0.6, z: float = 3.4) -> "Mount":
        """axis_to_street turned half a turn about the axis: the connector side up (the cable into the
        canopy, or up from a stand above the monitor), so the sensor's -x points up. Then sensor z = Y,
        sensor -x = Z and sensor y = X (left-handed, det -1)."""
        return Mount(np.array([[0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [-1.0, 0.0, 0.0]]), np.array([x, y, z]))

    @staticmethod
    def dome_down(x: float = 0.0, y: float = 0.0, z: float = 2.4) -> "Mount":
        """The desk mount (design camera + lidar §2.1): rotation axis vertical, dome down, the sensor's
        +x towards the person. Then sensor x = Y, sensor -z = Z and sensor -y = X (left-handed, det -1,
        like every mount here). Until the floor fit and the two touches have measured it."""
        return Mount(np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]]), np.array([x, y, z]))

    PRESETS = ("axisToStreet", "axisToStreetCableUp", "domeDown")

    @staticmethod
    def from_dict(d: dict) -> "Mount":
        if "rows" in d:
            m = Mount(np.asarray(d["rows"], dtype=float), np.asarray(d.get("t", [0.0, 0.6, 3.4]), dtype=float))
            m.check()
            return m
        preset = d.get("preset", "axisToStreet")
        if preset == "axisToStreet":
            return Mount.axis_to_street(*d.get("position", [0.0, 0.6, 3.4]))
        if preset == "axisToStreetCableUp":
            return Mount.axis_to_street_cable_up(*d.get("position", [0.0, 0.6, 3.4]))
        if preset == "domeDown":
            return Mount.dome_down(*d.get("position", [0.0, 0.0, 2.4]))
        raise ValueError(f"mount: unknown preset {preset!r} ({', '.join(Mount.PRESETS)}, or give rows and t)")

    def check(self) -> float:
        """rows must be a rotation, and the window frame is left-handed (det -1): a right-handed mount
        mirrors pans, swipes and which arm is which. Returns det(rows)."""
        r = self.rows
        if r.shape != (3, 3) or not np.allclose(r @ r.T, np.eye(3), atol=1e-3):
            raise ValueError(f"mount.rows is not a rotation (rows @ rows.T = {np.round(r @ r.T, 3).tolist()})")
        det = float(np.linalg.det(r))
        if det > 0:
            log.warning("mount.rows is right-handed (det %+.3f): pans and sides come out mirrored; "
                        "the window frame is left-handed (det -1)", det)
        return det

    def to_dict(self) -> dict:
        return {"rows": [[round(float(v), 6) for v in r] for r in self.rows], "t": [round(float(v), 4) for v in self.t]}

    def to_world(self, s: np.ndarray) -> np.ndarray:
        return s @ self.rows.T + self.t

    def to_sensor(self, w: np.ndarray) -> np.ndarray:
        return (w - self.t) @ self.rows          # rows are orthonormal: the inverse is the transpose

    def direction_to_world(self, d: np.ndarray) -> np.ndarray:
        return d @ self.rows.T


@dataclass
class Screen:
    """The block of screens on the glass (Y = 0): left/right edge as the visitor sees it, bottom, top.
    Default: four 43-inch screens around the middle stile, 202 x 118 cm, 0.86-2.04 m above the pavement."""
    x0: float = -1.012
    x1: float = 1.012
    z0: float = 0.86
    z1: float = 2.04

    @staticmethod
    def from_dict(d: dict) -> "Screen":
        return Screen(float(d.get("x0", -1.012)), float(d.get("x1", 1.012)), float(d.get("z0", 0.86)), float(d.get("z1", 2.04)))

    def uv(self, x: float, z: float) -> tuple[float, float]:
        return (x - self.x0) / (self.x1 - self.x0), (self.z1 - z) / (self.z1 - self.z0)

    def point(self, u: float, v: float) -> tuple[float, float]:
        """(X, Z) on the glass of a screen position."""
        return self.x0 + u * (self.x1 - self.x0), self.z1 - v * (self.z1 - self.z0)


@dataclass
class Roi:
    x: tuple[float, float] = (-3.5, 3.5)
    y: tuple[float, float] = (0.05, 5.0)
    z: tuple[float, float] = (0.08, 2.5)

    @staticmethod
    def from_dict(d: dict) -> "Roi":
        return Roi(tuple(d.get("x", (-3.5, 3.5))), tuple(d.get("y", (0.05, 5.0))), tuple(d.get("z", (0.08, 2.5))))

    def mask(self, w: np.ndarray) -> np.ndarray:
        return ((w[:, 0] >= self.x[0]) & (w[:, 0] < self.x[1]) & (w[:, 1] >= self.y[0]) & (w[:, 1] < self.y[1])
                & (w[:, 2] >= self.z[0]) & (w[:, 2] < self.z[1]))


# ---- background ---------------------------------------------------------------------------------
class Background:
    """Which voxels of the region are the street itself (poles, benches, plants, a parked bike).
    Each voxel keeps a slowly decaying occupancy; a point in a voxel that is usually occupied is
    background. Voxels near a tracked person are not updated, so someone standing still for minutes
    is not absorbed (near a track on a piece of the room they are: ROOM_SCORE). The first seconds
    learn fast: start the service on an empty pavement."""

    def __init__(self, roi: Roi, voxel: float = 0.10, tau: float = 30.0, warmup: float = 3.0,
                 threshold: float = 0.3, protect_radius: float = 0.7) -> None:
        self.roi, self.voxel, self.tau, self.warmup = roi, voxel, tau, warmup
        self.threshold, self.protect_radius = threshold, protect_radius
        self.lo = np.array([roi.x[0], roi.y[0], roi.z[0]])
        self.shape = tuple(int(math.ceil((hi - lo) / voxel)) for lo, hi in (roi.x, roi.y, roi.z))
        self.occ = np.zeros(self.shape, dtype=np.float32)
        self.started: float | None = None
        self.last: float | None = None
        self.hit: np.ndarray | None = None          # the voxels the last frame hit ...
        self.hit_before: np.ndarray | None = None   # ... and the one before it (steady())
        self._near: np.ndarray | None = None        # room or next to it, per voxel (attached()), made once per frame

    def _index(self, w: np.ndarray) -> np.ndarray:
        ijk = ((w - self.lo) / self.voxel).astype(np.int64)
        return np.clip(ijk, 0, np.array(self.shape) - 1)

    def update(self, w: np.ndarray, now: float, protect: list[tuple[float, float]] = (),
               release: np.ndarray | None = None) -> np.ndarray:
        """`w` = points inside the region; returns the foreground mask for them. `release`: points whose voxels learn
        even inside the protection (those of a track on a piece of the room, ROOM_SCORE)."""
        if self.started is None:
            self.started = now
        dt = 0.1 if self.last is None else min(max(now - self.last, 0.0), 1.0)
        self.last = now
        tau = 0.5 if now - self.started < self.warmup else self.tau
        alpha = min(1.0, dt / tau)
        ijk = self._index(w)
        hit = np.zeros(self.shape, dtype=bool)
        hit[ijk[:, 0], ijk[:, 1], ijk[:, 2]] = True
        self.hit_before, self.hit, self._near = self.hit, hit, None
        target = hit.astype(np.float32)
        if protect:
            xs = self.lo[0] + (np.arange(self.shape[0]) + 0.5) * self.voxel
            ys = self.lo[1] + (np.arange(self.shape[1]) + 0.5) * self.voxel
            near = np.zeros(self.shape[:2], dtype=bool)
            for px, py in protect:
                near |= (xs[:, None] - px) ** 2 + (ys[None, :] - py) ** 2 <= self.protect_radius ** 2
            keep = ~near[:, :, None]
            if release is not None and len(release):
                keep = np.broadcast_to(keep, self.shape).copy()
                r = self._index(release)
                keep[r[:, 0], r[:, 1], r[:, 2]] = True
            self.occ += alpha * (target - self.occ) * keep
        else:
            self.occ += alpha * (target - self.occ)
        return self.occ[ijk[:, 0], ijk[:, 1], ijk[:, 2]] < self.threshold

    def learning(self, now: float) -> bool:
        return self.started is None or now - self.started < self.warmup

    def state(self) -> dict:
        """What the room has learnt so far, so that a recording's replay can start from it (session.py)."""
        return {"occ": self.occ.copy(), "started": self.started, "last": self.last, "voxel": self.voxel,
                "lo": self.lo.copy(), "shape": self.shape}

    def restore(self, state: dict, now: float | None = None) -> bool:
        """Takes over a learnt room. False, and nothing changes, when it was learnt on another grid
        (another roi or voxel size). With `now`, a room kept from an earlier run (whose clock is gone): learnt
        as of now, without the fast first seconds that take in whoever is in view."""
        if (tuple(int(v) for v in state["shape"]) != tuple(self.shape) or not math.isclose(float(state["voxel"]), self.voxel)
                or not np.allclose(np.asarray(state["lo"], dtype=float), self.lo)):
            return False
        self.occ = np.asarray(state["occ"], dtype=np.float32).copy()
        self._near, self.hit, self.hit_before = None, None, None
        if now is None:
            self.started, self.last = state["started"], state["last"]
        else:
            self.started, self.last = now - self.warmup, now
        return True

    def occupied(self, lo, hi) -> int:
        """How many voxels inside the box lo..hi (world, m) are room."""
        c = [self.lo[k] + (np.arange(self.shape[k]) + 0.5) * self.voxel for k in range(3)]
        sel = [(c[k] >= lo[k]) & (c[k] <= hi[k]) for k in range(3)]
        return int((self.occ[np.ix_(*sel)] >= self.threshold).sum())

    def attached(self, p: np.ndarray) -> float:
        """The share of the points `p` that lie next to learnt room: their own voxel or one of the 26 around it is room
        (ROOM_ATTACHED)."""
        if len(p) == 0:
            return 0.0
        if self._near is None:
            near = self.occ >= self.threshold
            for ax in range(3):                     # a 3x3x3 dilation, one axis at a time
                q = np.moveaxis(np.pad(near, [(1, 1) if a == ax else (0, 0) for a in range(3)]), ax, 0)
                near = np.moveaxis(q[:-2] | q[1:-1] | q[2:], 0, ax)
            self._near = near
        ijk = self._index(p)
        return float(self._near[ijk[:, 0], ijk[:, 1], ijk[:, 2]].mean())

    def steady(self, p: np.ndarray) -> float:
        """The share of the points `p` (of the last frame) whose voxel the frame before hit too; 1.0 without one."""
        if self.hit_before is None or len(p) == 0:
            return 1.0
        ijk = self._index(p)
        return float(self.hit_before[ijk[:, 0], ijk[:, 1], ijk[:, 2]].mean())


# A piece of the room the model does not know yet is no person (25-10). Desk: the 'phantoms' right of the screen (110325
# at x 1.28, 185530 at x 1.34, both for the whole recording: a wicker armchair) and, in 185530, the desk chair pushed back
# (engaged as the 'user' for 61 s, 30 of them while the camera saw nobody) were dense voxels, hit in 93-96 % of the
# frames, whose occupancy had stood at ~0.003 since a track was born there: that track's own protectRadius kept the room
# from ever learning them. Their blobs lie all next to learnt room; a person in a room learnt empty stands free of it,
# his head at least. Ten desk recordings: phantom frames 1936 / 922 -> 0 / 0, other tracks' frames 3303 -> 398, the
# user unchanged; 69 recordings, each from its own room: no user frame lost but the 185530 chair's.
ROOM_ATTACHED = 0.95      # share of a blob's points next to learnt room (Background.attached) from which it may be a piece
                          # of the room: the phantoms 1.00 (1 % quantile), a seated user in a room learnt empty 0.13-0.72
ROOM_STEADY = 0.75        # an attached blob with this share of its points in voxels the previous frame hit too
                          # (Background.steady; the phantoms 0.93-0.96, 0.80-0.83 in their worst 1 % of frames) starts no
                          # track; one that is new or moves (the arm of someone the warm-up took in: 0.0-0.6) still does
ROOM_SCORE = 30           # frames: a track whose room score reaches this no longer protects the room, so the room learns
                          # that piece at its own pace (desk ~5 s, street ~15 s) and the track ends (a chair pushed back,
                          # a board leaned against a pillar: things that moved in, so not still when they appeared)
ROOM_SCORE_STEADY = 0.58  # the score: +1 for a frame attached and at least this steady. Street simulator: people the room
                          # had partly taken in, tracked again in a dense cloud, sit at 0.42-0.72 (0.5 released 13 of 108,
                          # 0.65 none); desk 182711 (old mount): three phantoms outside the zone held every slot for 2 min,
                          # released only up to ~0.6 (user frames 6749 -> 7845)
ROOM_DECAY = 3            # ... and -this for any other frame, never below 0 (no upper bound: phantoms near ROOM_ATTACHED,
                          # 182711, need the margin: capped at 33 they gave 7125 user frames, at 60 7089). Releasing on every
                          # attached frame instead absorbed people the room had partly taken in (street simulator: 17-39 %
                          # tracked against 100 %)
ROOM_FREE = 0.5           # a body with less of it against the room starts its track's score again: a person whose blob a
                          # track with a high score took over is protected at once, not after (score - ROOM_SCORE) / 3 frames


# ---- blobs on the floor grid ---------------------------------------------------------------------
def blobs(w: np.ndarray, cell: float = 0.08, z_min: float = 0.25, min_points: int = 20,
          min_height: float = 0.9, split_width: float = 0.95) -> list[np.ndarray]:
    """Groups of foreground points that can be a person: connected cells on a floor grid (8-way),
    tall enough and with enough points; a blob wider than `split_width` is tried as two people.
    A child right under the lidar is 20-40 points per frame (an adult 80-150), hence the low
    `min_points`; the height keeps dogs, bags and benches out."""
    sel = np.nonzero(w[:, 2] >= z_min)[0]
    if len(sel) < min_points:
        return []
    p = w[sel]
    ij = np.floor(p[:, :2] / cell).astype(np.int64)
    keys, inverse = np.unique(ij, axis=0, return_inverse=True)
    inverse = inverse.reshape(-1)
    index = {(int(a), int(b)): n for n, (a, b) in enumerate(keys)}
    label = np.full(len(keys), -1, dtype=np.int64)
    current = 0
    for start in range(len(keys)):
        if label[start] >= 0:
            continue
        label[start] = current
        stack = [start]
        while stack:
            n = stack.pop()
            a, b = keys[n]
            for da in (-1, 0, 1):
                for db in (-1, 0, 1):
                    m = index.get((int(a + da), int(b + db)))
                    if m is not None and label[m] < 0:
                        label[m] = current
                        stack.append(m)
        current += 1
    point_label = label[inverse]
    out = []
    for lab in range(current):
        idx = sel[point_label == lab]
        if len(idx) < min_points or w[idx, 2].max() < min_height:
            continue
        out.extend(_split_if_wide(w, idx, split_width, min_points, min_height))
    return _drop_low_behind(w, out)


LOW_TOP = 1.30       # m: a group lower than this ...
LOW_BEHIND = 0.15    # ... further than this behind a person (a head, or taller than LOW_TOP) ...
LOW_SIDE = 0.60      # ... and within this sideways of him is dropped


def _drop_low_behind(w: np.ndarray, groups: list[np.ndarray]) -> list[np.ndarray]:
    """One person operates the screen (Titus 21-10: "de lidar mag alles achter de voorste persoon negeren").
    At the desk the chair's back behind him came and went as a 'person' of 1.04-1.28 m, took over his track id
    when he leant forward and put a lidar hand in mid-air behind him; its top (20-34 points, 0.17-0.26 m) looks
    like a head, so it goes whatever its shape. The one in front counts as a person by his head or by his height:
    with an arm raised towards the top of the screens his top is the arm. A small visitor in front stays."""
    if len(groups) < 2:
        return groups
    info = [(float(np.median(w[g, 0])), float(np.median(w[g, 1])), float(w[g, 2].max())) for g in groups]
    person = [top >= LOW_TOP or _has_head(w[g]) for g, (_, _, top) in zip(groups, info)]
    return [g for i, (g, (x, y, top)) in enumerate(zip(groups, info))
            if not (top < LOW_TOP and any(j != i and person[j] and yj < y - LOW_BEHIND and abs(xj - x) < LOW_SIDE
                                          for j, (xj, yj, _) in enumerate(info)))]


def _split_if_wide(w: np.ndarray, idx: np.ndarray, width: float, min_points: int, min_height: float) -> list[np.ndarray]:
    """Two people shoulder to shoulder make one blob: split along its long axis with 2-means on the
    upper body, when both halves stand up like a person."""
    xy = w[idx, :2]
    c = xy - xy.mean(axis=0)
    if len(idx) < 2 * min_points:
        return [idx]
    _, _, vt = np.linalg.svd(c, full_matrices=False)
    if abs(vt[0][1]) > abs(vt[0][0]):
        return [idx]       # long front to back is one person leaning in with an arm out (20-10 seated; 21-10, 132511:
                           # two halves with a 'head' each, the tracker gave his id to the back one); someone right
                           # behind him is ignored anyway (Titus 21-10)
    along = c @ vt[0]
    if along.max() - along.min() <= width:
        return [idx]
    upper = w[idx, 2] >= 0.6 * w[idx, 2].max()
    centres = np.array([np.percentile(along[upper], 20), np.percentile(along[upper], 80)])
    for _ in range(8):
        side = np.abs(along[:, None] - centres[None, :]).argmin(axis=1)
        centres = np.array([along[side == k].mean() if np.any(side == k) else centres[k] for k in (0, 1)])
    parts = [idx[side == k] for k in (0, 1)]
    if (all(len(q) >= min_points // 2 and w[q, 2].max() >= min_height and _has_head(w[q]) for q in parts)
            and abs(centres[1] - centres[0]) >= 0.35):
        return parts
    return [idx]


HEAD_TOP = 0.10         # the top this deep of a person is round (a head); of an arm held out, long and narrow:
ARM_LONG = 0.22         # longer than this ...
ARM_NARROW = 2.5        # ... and this many times as long as it is wide (20-10 desk, 10-90 %: a head's top
                        # 0.09-0.20 x 0.03-0.15 m, a forearm's 0.24-0.52 x 0.06-0.11)


def _has_head(p: np.ndarray) -> bool:
    """Whether a half of a split blob stands up like a person: its top is not an arm held out.
    20-10 (desk): someone seated with an arm out towards the screens made one blob 0.8 m long; the half
    with the forearm and the lap (1.12 m) passed as a second person, a track of its own, and the user
    kept a stub of 3-7 points ('arm te kort'): 55 % of the frames at the dots without an arm."""
    top = p[p[:, 2] >= p[:, 2].max() - HEAD_TOP, :2]
    if len(top) < 3:
        return True
    c = top - top.mean(axis=0)
    _, _, vt = np.linalg.svd(c, full_matrices=False)
    ext = np.ptp(c @ vt.T, axis=0)
    return not (ext[0] > ARM_LONG and ext[0] >= ARM_NARROW * max(float(ext[1]), 0.02))


# ---- bodies -------------------------------------------------------------------------------------
@dataclass
class Arm:
    side: int                 # +1 the visitor's right arm, -1 the left (a best guess; gestures follow the hand)
    shoulder: np.ndarray      # (3,)
    hand: np.ndarray          # (3,)
    reach: float              # shoulder -> hand, m
    forward: float            # how far the hand is in front of the shoulder, towards the glass, m
    points: int
    t: float | None = None    # when the lidar saw the hand (median time of its points), perf_counter s
    end: np.ndarray | None = None   # the arm's end as measured, before body.handExtend (the montage's fist)
    margin: float = 0.0       # how clearly the arm line chose the side: (points on the chosen shoulder's line - on the
                              # other's) / on the chosen, 0 when undecided; two hands split from the front: 0.99 when
                              # their pairing with the shoulders was clear, else 0 (_two_hands)


@dataclass
class Body:
    x: float                  # standing axis on the floor
    y: float
    height: float             # top of the head
    eye: np.ndarray           # (3,): what the visitor looks along when pointing
    arms: list[Arm]
    points: int
    t: float | None = None    # median time of the points it was measured on (merged frames: older)
    pts: np.ndarray | None = field(default=None, repr=False)     # those points, window frame (for the camera fusion)
    pts_t: np.ndarray | None = field(default=None, repr=False)   # and their times
    shoulders: dict | None = field(default=None, repr=False)     # side -> (3,), for the tracks' side memory
    attached: float = 0.0     # share of its blob's points (this frame's) next to learnt room (ROOM_ATTACHED) ...
    steady: float = 0.0       # ... and in voxels the previous frame hit too (ROOM_STEADY)


# Above these sizes measure() takes the fast paths (17-10: someone right under the desk lidar gave
# ~2,900 points and up to 230 ms per frame; now ~45 ms). Below them the result is exactly the old one;
# set both very high to get the old result everywhere (e.g. to compare with traces made before cb8ec31).
DENSE_MAX = 400             # _components: the n x n matrix up to here, cells above (same groups, points ascending)
ARM_CANDIDATES = 768        # _arm_line: every point a candidate direction up to here, an even subset above


def _components(p: np.ndarray, link: float) -> list[np.ndarray]:
    """Groups of points closer than `link` to each other (single linkage; arms are a few dozen points).
    Up to DENSE_MAX points in depth-first order; above, the same groups through _components_cells."""
    n = len(p)
    if n == 0:
        return []
    if n > DENSE_MAX:
        return _components_cells(p, link)
    d2 = ((p[:, None, :] - p[None, :, :]) ** 2).sum(axis=2) <= link * link
    seen = np.zeros(n, dtype=bool)
    out = []
    for i in range(n):
        if seen[i]:
            continue
        seen[i] = True
        stack, members = [i], [i]
        while stack:
            j = stack.pop()
            for k in np.nonzero(d2[j] & ~seen)[0]:
                seen[k] = True
                stack.append(int(k))
                members.append(int(k))
        out.append(np.array(members))
    return out


def _components_cells(p: np.ndarray, link: float) -> list[np.ndarray]:
    """The same groups as the n x n matrix, through cells of link/sqrt(3): all points of one cell lie
    closer than `link` to each other, so it is enough to join cells (neighbours up to two cells away,
    and only while they are not joined yet). Groups in the order of their lowest index, the points of a
    group ascending (the matrix gives depth-first order; ties in _arm_line can then fall otherwise)."""
    s = link / math.sqrt(3.0) * (1.0 - 1e-9)
    cell = np.floor(p / s).astype(np.int64)
    uniq, inv = np.unique(cell, axis=0, return_inverse=True)
    inv = inv.reshape(-1)
    order = np.argsort(inv, kind="stable")
    starts = np.searchsorted(inv[order], np.arange(len(uniq) + 1))
    members = [order[starts[k]:starts[k + 1]] for k in range(len(uniq))]
    index = {tuple(c): k for k, c in enumerate(uniq.tolist())}
    parent = list(range(len(uniq)))

    def find(a: int) -> int:
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a
    lim = link * link
    for k, c in enumerate(uniq.tolist()):
        pk = p[members[k]]
        for a, b, d in _HALF_OFFSETS:
            j = index.get((c[0] + a, c[1] + b, c[2] + d))
            if j is None:
                continue
            rk, rj = find(k), find(j)
            if rk != rj and (((pk[:, None, :] - p[members[j]][None, :, :]) ** 2).sum(axis=2) <= lim).any():
                parent[rj] = rk
    roots = np.array([find(k) for k in range(len(uniq))])[inv]
    first: dict[int, int] = {}
    for i, r in enumerate(roots.tolist()):
        first.setdefault(r, i)
    return [np.nonzero(roots == r)[0] for r, _ in sorted(first.items(), key=lambda kv: kv[1])]


_HALF_OFFSETS = [(a, b, c) for a in range(-2, 3) for b in range(-2, 3) for c in range(-2, 3) if (a, b, c) > (0, 0, 0)]


def _first_rows(rows: np.ndarray, wanted: np.ndarray) -> list[int]:
    """For every row of `wanted` (rows taken from `rows`) the index of the first equal row in `rows`:
    what an argmin over the distance gives, without len(wanted) x len(rows) work (+ 0.0: -0.0 == 0.0)."""
    keys = [r.tobytes() for r in (rows + 0.0)]
    first: dict[bytes, int] = {}
    for i in range(len(keys) - 1, -1, -1):
        first[keys[i]] = i
    out = []
    for w in (wanted + 0.0):
        i = first.get(w.tobytes())
        out.append(i if i is not None else int(np.argmin(np.abs(rows - w).sum(axis=1))))
    return out


def _arm_line(q: np.ndarray, shoulder: np.ndarray, width: float = 0.07) -> tuple[np.ndarray, np.ndarray]:
    """The straight arm out of `shoulder` that passes most of the points `q`: (inlier mask, distance
    of every point to that line). Candidate directions are the points themselves, at most
    ARM_CANDIDATES of them spread evenly over the points."""
    v = q - shoulder
    n = np.linalg.norm(v, axis=1)
    ok = n >= 0.12
    if not ok.any():
        return np.zeros(len(q), dtype=bool), np.full(len(q), np.inf)
    d = v[ok] / n[ok, None]
    if len(d) > ARM_CANDIDATES:
        d = d[np.linspace(0, len(d) - 1, ARM_CANDIDATES).round().astype(int)]
    t = v @ d.T
    perp = np.sqrt(np.maximum(n[:, None] ** 2 - t ** 2, 0.0))
    inl = (perp <= width) & (t >= 0.05) & (t <= 0.9)
    best = int(inl.sum(axis=0).argmax())
    return inl[:, best], perp[:, best]


def _arm_side(q: np.ndarray, shoulders: dict[int, np.ndarray]) -> tuple[int | None, float]:
    """Which shoulder's straight arm line explains more of the points, and how clearly (see Arm.margin); None when
    both explain as many. It no longer splits a component in two along the two lines (22-10: that cut single bent
    arms in two, the largest remaining error; two hands are split from the front instead, _two_hands)."""
    cnt = {s: int(_arm_line(q, sh)[0].sum()) for s, sh in shoulders.items()}
    if cnt[1] == cnt[-1]:
        return None, 0.0
    hi, lo = max(cnt.values()), min(cnt.values())
    return (1 if cnt[1] > cnt[-1] else -1), (hi - lo) / hi


def _side(hand: np.ndarray, root: np.ndarray, hx: float, hy: float) -> int:
    """Which arm: follow the arm from the hand back past its root to the line of the shoulders. An arm
    pointing across the body still arrives at its own shoulder; an arm held out sideways is on its
    own side."""
    dy = root[1] - hand[1]
    if dy >= 0.05:
        xs = hand[0] + (root[0] - hand[0]) * (hy - hand[1]) / dy
        return 1 if xs >= hx else -1
    return 1 if hand[0] >= hx else -1


@dataclass
class BodyModel:
    """The body measure's assumptions, in metres; the ones to check on day one are the eye and the
    hand (docs/beeldengeluid-mid360-bediening.md, 'de cursor ijken')."""
    arm_radius: float = 0.26      # an arm sticks out sideways beyond this from the head's axis ...
    forward_min: float = 0.18     # ... or forwards beyond this, at chest height or higher
    min_arm_points: int = 3
    hand_drop: float = 0.0        # the lidar sees the top of the hand: lower it by this much
    hand_extend: float = 0.0      # ... and the arm ends short of the fingertip: carry it this far on along
                                  # shoulder -> hand (20-10, S3: the arm end lay 16-17 cm short along the arm
                                  # when touching; for pointing the lab found 0.08 best)
    eye_below_top: float = 0.10   # the eyes, below the top of the head ...
    eye_forward: float = 0.04     # ... and in front of the head's axis (which the lidar, seeing the
                                  # top and front of the head, already puts a few cm forward)
    # the three above are fitted on the simulator (6 people of 1.30-1.88 m, 7 directions each: cursor
    # error 0.15 -> 0.10 of the screens, every person's own bias within 0.06); the real unit gets its
    # own fit on day one
    max_arms: int = 4
    tip: str = "head"             # the hand: "head" = the quarter of the arm's points furthest from the head;
                                  # "axis" = the tenth furthest out along the arm's own axis (a flat hand or an
                                  # arm seen lengthwise under the lidar makes a broad lump at its end, 21-10);
                                  # "far" = from the "head" end, the FAR_POINTS of the person's points within
                                  # FAR_RADIUS of it that reach furthest along shoulder -> end (the lab's
                                  # 'verste punt', 21-10: touching 3.3-3.6 cm against axis 4.6-4.7)
    eye_ahead: float = 0.05       # an 'arm' whose hand lies less than this in front of the eye (towards the glass)
                                  # is none: a knee, a thigh or the armrest of someone seated, an arm hanging down
                                  # (21-10, desk: 55 % of the user's arms, not one of them pointing; replaces the
                                  # 0.20 m behind the shoulders that only caught the chair's back)
    # seated (design camera + lidar §3.5): someone in a chair measures ~1.25 m, and the standing scale
    # (height / 1.75, at least 0.7) makes the flanks of the torso into arms. scale_override fixes the
    # scale (1.0 at the desk); desk_z leaves hands out that rest on the desk (lower than desk_z + 0.05)
    scale_override: float | None = None
    desk_z: float | None = None

    @staticmethod
    def from_dict(d: dict) -> "BodyModel":
        b = BodyModel()
        names = {"armRadius": "arm_radius", "forwardMin": "forward_min", "minArmPoints": "min_arm_points",
                 "handDrop": "hand_drop", "eyeBelowTop": "eye_below_top", "eyeForward": "eye_forward",
                 "maxArms": "max_arms", "handExtend": "hand_extend", "eyeAhead": "eye_ahead", "tip": "tip"}
        for key, attr in names.items():
            if key in d:
                setattr(b, attr, type(getattr(b, attr))(d[key]))
        for key, attr in (("scaleOverride", "scale_override"), ("deskZ", "desk_z")):
            if d.get(key) is not None:
                setattr(b, attr, float(d[key]))
        return b


def _head_axis(w: np.ndarray, z: np.ndarray) -> tuple[float, float, float]:
    """Where the head is on the floor, and the top of the head. The highest points are the head
    (a hand raised to eye level is lower); the head is the points around them, not every point in
    the top band, or a pointing hand pulls the axis towards the glass."""
    top_all = float(np.percentile(z, 98))
    crown = w[z >= top_all - 0.05]
    if len(crown) == 0:
        crown = w[np.argsort(z)[-3:]]
    sx, sy = float(np.median(crown[:, 0])), float(np.median(crown[:, 1]))
    head = w[(z >= top_all - 0.20) & (np.hypot(w[:, 0] - sx, w[:, 1] - sy) <= 0.14)]
    if len(head) >= 3:
        return float(np.median(head[:, 0])), float(np.median(head[:, 1])), top_all
    band = (z >= 0.45 * top_all) & (z <= 0.75 * top_all)
    ref = w[band] if band.sum() >= 10 else w
    return float(np.median(ref[:, 0])), float(np.median(ref[:, 1])), top_all


def measure(w: np.ndarray, model: BodyModel | None = None, times: np.ndarray | None = None) -> Body | None:
    """Axis, head and arms of one person's points. Seen from 3.4 m up and in front, the lidar sees the
    front of the torso, so its centre is biased towards the glass; the head is a small round top and
    sits on the axis much better. An arm is a group of points above the hips that sticks out sideways
    beyond the shoulders or forwards beyond the chest; its end furthest from the head is the hand.
    Only arms whose hand is in front of the eye (body.eyeAhead) are returned, the one reaching furthest
    towards the glass first; the gestures decide which one points. With `times` (per point) the body and
    every hand carry the time they were seen."""
    m = model or BodyModel()
    if len(w) < 10:
        return None
    z = w[:, 2]
    hx, hy, top_all = _head_axis(w, z)
    r = np.hypot(w[:, 0] - hx, w[:, 1] - hy)
    core = r <= 0.25
    height = float(np.percentile(z[core], 98)) if core.sum() >= 5 else top_all
    eye = np.array([hx, hy - m.eye_forward, height - m.eye_below_top])
    head_c = np.array([hx, hy, height - 0.10])
    scale = m.scale_override if m.scale_override is not None else max(0.7, min(1.15, height / 1.75))
    shoulder_z = 0.82 * height
    upper = (z >= 0.5 * height) & (z <= height + 0.35) & (np.linalg.norm(w - head_c, axis=1) >= 0.16 * scale)
    out = r >= m.arm_radius * scale
    ahead = (hy - w[:, 1] >= m.forward_min * scale) & (z >= 0.70 * height)
    sel = upper & (out | ahead)
    pts = w[sel]
    pts_t = times[sel] if times is not None else None
    arms: list[Arm] = []
    shoulders = {s: np.array([hx + s * 0.19 * scale, hy, shoulder_z]) for s in (1, -1)}
    drop = np.array([0.0, 0.0, m.hand_drop])

    def make(side, q, margin, tip, comp) -> Arm | None:
        """One arm from its points q and the mask of its tip points; None when its hand rests on the desk or does
        not lie in front of the eye."""
        hand = q[tip].mean(axis=0) - drop
        hand_t = None
        if pts_t is not None:
            # the arm's points are a subset of the component's: find their times by position
            hand_t = float(np.median(pts_t[comp][_first_rows(pts[comp], q[tip])]))
        if side is None:
            rq = np.hypot(q[:, 0] - hx, q[:, 1] - hy)
            side = _side(hand, q[rq <= np.percentile(rq, 25)].mean(axis=0), hx, hy)
        shoulder = shoulders[side]
        if m.tip == "far":
            base = hand + drop
            u = base - shoulder
            n = float(np.linalg.norm(u))
            near = np.nonzero(np.linalg.norm(w - base, axis=1) <= FAR_RADIUS)[0]
            if n > 0.05 and len(near) >= FAR_POINTS:
                k = near[np.argsort((w[near] - shoulder) @ (u / n))[-FAR_POINTS:]]
                hand = w[k].mean(axis=0) - drop
                if times is not None:
                    hand_t = float(np.median(times[k]))
        if m.desk_z is not None and hand[2] < m.desk_z + 0.05:
            return None                                    # a hand resting on the desk does not point
        end = hand
        hand = _carry_on(end, shoulder, m)
        if eye[1] - hand[1] < m.eye_ahead:
            return None
        return Arm(side, shoulder, hand, float(np.linalg.norm(hand - shoulder)), float(shoulder[1] - hand[1]), len(q), hand_t,
                   end, margin)

    for comp in _components(pts, 0.18):
        if len(comp) < m.min_arm_points:
            continue
        q = pts[comp]
        two = _two_hands(q, shoulders)
        made = [make(side, h, margin, tip, comp) for side, h, margin, tip in two] if two else []
        if len(made) == 2 and all(made):
            arms.extend(made)
            continue
        side, margin = _arm_side(q, shoulders)
        arm = make(side, q, margin, _tip(q, head_c, m), comp)
        if arm is not None:
            arms.append(arm)
    arms.sort(key=lambda a: -a.forward)
    return Body(hx, hy, height, eye, arms[:m.max_arms], len(w),
                float(np.median(times)) if times is not None and len(times) else None, w, times, shoulders)


def _tip(q: np.ndarray, head_c: np.ndarray, m: BodyModel) -> np.ndarray:
    """The arm's tip points (see BodyModel.tip): the quarter furthest from the head, or the tenth furthest out along the
    arm's own axis."""
    dh = np.linalg.norm(q - head_c, axis=1)
    tip = dh >= np.percentile(dh, 75)
    if m.tip == "axis" and len(q) >= 6:
        c = q - q.mean(axis=0)
        ax = np.linalg.svd(c, full_matrices=False)[2][0]
        if float((q.mean(axis=0) - head_c) @ ax) < 0:
            ax = -ax                                    # pointing away from the head
        along = (q - head_c) @ ax
        tip = along >= np.percentile(along, 90)
    return tip


SPLIT_REACH = 0.15        # m: two hands in one arm: the points within this of the arm's most forward one ...
SPLIT_LINK = 0.05         # ... fall apart into pieces at this link, each of at least SPLIT_POINTS points;
SPLIT_POINTS = 4
SPLIT_LAG = 0.14          # m: the second piece reaches to within this of the first ...
SPLIT_APART = 0.12        # m: ... and the two tips lie at least this far apart sideways (X)
SPLIT_LINE = 0.04         # m: of the pairings shoulders -> tips (straight or crossed) the one with more arm points this close
SPLIT_CONTRAST = 0.2      # to its two lines (top view) wins; by this share or more its side is sure (margin 0.99), else 0


def _seg_dist(p: np.ndarray, a: np.ndarray, b: np.ndarray) -> np.ndarray:
    ab = b - a
    t = np.clip(((p - a) @ ab) / max(float(ab @ ab), 1e-9), 0.0, 1.0)
    return np.linalg.norm(p - (a + t[:, None] * ab), axis=1)


def _two_hands(q: np.ndarray, shoulders: dict) -> list | None:
    """Two hands close together make one arm (22-10: 314 such arms in eight desk recordings, one hand lost or the side
    unsure). Found from the front, the way one points (Titus 22-10: track the hand; the shoulders only say which is
    which): the points within SPLIT_REACH of the most forward one (towards the glass), in linked pieces; the two reaching
    furthest are two hands when both reach far and their tips lie apart sideways. Which shoulder each belongs to: the
    pairing that explains more of the arm's points, so crossed hands stay crossed. Returns [(side, points, margin, tip
    mask)] for the two, or None. Review 22-10, against the camera: 157 of 158 splits on two camera hands, sides 98.7 %
    right, no false split in 2606 single arms; side right 93.0 -> 95.0 % (014926: 85.6 -> 91.2 %)."""
    if len(q) < 2 * SPLIT_POINTS:
        return None
    f = -q[:, 1]
    front = np.nonzero(f >= f.max() - SPLIT_REACH)[0]
    pieces = [front[c] for c in _components(q[front], SPLIT_LINK) if len(c) >= SPLIT_POINTS]
    if len(pieces) < 2:
        return None
    pieces.sort(key=lambda c: -f[c].max())
    a, b = pieces[0], pieces[1]
    if f[b].max() < f[a].max() - SPLIT_LAG:
        return None
    tips = []
    for c in (a, b):
        k = min(len(c), max(3, int(np.ceil(0.1 * len(c)))))
        mask = np.zeros(len(c), dtype=bool)
        mask[np.argsort(f[c])[-k:]] = True
        tips.append((c, mask, q[c][mask].mean(axis=0)))
    if abs(tips[0][2][0] - tips[1][2][0]) < SPLIT_APART:
        return None
    left, right = sorted(tips, key=lambda t: t[2][0])
    p, sl, sr = q[:, :2], shoulders[-1][:2], shoulders[1][:2]
    straight = int((np.minimum(_seg_dist(p, sl, left[2][:2]), _seg_dist(p, sr, right[2][:2])) <= SPLIT_LINE).sum())
    crossed = int((np.minimum(_seg_dist(p, sr, left[2][:2]), _seg_dist(p, sl, right[2][:2])) <= SPLIT_LINE).sum())
    cross = crossed > straight
    margin = 0.99 if abs(crossed - straight) / max(crossed, straight, 1) >= SPLIT_CONTRAST else 0.0
    return [(1 if cross else -1, q[left[0]], margin, left[1]), (-1 if cross else 1, q[right[0]], margin, right[1])]


def _carry_on(end: np.ndarray, shoulder: np.ndarray, m: BodyModel) -> np.ndarray:
    """The hand: the arm's end carried on along shoulder -> end by body.handExtend, but not through the glass
    (Y = 0): a hand at the glass carried on went through it, and its plus landed below the screens."""
    if not m.hand_extend:
        return end
    along = end - shoulder
    n = float(np.linalg.norm(along))
    hand = end + m.hand_extend * along / n if n > 0.05 else end
    if hand[1] < 0.0 <= end[1]:
        hand = end + (hand - end) * (end[1] / (end[1] - hand[1]))
    return hand


def pointing_uv(eye: np.ndarray, hand: np.ndarray, screen: Screen, min_ahead: float = 0.10) -> tuple[float, float] | None:
    """Where the line from the eye through the hand meets the glass, as a screen position (u, v).
    None when the hand is not in front of the eye towards the glass."""
    dy = hand[1] - eye[1]
    if dy > -min_ahead or eye[1] <= 0.0:
        return None
    s = -eye[1] / dy
    x = eye[0] + s * (hand[0] - eye[0])
    zz = eye[2] + s * (hand[2] - eye[2])
    return screen.uv(x, zz)


# ---- tracks -------------------------------------------------------------------------------------
@dataclass
class Track:
    id: int
    slot: int
    x: float
    y: float
    created: float
    last_seen: float
    vx: float = 0.0
    vy: float = 0.0
    hits: int = 1
    body: Body | None = None
    filt: OneEuro2D = field(default_factory=lambda: OneEuro2D(1.5, 0.3))
    arm_sides: list = field(default_factory=list)   # the arms it follows (_Follow, _hold_sides)
    room_score: int = 0       # how long its body has been attached and steady (ROOM_SCORE): from there on it does not
                              # protect the room
    released: bool = False    # its score reached ROOM_SCORE once (Tracker.released)

    @property
    def speed(self) -> float:
        return math.hypot(self.vx, self.vy)


class Tracker:
    """People keep a positional slot (0..2) for as long as they are seen, like the radar's slots."""

    def __init__(self, slots: int = 3, gate: float = 0.7, confirm: int = 3, lost_after: float = 0.6,
                 smooth_cutoff: float = 1.5, smooth_beta: float = 0.3) -> None:
        self.slots: list[Track | None] = [None] * slots
        self.gate, self.confirm, self.lost_after = gate, confirm, lost_after
        self.smooth_cutoff, self.smooth_beta = smooth_cutoff, smooth_beta
        self._next = 0
        # the room rules (ROOM_STEADY, ROOM_SCORE) assume a room learnt empty. The service turns them off while the room
        # as it was learnt holds someone (Mid360Service._gate_count): a still user in his own warm-up ghost is attached
        # 0.95-1.00 and steady ~0.9 like a phantom, and with the rules on the room took him in (own rooms: 142801, 150901,
        # 152151 user frames 463 / 438 / 1638 -> 224 / 262 / 1471); off, they are as before
        self.room_gate = True
        self.refused = 0          # bodies the room rules gave no track (ROOM_STEADY), one per frame, since this tracker or
        self.released = 0         # reset_counts(); and tracks whose room score reached ROOM_SCORE (/state room)

    def reset_counts(self) -> None:
        self.refused = self.released = 0

    def update(self, bodies: list[Body], now: float) -> list[Track | None]:
        live = [t for t in self.slots if t is not None]
        pairs = []
        for t in live:
            dt = now - t.last_seen
            px, py = t.x + t.vx * dt, t.y + t.vy * dt
            for j, b in enumerate(bodies):
                d = math.hypot(b.x - px, b.y - py)
                if d <= self.gate:
                    pairs.append((d, t.slot, j))
        pairs.sort()
        used_t, used_b = set(), set()
        for d, slot, j in pairs:
            if slot in used_t or j in used_b:
                continue
            used_t.add(slot); used_b.add(j)
            t = self.slots[slot]
            b = bodies[j]
            x, y = t.filt(b.x, b.y, now)
            dt = max(now - t.last_seen, 1e-3)
            a = min(1.0, dt / 0.3)
            t.vx += a * ((x - t.x) / dt - t.vx)
            t.vy += a * ((y - t.y) / dt - t.vy)
            t.x, t.y, t.last_seen, t.body = x, y, now, b
            if b.attached < ROOM_FREE:
                t.room_score = 0
            elif self.room_gate and b.attached >= ROOM_ATTACHED and b.steady >= ROOM_SCORE_STEADY:
                t.room_score += 1
                if t.room_score >= ROOM_SCORE and not t.released:
                    t.released = True
                    self.released += 1
            else:
                t.room_score = max(0, t.room_score - ROOM_DECAY)
            t.hits += 1
        for j, b in enumerate(bodies):
            if j in used_b:
                continue
            if self.room_gate and b.attached >= ROOM_ATTACHED and b.steady >= ROOM_STEADY:     # room (25-10)
                self.refused += 1
                continue
            free = next((i for i, s in enumerate(self.slots) if s is None), None)
            if free is None:
                break
            t = Track(self._next, free, b.x, b.y, now, now, body=b,
                      filt=OneEuro2D(self.smooth_cutoff, self.smooth_beta))
            t.filt(b.x, b.y, now)
            self._next += 1
            self.slots[free] = t
        for i, t in enumerate(self.slots):
            if t is not None and now - t.last_seen > self.lost_after:
                self.slots[i] = None
        return [t if t is not None and t.hits >= self.confirm else None for t in self.slots]


# ---- the whole frame ----------------------------------------------------------------------------
@dataclass
class FrameResult:
    world: np.ndarray            # region points, window frame
    foreground: np.ndarray       # mask over `world`
    bodies: list[Body]
    tracks: list[Track | None]
    times: np.ndarray | None = None   # per point of `world`
    t_mid: float | None = None        # median time of this frame's points (perf_counter s)


def thin(xyz: np.ndarray, times: np.ndarray | None, keep: float, seed: int) -> tuple[np.ndarray, np.ndarray | None]:
    """Keeps a random share `keep` of a frame's points, the same points for the same seed (the frame's
    lidar timestamp), so a replay thins exactly like the live run. It stands in for a lidar further
    away. The desk (2.4 m, seated 0.9 m out) is the etalage (3.4 m, standing 1.4 m from the glass line)
    at scale ~0.63; in the simulator the pointing arm gets 61 points per frame there against 32 in the
    etalage (1.9x, less than 1/s^2 because the arm is seen more end-on) and the body 2.8x: keep 0.5
    matches the arm, which is what the gestures live on."""
    if keep >= 1.0 or len(xyz) == 0:
        return xyz, times
    m = np.random.default_rng(abs(int(seed))).random(len(xyz)) < keep
    return xyz[m], (times[m] if times is not None else None)


SIDE_GATE = 0.25          # m: an arm is the one followed when its end lies within this of where that one's was
                          # (a larger gate for jumps to 0.5 m took over the other hand: 22-10, side 97.1 -> 96.2 %)
LAST_FRAME = 0.15         # s: seen this recently = seen in the previous frame
SIDE_MID = 0.20           # m: an end this close to the head axis says nothing by its position: real crossings keep the
                          # hand within 0.1-0.3 m of it, false ones lay with the hand far out (~0.4 m; review 22-10)
SIDE_SURE = 0.3           # an arm line that chose its side with at least this margin is right on its own, two hands split
                          # from the front with a clear pairing (0.99) included: in a real crossing that is the right evidence
SIDE_VOTES = 7
SIDE_SWITCH = 5
SIDE_FAST = 2             # frames running in which a sure arm line (SIDE_SURE, under 1.0) chose the other side: the
                          # side changes at once. Lab 22-10: in 154318 all 21 breaks fell in the first 0-4 frames of a real
                          # crossing, the line right; with this, crossed arms 88.3 -> 89.3 %, all 97.4 -> 97.8 %, swaps
                          # 5.9 -> 6.0 a minute, no recording worse, the simulator alike (86.0 %)
SIDE_KEEP = 0.5           # s: an arm not seen this long is forgotten
SIDE_EXCLUSIVE = True     # two followed hands never share a shoulder
TIP_GUARD = 0.15          # m: an end that falls back this much towards the shoulder in one frame (the tip on the wrist)
                          # is held at its place for that frame (styling session 22-10: 10 of 11 jumps in 150901)
ARM_CONFIRM = 2           # an arm shows once it was seen in this many frames ...
ARM_HOLD = 0.25           # s: ... and is kept this long when it drops out: frames come every 0.090-0.111 s, so 0.2 s
                          # covered a second missed frame only half the time (review 22-10: dropouts 14.9 -> 12.0 a
                          # minute with 0.25, better on all four recordings)


@dataclass
class _Follow:
    """An arm a track follows (_hold_sides)."""
    end: np.ndarray           # where its end was last seen
    side: int                 # the side it is drawn and carried on with
    seen: float               # when it was last seen
    votes: deque              # per frame the side it spoke for (_evidence), 0 for none
    sure: deque = field(default_factory=lambda: deque(maxlen=SIDE_VOTES))   # per frame the side a sure line chose, or 0
    hits: int = 1             # frames it was seen in
    arm: Arm | None = None    # its last Arm, for a short dropout
    guarded: bool = False     # its end was held back in the last frame


def _nearest_pairs(ends, places, gate) -> dict:
    """Arm k -> follow j, nearest pairs first (as the tracker does), within `gate`."""
    pairs: dict = {}
    for d, k, j in sorted((float(np.linalg.norm(p - e)), k, j) for k, e in enumerate(ends) for j, p in enumerate(places)):
        if d <= gate and k not in pairs and j not in pairs.values():
            pairs[k] = j
    return pairs


def _evidence(a: Arm, dx: float) -> int:
    """The side one frame speaks for: the arm line's when the position (left or right of the head axis by dx) agrees,
    when its margin is sure (SIDE_SURE), or when the end is in the middle and the line decided at all; else the
    position's; 0 in the middle with an undecided line.
    Lab 22-10: the measured side alone was 82-88 % right, its errors nearly all false crossings (hands held far out),
    while the position was right whenever nobody crossed. 22-10, eight recordings against the camera, against the
    vote of 21-10 (a4f2de9): side right 96.4 -> 97.4 %, arms not crossed 97.1 -> 98.2 %, crossed arms 88.3 -> 88.3 %
    (pointing ones 90.5 -> 90.5 %), side swaps 10.1 -> 5.9 a minute; no recording worse (150901 95.3 -> 99.0 %, 26.8 ->
    2.4 swaps a minute); the lab's simulator 86.0 -> 86.0 %. A middle of 0.08 m without splits had crossed arms at 72 %."""
    place = 0 if abs(dx) < SIDE_MID else (1 if dx > 0 else -1)
    if place == a.side or a.margin >= SIDE_SURE or (place == 0 and a.margin > 0):
        return a.side
    return place


def _hold_sides(track: Track, now: float, m: BodyModel) -> None:
    """The arms a track follows, from frame to frame (Titus 21/22-10: hand and shoulder stood still in the live view,
    but the line between them swapped sides, arms flickered, two hands hung on one shoulder).
    - Each arm is followed on its end: the nearest within SIDE_GATE.
    - Its side: the one its first frame speaks for (_evidence), changed when the other side wins SIDE_SWITCH of the
      last SIDE_VOTES frames; two followed hands never share a shoulder; a held side carries the hand on along the
      held shoulder.
    - An end that falls back TIP_GUARD towards the shoulder in one frame stays where it was for that frame.
    - An arm shows from its ARM_CONFIRM-th frame and is kept for ARM_HOLD when it drops out, unless another arm hangs
      on that shoulder by then."""
    b = track.body
    fol = [f for f in track.arm_sides if now - f.seen <= SIDE_KEEP]
    ends = [a.end if a.end is not None else a.hand for a in b.arms]
    pairs = _nearest_pairs(ends, [f.end for f in fol], SIDE_GATE)
    entry, used_end = [], []
    for k, a in enumerate(b.arms):
        vote = _evidence(a, float(ends[k][0] - b.x))
        if k not in pairs:
            side = vote or a.side
            fol.append(_Follow(ends[k], side, now, deque([vote], maxlen=SIDE_VOTES)))
            entry.append(fol[-1])
            used_end.append(ends[k])
            continue
        f = fol[pairs[k]]
        e = ends[k]
        if (TIP_GUARD and f.arm is not None and not f.guarded and b.shoulders is not None and now - f.seen <= LAST_FRAME
                and np.linalg.norm(f.arm.end - b.shoulders[f.side]) - np.linalg.norm(e - b.shoulders[f.side]) > TIP_GUARD):
            e, f.guarded = f.arm.end, True
        else:
            f.guarded = False
        f.end, f.seen, f.hits = e, now, f.hits + 1
        f.votes.append(vote)
        f.sure.append(a.side if SIDE_SURE <= a.margin < 1.0 else 0)
        fast = SIDE_FAST and len(f.sure) >= SIDE_FAST and all(v == -f.side for v in list(f.sure)[-SIDE_FAST:])
        if fast or sum(v == -f.side for v in f.votes) >= SIDE_SWITCH:
            f.side = -f.side
        entry.append(f)
        used_end.append(e)
    if SIDE_EXCLUSIVE and len(entry) == 2 and entry[0].side == entry[1].side:
        # two followed hands do not share a shoulder: the one with the longer memory of that side keeps it, the
        # other gets the shoulder left over (alike: the one lying more towards the other side)
        side = entry[0].side
        weak = min(entry, key=lambda f: (sum(v == side for v in f.votes), f.hits, side * float(f.end[0])))
        weak.side = -side
    for k, a in enumerate(b.arms):
        f, e = entry[k], used_end[k]
        if (f.side != a.side or f.guarded) and b.shoulders is not None:
            sh = b.shoulders[f.side]
            hand = _carry_on(e, sh, m)
            b.arms[k] = Arm(f.side, sh, hand, float(np.linalg.norm(hand - sh)), float(sh[1] - hand[1]), a.points, a.t, e,
                            a.margin)
        f.arm = b.arms[k]
    # Titus 22-10, flicker (140409: 52 arms a minute lived 1-2 frames, 59 gaps of 1-2 frames)
    shown = [b.arms[k] for k in range(len(b.arms)) if entry[k].hits >= ARM_CONFIRM]
    current = {id(f) for f in entry}                         # not held beside a shown arm on that shoulder
    sides = {entry[k].side for k in range(len(entry)) if entry[k].hits >= ARM_CONFIRM}
    shown += [f.arm for f in fol if id(f) not in current and f.arm is not None and f.hits >= ARM_CONFIRM
              and now - f.seen <= ARM_HOLD and f.side not in sides]
    b.arms = sorted(shown, key=lambda a: -a.forward)
    track.arm_sides = fol


FAR_RADIUS = 0.25         # m: body.tip "far" looks this far around the arm's end ...
FAR_POINTS = 3            # ... for this many points reaching furthest out
PAST_CELL = 0.08          # m: an earlier frame's point joins a still person only in a cell next to one of his own
_AROUND = np.array([(i, j, k) for i in (-1, 0, 1) for j in (-1, 0, 1) for k in (-1, 0, 1)])


def _cell_keys(p: np.ndarray, cell: float, around: bool = False) -> np.ndarray:
    """One integer per cell of `cell` m that the points lie in; with `around` also the 26 cells around each."""
    k = np.floor(p / cell).astype(np.int64)
    if around:
        k = (k[:, None, :] + _AROUND[None]).reshape(-1, 3)
    k = k + (1 << 20)
    return (k[:, 0] << 42) | (k[:, 1] << 21) | k[:, 2]


class Pipeline:
    """One frame in, people out. Someone standing still is measured on the last `accumulate` frames
    together: a hand is only a handful of points per 100 ms, and someone pointing holds still (a
    push smears by a frame, which the gestures do not mind). Someone walking is measured on the
    newest frame alone, so the track does not lag behind."""

    def __init__(self, mount: Mount, roi: Roi, background: Background | None = None, tracker: Tracker | None = None,
                 blob_args: dict | None = None, model: BodyModel | None = None, accumulate: int = 3,
                 still_speed: float = 0.35) -> None:
        self.mount, self.roi = mount, roi
        self.background = background or Background(roi)
        self.tracker = tracker or Tracker()
        self.blob_args = blob_args or {}
        self.model = model or BodyModel()
        self.still_speed = still_speed
        self.recent: deque = deque(maxlen=max(0, accumulate - 1))
        self.recent_t: deque = deque(maxlen=max(0, accumulate - 1))     # their times, in step with `recent`
        self.last: FrameResult | None = None

    def _with_past(self, groups: list[tuple[np.ndarray, np.ndarray]]) -> list[tuple[np.ndarray, np.ndarray]]:
        """Each group of a still standing person gets the earlier frames' points that lie next to its own
        (in a neighbouring cell of PAST_CELL) and nearer to it than to anyone else, with their times: those
        points are older. 21-10: it took every earlier point within 0.9 m of the person's middle, and seated
        0.6-0.8 m from the screens that took in the sparse returns from their surface: 'arms' of 3-6 points
        that pointed (132511: 275 frames; the pointing arm swapped sides 53 times a minute)."""
        still = [(t.x, t.y) for t in self.tracker.slots if t is not None and t.speed < self.still_speed]
        if not self.recent or not groups or not still:
            return groups
        past = np.concatenate(self.recent)
        past_t = np.concatenate(self.recent_t)
        centres = np.array([[np.median(g[:, 0]), np.median(g[:, 1])] for g, _ in groups])
        d = np.hypot(past[:, None, 0] - centres[None, :, 0], past[:, None, 1] - centres[None, :, 1])
        owner = d.argmin(axis=1)
        past_keys = _cell_keys(past, PAST_CELL)
        out = []
        for k, (g, gt) in enumerate(groups):
            if any(math.hypot(centres[k, 0] - sx, centres[k, 1] - sy) < 0.5 for sx, sy in still):
                take = (owner == k) & np.isin(past_keys, _cell_keys(g, PAST_CELL, around=True))
                g, gt = np.concatenate([g, past[take]]), np.concatenate([gt, past_t[take]])
            out.append((g, gt))
        return out

    def process(self, sensor_xyz: np.ndarray, now: float, times: np.ndarray | None = None,
                thin_keep: float = 1.0, seed: int = 0) -> FrameResult:
        """One frame at `now`; `times` per point (livox.Frame.times) when known, else every point is
        taken to be seen at `now`. With thin_keep < 1 the room still learns from every point and only
        the foreground keeps that share, chosen by `seed` (the frame's lidar timestamp, so a replay
        thins alike): thinning before the room left sparse spots below its threshold, and those stayed
        foreground as noise (19-10, desk: 90 points per empty frame against 38 thinned this way)."""
        w = self.mount.to_world(sensor_xyz.astype(np.float64))
        inside = self.roi.mask(w)
        w = w[inside]
        wt = times[inside] if times is not None and len(times) == len(inside) else np.full(len(w), now)
        # a track on a piece of the room (ROOM_SCORE) does not keep the room from learning it, also where it stands next
        # to a person (25-10, street simulator: a board learnt, then taken away beside someone: the pillar face behind it
        # came back as a track his protection kept alive, 1275 frames -> 101)
        protect = [(t.x, t.y) for t in self.tracker.slots if t is not None and t.room_score < ROOM_SCORE]
        rel = [t.body.pts for t in self.tracker.slots if t is not None and t.room_score >= ROOM_SCORE and t.body is not None
               and t.body.pts is not None and len(t.body.pts)]
        fg = self.background.update(w, now, protect, np.concatenate(rel) if rel else None)
        if thin_keep < 1.0 and len(w):
            fg = fg & (np.random.default_rng(abs(int(seed))).random(len(w)) < thin_keep)
        bodies = []
        if not self.background.learning(now):
            cur, cur_t = w[fg], wt[fg]
            groups = [(cur[idx], cur_t[idx]) for idx in blobs(cur, **self.blob_args)]
            bg = self.background
            against = [(bg.attached(g), bg.steady(g)) for g, _ in groups]      # on this frame's points alone
            for (g, gt), (att, steady) in zip(self._with_past(groups), against):
                b = measure(g, self.model, gt)
                if b is not None:
                    b.attached, b.steady = att, steady
                    bodies.append(b)
            if self.recent.maxlen:
                self.recent.append(cur)
                self.recent_t.append(cur_t)
        tracks = self.tracker.update(bodies, now)
        for t in self.tracker.slots:
            if t is not None and t.body is not None and t.last_seen == now:
                _hold_sides(t, now, self.model)
        self.last = FrameResult(w, fg, bodies, tracks, wt, float(np.median(wt)) if len(wt) else now)
        return self.last
