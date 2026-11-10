"""Camera rays x lidar depth -> a Body in the window frame at the camera's pace.
(docs/beeldengeluid-camera-lidar-gebaren.md §2.3 and §3.3, with the depth method of
docs/handover-gebaren-leren-2026-10.md §3.6.)

The camera knows the direction of a wrist to a fraction of a degree but not how far away it is; the
lidar knows how far things are but sees a hand as 2-4 points, ten times a second. A joint goes where its
camera ray meets that person's lidar points: the first surface along the ray, within a radius that
follows the lidar's point spacing at that range (1.5 x 1.03 degrees x range, at least 5 cm: CLAUDE.md,
thresholds relative to the system). For a wrist or fingertip the torso's points do not count (the ray
to a hanging hand grazes the chest). With the parent joint known, only points at about the bone length
from it count; when the ray meets nothing, the joint goes on its ray at the bone length from its parent,
on the side that carries the parent bone on (fingers continue the forearm); then the depth it had a
moment ago (`depth_hold_s`); then nothing. Where the lidar saw a hand near the fingertip's ray, that
hand anchors the depth: a chain that ran off by more than `chain_tolerance` (a shoulder a few cm wrong
grows down the arm, and along a pointing arm the camera ray to the elbow first meets the forearm)
yields to the point of the ray nearest to it. The head's points do not count for a hand either (a
fingertip the lidar missed has the face behind it on the ray). A lidar depth that would make a joint jump faster than
3 m/s is refused, at most 3 times in a row (else a wrong earlier position would stick). In the
simulator this put every joint within 2-5 cm (the nearest-lidar-hand rule of the first design: 27-37 cm).

One driver at a time (design §2.3): with a fresh camera observation and a valid projection the fused
Body drives the cursor and the drag; the push and the release stay on the lidar's hand-to-eye distance
(`ext` per side), because in this geometry a push runs almost along the camera's ray. The eye comes from
the lidar (`eye_from_camera` off). Lidar points are chosen by their own time (livox.Frame.times) around
the camera's capture time, not by the lidar Body: the hand of a merged still person is ~170 ms old.
"""
from __future__ import annotations

import math
from collections import defaultdict, deque
from dataclasses import dataclass, field

import numpy as np

from .calibration import Projection
from .camera_arms import CamPerson
from .filters import OneEuro
from .pointcloud import Arm, Body

ORDER = ("nose", "l_eye", "r_eye", "l_shoulder", "r_shoulder", "l_elbow", "r_elbow",
         "l_wrist", "r_wrist", "l_index", "r_index")
PARENT = {"l_elbow": "l_shoulder", "r_elbow": "r_shoulder", "l_wrist": "l_elbow", "r_wrist": "r_elbow",
          "l_index": "l_wrist", "r_index": "r_wrist"}
# bone length as a fraction of the shoulder width (Drillis and Contini) until this person is measured
BONE_PRIOR = {"elbow": 0.80, "wrist": 0.64, "index": 0.47}
# the lidar sees the surface; the keypoint is the centre of the joint, a little further along the ray
CENTRE_OFFSET = {"head": 0.07, "shoulder": 0.05, "elbow": 0.03, "wrist": 0.02, "index": 0.01}
BEHIND_GLASS_M = 0.03                  # m: a fused hand further behind the glass (window frame y < 0) is dropped
SIDE_OF = {"r": 1, "l": -1}            # the person's own right arm is side +1, like pointcloud.Arm


def kind_of(name: str) -> str:
    return "head" if name in ("nose", "l_eye", "r_eye", "l_ear", "r_ear") else name.split("_", 1)[1]


DRIVES = ("camera", "lidar")


@dataclass
class FusionConfig:
    hand_gate: float = 0.30        # m: a lidar hand belongs to a fused hand within this (for the push)
    depth_hold_s: float = 0.3      # without depth: keep the last one this long
    cam_timeout_s: float = 0.3     # an older camera observation -> the lidar drives ArmIntents
    eye_from_camera: bool = False
    smooth_cutoff: float = 2.0     # One-Euro on the 3D hand
    smooth_beta: float = 0.5
    max_age_s: float = 0.35        # a lidar Body older than this is no depth source any more
    point_window_s: float = 0.12   # lidar points within this of the camera's capture time count
    gate_min: float = 0.05         # m: the smallest ray radius
    gate_spacing: float = 1.5      # ... or this many times the lidar point spacing at that range
    angular_spacing_deg: float = 1.03
    cluster_gap: float = 0.08      # m along the ray: further behind the first surface is something else
    bone_tolerance: float = 0.35
    min_bone_samples: int = 15
    max_speed: float = 3.0         # m/s
    max_rejects: int = 3
    torso_radius: float = 0.10     # of the height
    chain_tolerance: float = 0.15  # m: a hand from the joint chain further than this from the lidar-hand anchor yields to it
    min_visibility: float = 0.3
    drive: str = "camera"          # "camera": a fresh fused hand drives the gestures | "lidar": the lidar
                                   # always drives, the fusion runs alongside (trace, camera stays on: A/B)

    @staticmethod
    def from_dict(d: dict | None) -> "FusionConfig":
        c = FusionConfig()
        names = {"handGate": "hand_gate", "depthHoldS": "depth_hold_s", "camTimeoutS": "cam_timeout_s",
                 "eyeFromCamera": "eye_from_camera", "smoothCutoff": "smooth_cutoff", "smoothBeta": "smooth_beta",
                 "maxAgeS": "max_age_s", "pointWindowS": "point_window_s", "gateMin": "gate_min",
                 "gateSpacing": "gate_spacing", "clusterGap": "cluster_gap", "boneTolerance": "bone_tolerance",
                 "maxSpeed": "max_speed", "maxRejects": "max_rejects", "torsoRadius": "torso_radius",
                 "minVisibility": "min_visibility", "drive": "drive"}
        for key, attr in names.items():
            if d and key in d:
                setattr(c, attr, type(getattr(c, attr))(d[key]))
        if c.drive not in DRIVES:
            raise ValueError(f"fusion.drive must be one of {DRIVES}, not {c.drive!r}")
        return c

    def to_dict(self) -> dict:
        return {"handGate": self.hand_gate, "depthHoldS": self.depth_hold_s, "camTimeoutS": self.cam_timeout_s,
                "eyeFromCamera": self.eye_from_camera, "smoothCutoff": self.smooth_cutoff, "smoothBeta": self.smooth_beta,
                "maxAgeS": self.max_age_s, "pointWindowS": self.point_window_s, "drive": self.drive}


@dataclass
class Lifted:
    xyz: np.ndarray | None
    source: str = "none"           # lidar | bone | held | none
    points: int = 0


class BodyFusion:
    def __init__(self, proj: Projection, cfg: FusionConfig | None, mount_hash: str, lidar_origin=(0.0, 0.0, 2.4)) -> None:
        """Refuses to fuse (update_camera gives the lidar Body back, mode 'lidar') when the projection was
        made for another mount."""
        self.proj = proj
        self.cfg = cfg or FusionConfig()
        self.valid = bool(proj is not None and proj.mount_hash and proj.mount_hash == mount_hash)
        self.C = proj.centre() if proj is not None else np.zeros(3)
        self.origin = np.asarray(lidar_origin, dtype=float)
        self.bodies: deque = deque(maxlen=6)          # (t, Body) of the engaged visitor, newest last
        self.points: deque = deque(maxlen=8)          # (points (n, 3), times (n,)) of that visitor's recent frames
        self.prev: dict[str, tuple[float, np.ndarray]] = {}
        self.samples: dict[str, list[float]] = defaultdict(list)
        self.bones: dict[str, float] = {}
        self.rejects: dict[str, int] = defaultdict(int)
        self.held: dict[str, tuple[float, float]] = {}  # joint -> (t, depth along its ray)
        self.filt = {s: [OneEuro(self.cfg.smooth_cutoff, self.cfg.smooth_beta) for _ in range(3)] for s in (1, -1)}
        self.mode = "none"
        self.cam_t = -1e9
        self.last_arms: list[dict] = []
        self.ext: dict[int, float] = {}

    # ---- the lidar side --------------------------------------------------------------------------
    def update_lidar(self, body: Body | None, t_mid: float) -> None:
        """The newest lidar measurement of the engaged visitor. `t_mid`: when the lidar saw it (Body.t
        when the points carried their times)."""
        if body is None:
            return
        t = body.t if body.t is not None else t_mid
        self.bodies.append((t, body))
        if body.pts is not None and len(body.pts):
            times = body.pts_t if body.pts_t is not None else np.full(len(body.pts), t)
            self.points.append((np.asarray(body.pts, dtype=float), np.asarray(times, dtype=float)))

    def _lidar_body(self, t: float) -> Body | None:
        cands = [(abs(bt - t), b) for bt, b in self.bodies if t - bt <= self.cfg.max_age_s]
        return min(cands, key=lambda c: c[0])[1] if cands else None

    def _points_at(self, t: float) -> np.ndarray:
        if not self.points:
            return np.zeros((0, 3))
        pts = np.concatenate([p for p, _ in self.points])
        times = np.concatenate([ts for _, ts in self.points])
        near = np.abs(times - t) <= self.cfg.point_window_s
        if near.sum() < 20:                            # too few around that moment: the newest frame, if not too old
            pts, times = self.points[-1]
            if not len(times) or abs(float(np.median(times)) - t) > self.cfg.max_age_s:
                return np.zeros((0, 3))
            near = np.ones(len(pts), dtype=bool)
        return pts[near]

    # ---- one ray ------------------------------------------------------------------------------------
    def _gate(self, rng: np.ndarray) -> np.ndarray:
        spacing = rng * math.radians(self.cfg.angular_spacing_deg)
        return np.maximum(self.cfg.gate_min, self.cfg.gate_spacing * spacing)

    def _ray_depth(self, d: np.ndarray, pts: np.ndarray, rng: np.ndarray, shell=None) -> tuple[float, int] | None:
        if len(pts) == 0:
            return None
        v = pts - self.C
        s = v @ d
        r2 = np.einsum("ij,ij->i", v, v) - s * s
        g = self._gate(rng)
        m = (s > 0.2) & (r2 <= g * g)
        if shell is not None:
            centre, length = shell
            m &= np.abs(np.linalg.norm(pts - centre, axis=1) - length) <= self.cfg.bone_tolerance * length
        if not m.any():
            return None
        ss = np.sort(s[m])
        gaps = np.nonzero(np.diff(ss) > self.cfg.cluster_gap)[0]
        end = int(gaps[0]) + 1 if len(gaps) else len(ss)
        return float(np.median(ss[:end])), end

    def _bone(self, name: str, out: dict[str, Lifted]) -> float | None:
        if name in self.bones:
            return self.bones[name]
        sh = [out.get(f"{s}_shoulder") for s in ("l", "r")]
        if all(x is not None and x.xyz is not None for x in sh):
            width = float(np.linalg.norm(sh[0].xyz - sh[1].xyz))
            if 0.2 <= width <= 0.6:
                return BONE_PRIOR[kind_of(name)] * width
        return None

    def _fix_bones(self) -> None:
        pooled: dict[str, list[float]] = defaultdict(list)
        for name, xs in self.samples.items():
            pooled[kind_of(name)] += xs
        for kind, xs in pooled.items():
            if len(xs) >= self.cfg.min_bone_samples and f"l_{kind}" not in self.bones:
                length = float(np.median(xs))
                self.bones[f"l_{kind}"] = self.bones[f"r_{kind}"] = length

    @staticmethod
    def _hint(name: str, out: dict[str, Lifted], lidar_hands: dict[str, np.ndarray]) -> np.ndarray | None:
        """Which way the bone to `name` goes: on along the parent bone; for the elbow, towards the hand
        the lidar saw on that side, and straight down without one (an arm that does not stick out hangs)."""
        parent = PARENT[name]
        grand = PARENT.get(parent)
        if grand is not None and out[grand].xyz is not None and out[parent].xyz is not None:
            v = out[parent].xyz - out[grand].xyz
        elif kind_of(name) == "elbow" and out[parent].xyz is not None:
            hand = lidar_hands.get(name[0])
            v = hand - out[parent].xyz if hand is not None else np.array([0.0, 0.0, -1.0])
        else:
            return None
        n = float(np.linalg.norm(v))
        return v / n if n > 1e-6 else None

    def _on_sphere(self, d, centre, radius, hint, prev) -> np.ndarray:
        oc = self.C - centre
        b = float(d @ oc)
        disc = b * b - (float(oc @ oc) - radius * radius)
        if disc < 0:
            return self.C + d * max(0.0, -b)
        roots = [r for r in (-b - math.sqrt(disc), -b + math.sqrt(disc)) if r > 0.2] or [-b + math.sqrt(disc)]
        cands = [self.C + d * r for r in roots]
        if len(cands) == 2:
            if hint is not None:
                return max(cands, key=lambda p: float((p - centre) @ hint))
            if prev is not None:
                return min(cands, key=lambda p: float(np.linalg.norm(p - prev[1])))
        return cands[0]

    def lift(self, person: CamPerson, pts: np.ndarray, t: float, lidar_body: Body | None) -> dict[str, Lifted]:
        """Every visible joint of `person` into the window frame, with where its depth came from."""
        c = self.cfg
        names = [n for n in ORDER if person.xy(n, c.min_visibility) is not None]
        out: dict[str, Lifted] = {n: Lifted(None) for n in ORDER}
        if not names:
            return out
        _, dirs = self.proj.rays(np.array([person.xy(n) for n in names]))
        rng = np.linalg.norm(pts - self.origin, axis=1) if len(pts) else np.zeros(0)
        not_torso = np.ones(len(pts), dtype=bool)
        lidar_hands: dict[str, np.ndarray] = {}
        if lidar_body is not None:
            h = lidar_body.height
            if len(pts):
                r_axis = np.hypot(pts[:, 0] - lidar_body.x, pts[:, 1] - lidar_body.y)
                torso = (r_axis < c.torso_radius * h) & (pts[:, 2] > 0.50 * h) & (pts[:, 2] < 0.85 * h)
                # the head too: a fingertip the lidar missed has the face right behind it on the camera's ray
                head = (r_axis < 0.14) & (pts[:, 2] > h - 0.30)
                not_torso = ~(torso | head)
            for a in lidar_body.arms:
                key = "r" if a.side > 0 else "l"
                if key not in lidar_hands:
                    lidar_hands[key] = a.hand
        for name, d in zip(names, dirs):
            kind = kind_of(name)
            use = not_torso if kind in ("wrist", "index") else np.ones(len(pts), dtype=bool)
            parent = out.get(PARENT.get(name, ""), Lifted(None))
            length = self._bone(name, out) if name in PARENT else None
            known = parent.xyz is not None and length
            res = self._ray_depth(d, pts[use], rng[use], (parent.xyz, length) if known else None)
            recent = self.prev.get(name) if name in self.prev and t - self.prev[name][0] <= c.depth_hold_s else None
            by_lidar = Lifted(self.C + d * (res[0] + CENTRE_OFFSET[kind]), "lidar", res[1]) if res else None
            by_bone = (Lifted(self._on_sphere(d, parent.xyz, length, self._hint(name, out, lidar_hands), recent), "bone")
                       if known else None)

            def jump_ok(cand: Lifted) -> bool:
                return float(np.linalg.norm(cand.xyz - recent[1])) <= c.max_speed * max(t - recent[0], 1.0 / 60.0) + c.gate_min

            if (by_lidar is not None and by_bone is not None and recent is not None and not jump_ok(by_lidar)
                    and jump_ok(by_bone) and self.rejects[name] < c.max_rejects):
                out[name] = by_bone
                self.rejects[name] += 1
            elif by_lidar is not None:
                out[name] = by_lidar
                self.rejects[name] = 0
            elif by_bone is not None:
                out[name] = by_bone
            elif recent is not None:
                out[name] = Lifted(self.C + d * float(np.linalg.norm(recent[1] - self.C)), "held")
            if out[name].xyz is not None:
                if out[name].source != "held":
                    self.prev[name] = (t, out[name].xyz)
                if name in PARENT and out[name].source == "lidar" and parent.source == "lidar":
                    self.samples[name].append(float(np.linalg.norm(out[name].xyz - parent.xyz)))
        self._fix_bones()
        return out

    # ---- the camera side ------------------------------------------------------------------------------
    def update_camera(self, person: CamPerson | None, t_capture: float, now: float) -> tuple[Body | None, dict[int, float]]:
        """One camera frame -> (fused Body in the window frame, lidar extension per side {+1/-1: m}).
        Without a valid projection or a camera person: the newest lidar Body, as it is."""
        lidar = self._lidar_body(t_capture)
        self.ext = self._extensions(lidar)
        if lidar is None:
            self.mode = "none"
            return None, {}
        if not self.valid or person is None:
            self.mode = "lidar"
            return lidar, self.ext
        self.cam_t = now
        pts = self._points_at(t_capture)
        lifted = self.lift(person, pts, t_capture, lidar)
        arms, rows = [], []
        used: set[int] = set()
        for key, side in SIDE_OF.items():
            tip, wrist = lifted[f"{key}_index"], lifted[f"{key}_wrist"]
            hand_l = tip if tip.xyz is not None else wrist
            name = f"{key}_index" if tip.xyz is not None else f"{key}_wrist"
            anchor = self._on_lidar_hand(person, name, lidar, used)
            if anchor is not None and (hand_l.xyz is None or float(np.linalg.norm(hand_l.xyz - anchor[0])) > self.cfg.chain_tolerance):
                # the chain of joints ran off (a shoulder a few cm wrong grows down the arm); the lidar's own
                # hand pins the depth: the point of the fingertip's ray nearest to it
                hand_l = Lifted(anchor[0], "lidar-hand", anchor[1])
            if hand_l.xyz is not None and hand_l.xyz[1] < -BEHIND_GLASS_M:
                # nobody reaches through the glass (or the screen): along the camera's steep ray a depth error
                # is a height error, and 'bone' put the hand 3-19 cm behind it in 15 of 16 takes (19-10)
                hand_l = Lifted(None, "behind-glass")
            shoulder = lifted[f"{key}_shoulder"].xyz
            if shoulder is None:
                shoulder = np.array([lidar.x + side * 0.19, lidar.y, 0.82 * lidar.height])
            joint = f"{key}_index" if tip.xyz is not None else f"{key}_wrist"
            age = t_capture - self.prev[joint][0] if joint in self.prev else None
            row = {"side": side, "depthSource": hand_l.source, "points": hand_l.points,
                   "depthAge": None if age is None else round(max(0.0, age), 3)}
            if hand_l.xyz is None:
                rows.append(row)
                continue
            if hand_l.source == "lidar":
                # depth from this moment's lidar points along the fingertip's ray: a fresher hand-to-eye
                # distance than the body measure's (which merges 300 ms for someone sitting still), still
                # the lidar's depth and the lidar's eye
                self.ext[side] = float(np.linalg.norm(hand_l.xyz - lidar.eye))
            hand = np.array([f(float(v), now) for f, v in zip(self.filt[side], hand_l.xyz)])
            arms.append(Arm(side, shoulder, hand, float(np.linalg.norm(hand - shoulder)), float(shoulder[1] - hand[1]),
                            max(hand_l.points, 1), t_capture))
            row.update({"hand": [round(float(v), 3) for v in hand], "extension": self.ext.get(side)})
            rows.append(row)
        arms.sort(key=lambda a: -a.forward)
        self.last_arms = rows
        self.mode = "fused"
        eye = lidar.eye
        return Body(lidar.x, lidar.y, lidar.height, eye, arms, lidar.points, t_capture), self.ext

    def _on_lidar_hand(self, person: CamPerson, name: str, lidar: Body, used: set[int]) -> tuple[np.ndarray, int] | None:
        """The point on the camera ray of `name` nearest to a lidar hand within `hand_gate` of the ray (the
        design's first rule), each lidar hand used once."""
        xy = person.xy(name, self.cfg.min_visibility)
        if xy is None or not lidar.arms:
            return None
        _, d = self.proj.rays(xy)
        d = d[0]
        best = None
        for i, a in enumerate(lidar.arms):
            if i in used:
                continue
            v = a.hand - self.C
            s_ = float(v @ d)
            if s_ <= 0.2:
                continue
            off = float(np.linalg.norm(v - s_ * d))
            if off <= self.cfg.hand_gate and (best is None or off < best[0]):
                best = (off, i, self.C + s_ * d + CENTRE_OFFSET[kind_of(name)] * d, a.points)
        if best is None:
            return None
        used.add(best[1])
        return best[2], best[3]

    def _extensions(self, lidar: Body | None) -> dict[int, float]:
        """|lidar hand - lidar eye| per side, the side found by the fused hand nearest to each lidar hand
        (the lidar's own side guess flips when an arm points across the body)."""
        if lidar is None:
            return {}
        out: dict[int, float] = {}
        fused = {r["side"]: np.array(r["hand"]) for r in self.last_arms if "hand" in r}
        for a in lidar.arms:
            side = a.side
            if fused:
                near = min(fused, key=lambda s: float(np.linalg.norm(fused[s] - a.hand)))
                if float(np.linalg.norm(fused[near] - a.hand)) <= self.cfg.hand_gate:
                    side = near
            if side not in out:
                out[side] = float(np.linalg.norm(a.hand - lidar.eye))
        return out

    def camera_fresh(self, now: float) -> bool:
        return self.valid and now - self.cam_t <= self.cfg.cam_timeout_s

    # ---- choosing and framing ---------------------------------------------------------------------------
    def choose_person(self, persons: list[CamPerson], track_xy, height: float) -> CamPerson | None:
        """The camera person whose head is nearest to where the lidar's engaged visitor's head projects."""
        if not persons:
            return None
        if self.proj is None or track_xy is None:
            return max(persons, key=lambda p: p.score)
        head_w = np.array([track_xy[0], track_xy[1], height - 0.11])
        px, depth = self.proj.project(head_w)
        if depth[0] <= 0:
            return max(persons, key=lambda p: p.score)
        target = px[0]

        def dist(p: CamPerson) -> float:
            h = p.head_xy(self.cfg.min_visibility)
            if h is None:
                x0, y0, x1, y1 = p.bbox
                h = np.array([(x0 + x1) / 2, y0])
            return float(np.linalg.norm(h - target))
        best = min(persons, key=dist)
        x0, y0, x1, y1 = best.bbox
        limit = max(1.5 * max(x1 - x0, y1 - y0), 80.0)
        return best if dist(best) <= limit else None

    def focus_box(self, track_xy, height: float, width: int, height_px: int, margin: float = 0.6) -> tuple[int, int, int, int] | None:
        """The crop around the engaged visitor: the box of a 0.5 m cylinder from the knees to above the
        head, projected, plus `margin` of its size around it (arms reach out)."""
        if self.proj is None or track_xy is None:
            return None
        x, y = track_xy
        ring = [(x + 0.5 * math.cos(a), y + 0.5 * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 8, endpoint=False)]
        pts = np.array([[rx, ry, z] for rx, ry in ring for z in (0.3, height + 0.15)])
        px, depth = self.proj.project(pts)
        px = px[depth > 0]
        if len(px) < 4:
            return None
        x0, y0 = px.min(axis=0)
        x1, y1 = px.max(axis=0)
        mx, my = margin * (x1 - x0) / 2, margin * (y1 - y0) / 2
        box = (int(max(0, x0 - mx)), int(max(0, y0 - my)), int(min(width, x1 + mx)), int(min(height_px, y1 + my)))
        return box if box[2] - box[0] >= 32 and box[3] - box[1] >= 32 else None

    def snapshot(self, now: float | None = None) -> dict:
        return {"mode": self.mode, "valid": self.valid,
                "camAge": None if now is None or self.cam_t < 0 else round(now - self.cam_t, 3),
                "arms": list(self.last_arms), "ext": {str(k): round(v, 3) for k, v in self.ext.items()},
                "bones": {k: round(v, 3) for k, v in self.bones.items()}}
