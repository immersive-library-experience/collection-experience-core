"""Two or more LD2450 radars a metre or more apart, used for their RANGES only: the person is where
the range circles meet (multilateration). The bearing of an LD2450 is not usable for position: in
the September 2026 trial it stuck near straight ahead for people up to 38 degrees aside, indoors and
outdoors, one radar or three, old firmware and new (docs/proef-radars-opstelling-2026-09.md §9b);
the range was right to a few centimetres. Two radars 1.56 m apart gave a sideways wander of ~6 cm at
1.5-2.5 m; a third radar between them added nothing.

Output is what `Engagement` and the camera fusion already take: three positional slots of `Target`
(x to the right, y forward, metres; speed; resolution), in a frame centred between the radars, so
the OSC contract (/person/{i}/pos, /engage/*) stays the same.

Which target of radar A belongs with which target of radar B: every pairing (or, with three radars,
every combination) whose ranges meet in a point in front of the radars is a candidate; candidates
are scored on the misfit of the ranges, the difference of the radial speeds (a person walking moves
towards or away from both radars alike, a reflection often does not), how many radars saw it, and
the distance to an existing track. The best ones are taken greedily, no target used twice. A
reflection that happens to meet (two ranges always meet if they differ by less than the baseline)
is pushed out by `max_range` and, in the engagement, by the zone.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from itertools import product

import numpy as np

from .filters import OneEuro2D
from .ld2450 import Target
from .radar_array import Pose, parse_poses, solve_ranges, to_world

SLOTS = 3


@dataclass
class _Track:
    x: float
    y: float
    t: float
    speed: float
    filt: OneEuro2D


def parse_array(spec: str) -> list[Pose]:
    """'COM21:0,0;COM22:1.56,0' -> poses (port:x,y[,yaw]), named A, B, ..."""
    return parse_poses(spec)


class RangeArray:
    def __init__(self, poses: list[Pose], max_residual: float = 0.25, speed_gate: float = 0.5,
                 max_range: float = 8.0, track_gate: float = 0.8, keep_s: float = 0.6,
                 single_fallback: bool = True, smooth_cutoff: float = 1.5, smooth_beta: float = 0.3) -> None:
        if len(poses) < 2:
            raise ValueError("a range array needs at least two radars")
        self.poses = poses
        self.centres = np.array([[q.x, q.y] for q in poses])
        self.origin = self.centres.mean(axis=0)          # output frame: centred between the radars
        self.max_residual, self.speed_gate, self.max_range = max_residual, speed_gate, max_range
        self.track_gate, self.keep_s, self.single_fallback = track_gate, keep_s, single_fallback
        # One-Euro per person: min cutoff (Hz, lower = calmer when standing) and beta (higher = less lag walking)
        self.smooth_cutoff, self.smooth_beta = smooth_cutoff, smooth_beta
        self.tracks: list[_Track | None] = [None] * SLOTS
        self.last_points: list[tuple[float, float]] = []  # raw multilaterated points (for views/tests)

    # ---- candidates -------------------------------------------------------------------------
    def _in_front(self, p) -> bool:
        return any(np.dot(p - [q.x, q.y], [-math.sin(math.radians(q.yaw_deg)), math.cos(math.radians(q.yaw_deg))]) > 0.1
                   for q in self.poses)

    def _candidates(self, frames: list[list]) -> list[tuple[float, np.ndarray, float, list]]:
        """(score, point, speed, [(radar, slot)]) for every combination of targets that meets."""
        per = [[(j, t) for j, t in enumerate(fr) if t is not None and t.distance <= self.max_range] for fr in frames]
        seen = sum(1 for p in per if p)
        out = []
        for combo in product(*[p + [None] for p in per]):
            used = [(i, c) for i, c in enumerate(combo) if c is not None]
            if len(used) < 2:
                continue
            c = self.centres[[i for i, _ in used]]
            r = np.array([t.distance for _, (_, t) in used])
            p, rms = solve_ranges(c, r)
            if rms > self.max_residual or not self._in_front(p):
                continue
            speeds = [t.speed for _, (_, t) in used]
            dv = max(speeds) - min(speeds)
            if dv > self.speed_gate:
                continue
            score = rms + 0.2 * dv + 0.3 * (seen - len(used))
            out.append((score, p, float(np.mean(speeds)), [(i, j) for i, (j, _) in used]))
        return out

    # ---- update -----------------------------------------------------------------------------
    def update(self, frames: list[list], t: float) -> list:
        """frames: per radar its latest three slots (Target|None; [] for a stale radar).
        Returns three positional slots (Target|None) in the array frame."""
        frames = [list(f) for f in frames]
        cands = self._candidates(frames)
        # a candidate close to an existing track is preferred (keeps identities through crossings)
        live = [tr for tr in self.tracks if tr is not None and t - tr.t <= self.keep_s]
        def with_track(c):
            if not live:
                return c[0]
            d = min(math.hypot(c[1][0] - tr.x, c[1][1] - tr.y) for tr in live)
            return c[0] + 0.3 * min(d, 2.0)
        cands.sort(key=with_track)
        taken: set[tuple[int, int]] = set()
        points: list[tuple[np.ndarray, float]] = []
        for score, p, v, used in cands:
            if any(u in taken for u in used):
                continue
            taken.update(used)
            points.append((p, v))
            if len(points) == SLOTS:
                break
        if not points and self.single_fallback:
            # nobody seen by two radars (at the edge of one radar's view): that radar's own position,
            # with its poor bearing, is better than dropping a person who is there
            for q, fr in zip(self.poses, frames):
                for tg in fr:
                    if tg is not None and tg.distance <= self.max_range:
                        wx, wy = to_world(tg.x, tg.y, q)
                        points.append((np.array([float(wx), float(wy)]), tg.speed))
                if points:
                    points = points[:1]
                    break
        self.last_points = [(float(p[0]), float(p[1])) for p, _ in points]
        self._assign(points, t)
        out: list = [None] * SLOTS
        for i, tr in enumerate(self.tracks):
            if tr is not None and t - tr.t <= self.keep_s:
                out[i] = Target(tr.x - float(self.origin[0]), tr.y - float(self.origin[1]), tr.speed, 0)
        return out

    def _assign(self, points, t: float) -> None:
        free = [i for i, tr in enumerate(self.tracks) if tr is None or t - tr.t > self.keep_s]
        pairs = sorted((math.hypot(p[0] - tr.x, p[1] - tr.y), i, k)
                       for k, (p, _) in enumerate(points)
                       for i, tr in enumerate(self.tracks) if tr is not None and t - tr.t <= self.keep_s)
        done_p, done_t = set(), set()
        for d, i, k in pairs:
            if d > self.track_gate or i in done_t or k in done_p:
                continue
            p, v = points[k]
            tr = self.tracks[i]
            tr.x, tr.y = tr.filt(float(p[0]), float(p[1]), t)
            tr.t, tr.speed = t, v
            done_t.add(i); done_p.add(k)
        for k, (p, v) in enumerate(points):
            if k in done_p or not free:
                continue
            i = free.pop(0)
            tr = _Track(float(p[0]), float(p[1]), t, v, OneEuro2D(self.smooth_cutoff, self.smooth_beta))
            tr.x, tr.y = tr.filt(tr.x, tr.y, t)
            self.tracks[i] = tr
        for i, tr in enumerate(self.tracks):
            if tr is not None and t - tr.t > self.keep_s:
                self.tracks[i] = None


class ArrayRadar:
    """Several LD2450Readers + a RangeArray behind the reader interface the service already uses:
    `latest()` -> (three slots, timestamp, frame count), `close()`. The multilateration runs when any
    radar has a new frame; a radar silent for more than `stale_s` counts as seeing nobody."""

    def __init__(self, spec: str, baud: int = 256000, stale_s: float = 0.5, **kw) -> None:
        import logging
        import threading
        import time

        from .ld2450 import LD2450Reader

        self._time = time
        self.poses = parse_array(spec)
        self.array = RangeArray(self.poses, **kw)
        self.readers = [LD2450Reader(q.port, baud) for q in self.poses]
        self.stale_s = stale_s
        self._lock = threading.Lock()
        self._counts: tuple = ()
        self._out: list = [None] * SLOTS
        self._ts = 0.0
        logging.getLogger(__name__).info(
            "radar array: %s (ranges only, origin between the radars)",
            ", ".join(f"{q.name}={q.port} at ({q.x:g},{q.y:g})" for q in self.poses))

    def latest(self) -> tuple[list, float, int]:
        with self._lock:
            now = self._time.perf_counter()
            got = [r.latest() for r in self.readers]
            counts = tuple(n for _, _, n in got)
            if counts != self._counts:
                self._counts = counts
                frames = [s if now - ts <= self.stale_s else [] for s, ts, _ in got]
                self._out = self.array.update(frames, now)
                self._ts = max(ts for _, ts, _ in got)
            return list(self._out), self._ts, sum(counts)

    def alive(self) -> list[bool]:
        now = self._time.perf_counter()
        return [now - r.latest()[1] <= 1.0 for r in self.readers]

    def close(self) -> None:
        for r in self.readers:
            r.close()
