"""Several LD2450 radars in one room: the geometry and the fusion of the array experiment.

World frame: a floor plan you choose (tape on the floor), x to the right and y forward as seen from
behind the main radar. Every radar has a pose (x, y, yaw): where it stands and which way it looks;
yaw 0 looks along +y, +90 is turned to its left (it then looks along -x). Pure functions on numpy
arrays; `radar_pair` keeps the two-radar statistics (describe, correlation, block means).
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Pose:
    name: str
    port: str
    x: float
    y: float
    yaw_deg: float = 0.0


def parse_poses(spec: str) -> list[Pose]:
    """'COM8:0,0,0;COM10:1.0,0,0;COM11:3,1.5,90' -> poses named A, B, C ... (x, y in metres, yaw in degrees)."""
    poses = []
    for i, part in enumerate(p.strip() for p in spec.split(";") if p.strip()):
        port, _, pose = part.partition(":")
        nums = [float(v) for v in pose.split(",")] if pose else []
        nums += [0.0] * (3 - len(nums))
        poses.append(Pose(chr(ord("A") + i), port.strip(), nums[0], nums[1], nums[2]))
    return poses


def to_world(x, y, pose: Pose):
    """A radar's own (x, y) in the floor plan: turned by its yaw, moved to where it stands."""
    a = math.radians(pose.yaw_deg)
    x, y = np.asarray(x, dtype=float), np.asarray(y, dtype=float)
    return x * math.cos(a) - y * math.sin(a) + pose.x, x * math.sin(a) + y * math.cos(a) + pose.y


def look_direction(pose: Pose):
    """Unit vector of the radar's line of sight in the floor plan."""
    a = math.radians(pose.yaw_deg)
    return np.array([-math.sin(a), math.cos(a)])


def fuse_mean(positions):
    """Plain average of the radars' world positions (n_radars x n x 2); a radar without a target
    (NaN) is left out of that sample."""
    p = np.asarray(positions, dtype=float)
    return np.nanmean(p, axis=0)


def fuse_radial(positions, poses: list[Pose], sigma_range: float = 0.03, sigma_bearing_deg: float = 4.0):
    """Every radar measures well ALONG its line of sight (range) and badly ACROSS it (bearing). Weighted
    least squares where each radar's measurement counts with 1/sigma_range^2 along its own look
    direction and 1/(range*sigma_bearing)^2 across: two radars looking at right angles then give a
    position as sharp as their ranges, which is the point of the crossed arrangement. positions:
    n_radars x n x 2 in the floor plan (NaN = no target). Returns n x 2."""
    p = np.asarray(positions, dtype=float)
    n_radars, n, _ = p.shape
    out = np.full((n, 2), np.nan)
    sb = math.radians(sigma_bearing_deg)
    for k in range(n):
        a = np.zeros((2, 2)); b = np.zeros(2); used = 0
        for i, pose in enumerate(poses):
            m = p[i, k]
            if np.isnan(m).any():
                continue
            d = look_direction(pose)
            r = float(np.hypot(m[0] - pose.x, m[1] - pose.y))
            radial = np.array([m[0] - pose.x, m[1] - pose.y]) / r if r > 1e-6 else d
            across = np.array([-radial[1], radial[0]])
            w = np.outer(radial, radial) / sigma_range ** 2 + np.outer(across, across) / max(r * sb, 1e-3) ** 2
            a += w; b += w @ m; used += 1
        if used >= 1:
            out[k] = np.linalg.solve(a, b) if np.linalg.cond(a) < 1e12 else p[:, k][~np.isnan(p[:, k]).any(axis=1)].mean(axis=0)
    return out


def fuse_ranges(ranges, poses: list[Pose], start=None, iterations: int = 12, max_step: float = 0.5,
                max_residual: float = 0.4):
    """Position from the ranges alone (multilateration, Gauss-Newton), for radars that stand metres
    apart: with three radars around a person the ranges pin the position down without any bearing.
    ranges: n_radars x n (NaN = no target). Returns n x 2; NaN where fewer than two ranges exist, and
    NaN where the ranges do not meet in one point (RMS misfit above max_residual: the radars are
    ranging different targets). Steps are damped and capped: radars on one line give a near-singular
    Jacobian, and ranges that cannot meet (7.5 m and 1.5 m) otherwise throw the solution kilometres off."""
    rg = np.asarray(ranges, dtype=float)
    n_radars, n = rg.shape
    out = np.full((n, 2), np.nan)
    centres = np.array([[q.x, q.y] for q in poses])
    for k in range(n):
        ok = ~np.isnan(rg[:, k])
        if ok.sum() < 2:
            continue
        c, r = centres[ok], rg[ok, k]
        s0 = start[k] if start is not None and not np.isnan(start[k]).any() else None
        p, rms = solve_ranges(c, r, s0, iterations, max_step)
        if rms <= max_residual:
            out[k] = p
    return out


def solve_ranges(centres, ranges, start=None, iterations: int = 12, max_step: float = 0.5):
    """One multilateration: the point whose distances to `centres` (m x 2) best match `ranges` (m),
    and the RMS misfit. Damped, capped Gauss-Newton; starts in front of the radars unless told."""
    c, r = np.asarray(centres, dtype=float), np.asarray(ranges, dtype=float)
    p = np.array(start, dtype=float) if start is not None else c.mean(axis=0) + np.array([0.0, r.mean()])
    for _ in range(iterations):
        d = p - c
        dist = np.maximum(np.hypot(d[:, 0], d[:, 1]), 1e-6)
        j = d / dist[:, None]
        step = np.linalg.solve(j.T @ j + 1e-3 * np.eye(2), -j.T @ (dist - r))
        size = math.hypot(*step)
        if size > max_step:
            step *= max_step / size
        p = p + step
        if size < 1e-4:
            break
    return p, float(np.sqrt(np.mean((np.hypot(*(p - c).T) - r) ** 2)))


def pick_consistent(candidates, poses: list[Pose], prev=None, max_residual: float = 0.3,
                    missing_penalty: float = 0.3, jump_weight: float = 0.1):
    """Which target of every radar is the person? An LD2450 reports up to three targets, and the one it
    lists first is often a reflection (23-09: a 'target' at 7 m that only appears when someone is in the
    room). The bearings can't settle it (they were off by up to 45 degrees), the ranges can: pick one
    target per radar (or none) so that the ranges meet in one point. Score = RMS range misfit, plus
    `missing_penalty` per radar left out that did see something (any two ranges always meet, so fewer
    radars must cost more), plus `jump_weight` x the step from `prev` (the last fused point).
    candidates: per radar a list of (x, y) in its own frame. Returns (choice, point): per radar the
    index of its chosen target or None, and the fused floor-plan point (None when nothing fits; the
    choice then falls back to each radar's target nearest `prev`, or its nearest one)."""
    from itertools import product
    centres = np.array([[q.x, q.y] for q in poses])
    rng = [[math.hypot(x, y) for x, y in cs] for cs in candidates]
    options = [list(range(len(cs))) + [None] if cs else [None] for cs in candidates]
    seen = sum(1 for cs in candidates if cs)
    best = (math.inf, None, None)
    for combo in product(*options):
        used = [i for i, j in enumerate(combo) if j is not None]
        if len(used) < 2:
            continue
        c = centres[used]; r = np.array([rng[i][combo[i]] for i in used])
        start = prev if prev is not None else None
        p, rms = solve_ranges(c, r, start)
        if rms > max_residual or all(np.dot(p - [q.x, q.y], look_direction(q)) < 0 for q in poses):
            continue                                    # misfit, or the mirror image behind the radars
        score = rms + missing_penalty * (seen - len(used)) + (jump_weight * math.hypot(*(p - prev)) if prev is not None else 0.0)
        if score < best[0]:
            best = (score, list(combo), p)
    if best[1] is not None:
        return best[1], best[2]
    choice = []
    for q, cs in zip(poses, candidates):
        if not cs:
            choice.append(None); continue
        if prev is None:
            choice.append(min(range(len(cs)), key=lambda j: math.hypot(*cs[j])))
        else:
            w = [to_world(x, y, q) for x, y in cs]
            choice.append(min(range(len(cs)), key=lambda j: math.hypot(float(w[j][0]) - prev[0], float(w[j][1]) - prev[1])))
    return choice, None


def range_gain(poses: list[Pose], at) -> float:
    """How much a range error grows into a position error at point `at` for these radars (the
    geometric dilution): 1 = as good as the ranges, 8 = eight times worse. Explains why two radars 35 cm
    apart cannot trilaterate and two radars metres apart can."""
    at = np.asarray(at, dtype=float)
    rows = []
    for q in poses:
        d = at - np.array([q.x, q.y])
        rows.append(d / max(np.hypot(*d), 1e-6))
    j = np.array(rows)
    try:
        cov = np.linalg.inv(j.T @ j)
    except np.linalg.LinAlgError:
        return float("inf")
    return float(math.sqrt(np.trace(cov)))


def yaw_from_walk(own_x, own_y, world_x, world_y):
    """Yaw correction (deg) that lays a radar's own picture of a walk over the reference radar's
    picture of the same walk: 2-D Kabsch rotation only, for aligning the array before the analysis."""
    s = np.c_[np.asarray(own_x, dtype=float), np.asarray(own_y, dtype=float)]
    d = np.c_[np.asarray(world_x, dtype=float), np.asarray(world_y, dtype=float)]
    ok = ~(np.isnan(s).any(axis=1) | np.isnan(d).any(axis=1))
    s, d = s[ok], d[ok]
    if len(s) < 10:
        return float("nan")
    sc, dc = s - s.mean(axis=0), d - d.mean(axis=0)
    h = sc.T @ dc
    return math.degrees(math.atan2(h[0, 1] - h[1, 0], h[0, 0] + h[1, 1]))
