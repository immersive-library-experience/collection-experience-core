"""Two LD2450 radars side by side: the geometry and the statistics of the pair experiment.

World frame: origin midway between the two radars, x to the right and y away from them as seen from
behind the radars (the LD2450's own convention). Radar A sits at x = -baseline/2, radar B at
+baseline/2, both looking along +y. Pure functions on numpy arrays, so the tools and the tests share
them.
"""
from __future__ import annotations

import math

import numpy as np


def to_world(x, y, offset_x: float, yaw_deg: float = 0.0):
    """A radar's own (x, y) in the world frame: rotated by its yaw, shifted to where it sits."""
    a = math.radians(yaw_deg)
    x, y = np.asarray(x, dtype=float), np.asarray(y, dtype=float)
    return x * math.cos(a) - y * math.sin(a) + offset_x, x * math.sin(a) + y * math.cos(a)


def trilaterate(range_a, range_b, baseline: float):
    """Position from the two ranges alone. With a short baseline this magnifies range noise by about
    range / baseline, so at 35 cm it is a check on the idea, not a candidate; it becomes interesting
    when the radars stand metres apart. NaN where the ranges cannot meet."""
    ra, rb = np.asarray(range_a, dtype=float), np.asarray(range_b, dtype=float)
    x = (ra ** 2 - rb ** 2) / (2.0 * baseline)
    y2 = ra ** 2 - (x + baseline / 2.0) ** 2
    y = np.sqrt(np.where(y2 >= 0, y2, np.nan))
    return np.where(np.isnan(y), np.nan, x), y


def rigid_fit(src_xy, dst_xy):
    """Rotation (deg) and shift that lay src over dst in the least-squares sense (2-D Kabsch), and the
    rms that remains: how B's picture of the room differs from A's."""
    s, d = np.asarray(src_xy, dtype=float), np.asarray(dst_xy, dtype=float)
    ok = ~(np.isnan(s).any(axis=1) | np.isnan(d).any(axis=1))
    s, d = s[ok], d[ok]
    if len(s) < 3:
        return 0.0, 0.0, 0.0, float("nan")
    sc, dc = s.mean(axis=0), d.mean(axis=0)
    h = (s - sc).T @ (d - dc)
    ang = math.atan2(h[0, 1] - h[1, 0], h[0, 0] + h[1, 1])
    r = np.array([[math.cos(ang), -math.sin(ang)], [math.sin(ang), math.cos(ang)]])
    t = dc - r @ sc
    res = (r @ s.T).T + t - d
    return math.degrees(ang), float(t[0]), float(t[1]), float(np.sqrt((res ** 2).sum(axis=1).mean()))


def resample(t, v, grid, max_gap: float = 0.35):
    """v(t) on a common time grid; NaN where the nearest real sample is further than max_gap away, so a
    radar that lost its target does not get a made-up position."""
    t, v, grid = np.asarray(t, dtype=float), np.asarray(v, dtype=float), np.asarray(grid, dtype=float)
    if len(t) < 2:
        return np.full(len(grid), np.nan)
    out = np.interp(grid, t, v)
    idx = np.clip(np.searchsorted(t, grid), 1, len(t) - 1)
    nearest = np.minimum(np.abs(grid - t[idx - 1]), np.abs(t[idx] - grid))
    out[nearest > max_gap] = np.nan
    return out


def block_means(t, v, block_s: float = 1.0):
    """Means over consecutive blocks of block_s seconds: what is left of v once the fast noise is gone."""
    t, v = np.asarray(t, dtype=float), np.asarray(v, dtype=float)
    ok = ~np.isnan(v)
    t, v = t[ok], v[ok]
    if len(t) == 0:
        return np.array([])
    k = np.floor((t - t[0]) / block_s).astype(int)
    return np.array([v[k == i].mean() for i in np.unique(k) if (k == i).sum() >= 3])


def describe(t, v) -> dict:
    """Noise and drift of one coordinate while the person stands still: `std` is everything, `wander` the
    slow part (spread of the 1-second means: this is the drift you see on screen), `fast` what averaging
    over a second removes, `p2p` the full excursion, `present` the share of samples with a target."""
    v = np.asarray(v, dtype=float)
    ok = ~np.isnan(v)
    if ok.sum() < 5:
        return {"n": int(ok.sum()), "present": float(ok.mean()) if len(v) else 0.0,
                "mean": float("nan"), "std": float("nan"), "wander": float("nan"), "fast": float("nan"), "p2p": float("nan")}
    bm = block_means(t, v)
    std = float(np.nanstd(v))
    wander = float(bm.std()) if len(bm) >= 3 else float("nan")
    fast = math.sqrt(max(std ** 2 - wander ** 2, 0.0)) if not math.isnan(wander) else float("nan")
    return {"n": int(ok.sum()), "present": float(ok.mean()), "mean": float(np.nanmean(v)), "std": std,
            "wander": wander, "fast": fast, "p2p": float(np.nanmax(v) - np.nanmin(v))}


def correlation(a, b) -> float:
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    ok = ~(np.isnan(a) | np.isnan(b))
    if ok.sum() < 10 or a[ok].std() == 0 or b[ok].std() == 0:
        return float("nan")
    return float(np.corrcoef(a[ok], b[ok])[0, 1])


def fuse_mean(a, b):
    """Plain average; where only one radar has a target, that one."""
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    return np.where(np.isnan(a), b, np.where(np.isnan(b), a, (a + b) / 2.0))


def fuse_weighted(a, b, var_a: float, var_b: float):
    """Inverse-variance weights: the better radar counts for more."""
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    if not (var_a > 0 and var_b > 0):
        return fuse_mean(a, b)
    wa, wb = 1.0 / var_a, 1.0 / var_b
    both = (wa * a + wb * b) / (wa + wb)
    return np.where(np.isnan(a), b, np.where(np.isnan(b), a, both))


def expected_gain(rho: float) -> float:
    """Factor by which averaging two equally noisy radars shrinks the spread, given how strongly their
    errors move together: 0.71 for independent errors, 1.0 (nothing gained) when they are identical."""
    return math.sqrt(max((1.0 + rho) / 2.0, 0.0))
