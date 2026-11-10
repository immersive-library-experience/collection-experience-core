"""Polar smoothing for LD2450 targets.

The module's range is precise (FMCW range bins) but its bearing comes from phase comparison over
only three RX antennas, so it wobbles — more so through glass. Smoothing in polar coordinates lets
us damp the bearing hard while keeping the range responsive; smoothing x/y directly would blur both.
"""
from __future__ import annotations

import math

from .filters import OneEuro
from .ld2450 import Target


class PolarSmoother:
    """One-Euro filters per radar slot on (range, bearing). Bearing gets a lower cutoff (heavier
    smoothing) than range. A slot that disappears is reset after `reset_after` seconds so a new
    person does not inherit the old filter state."""

    def __init__(self, range_cutoff: float = 1.5, bearing_cutoff: float = 1.0, beta: float = 0.3,
                 reset_after: float = 1.0) -> None:
        # bearing_cutoff: lower = calmer when still (0.4 very calm, 1.5 lively);
        # beta: higher = less lag when moving (One-Euro speed coefficient; 0.3 = a walking person
        # at 10 Hz passes almost unfiltered while the jitter of a standing person is still damped)
        self.range_cutoff, self.bearing_cutoff, self.beta = range_cutoff, bearing_cutoff, beta
        self.reset_after = reset_after
        self._f: dict[int, tuple[OneEuro, OneEuro]] = {}
        self._last_seen: dict[int, float] = {}

    def set_params(self, bearing_cutoff: float | None = None, beta: float | None = None) -> None:
        """Change parameters live (filters are recreated on next use)."""
        if bearing_cutoff is not None:
            self.bearing_cutoff = max(0.05, bearing_cutoff)
        if beta is not None:
            self.beta = max(0.0, beta)
        self._f.clear()

    def _filters(self, slot: int, t: float) -> tuple[OneEuro, OneEuro]:
        if slot not in self._f or t - self._last_seen.get(slot, -1e9) > self.reset_after:
            self._f[slot] = (OneEuro(self.range_cutoff, self.beta), OneEuro(self.bearing_cutoff, self.beta))
        self._last_seen[slot] = t
        return self._f[slot]

    def apply(self, slots: list, t: float) -> list:
        out: list = []
        for i, tg in enumerate(slots):
            if tg is None:
                out.append(None)
                continue
            fr, fb = self._filters(i, t)
            rng = math.hypot(tg.x, tg.y)
            brg = math.atan2(tg.x, tg.y)            # 0 = straight ahead, + = sensor's right
            r2 = fr(rng, t)
            b2 = fb(brg, t)
            out.append(Target(r2 * math.sin(b2), r2 * math.cos(b2), tg.speed, tg.resolution))
        return out
