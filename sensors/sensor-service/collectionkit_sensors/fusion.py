"""Camera+radar fusion: radar range (stable, 10 Hz) + camera bearing (precise, 30-60 Hz) →
fused person positions that update at camera rate.

Association: each camera person is matched to the nearest radar slot by bearing (gate default
20°, greedy nearest-first). A matched slot takes the camera bearing and the radar range; an
unmatched radar slot falls back to the polar-smoothed radar position; a camera person without
any radar target has no range and is ignored. Slot identity stays the radar slot, so
engagement's lock keeps working unchanged.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from .filters import OneEuro
from .ld2450 import Target
from .pose import PersonObs
from .radar_filter import PolarSmoother


@dataclass
class FusionStats:
    matched: int = 0
    radar_only: int = 0
    camera_only: int = 0


class PersonFusion:
    def __init__(self, gate_deg: float = 20.0, bearing_offset_deg: float = 0.0,
                 range_cutoff: float = 1.5, cam_bearing_cutoff: float = 3.0) -> None:
        self.gate = math.radians(gate_deg)
        self.offset = math.radians(bearing_offset_deg)   # camera-vs-radar mounting misalignment
        self.smoother = PolarSmoother()                   # fallback for unmatched radar slots
        self._range_f: dict[int, OneEuro] = {}
        self._range_cutoff = range_cutoff
        self._cam_f: dict[int, OneEuro] = {}
        self._cam_cutoff = cam_bearing_cutoff             # light: camera is already steady
        self.stats = FusionStats()

    def fuse(self, slots: list, persons: list[PersonObs], t: float) -> list:
        """slots: 3 positional radar slots (Target|None). persons: camera observations.
        Returns 3 fused slots (Target|None)."""
        self.stats = FusionStats()
        fused: list = [None, None, None]
        smoothed = self.smoother.apply(slots, t)

        # radar slot bearings (raw — the wobble is inside the gate)
        radar_brg = {i: math.atan2(s.x, s.y) for i, s in enumerate(slots) if s is not None}
        used: set[int] = set()
        # one person + one radar target: it can only be the same person — match unconditionally,
        # so a walked-off radar bearing cannot break the pairing exactly when it matters most
        single = len(persons) == 1 and len(radar_brg) == 1
        pairs = sorted((abs((p.bearing + self.offset) - b), i, p)
                       for p in persons for i, b in radar_brg.items())
        for d, i, p in pairs:
            if i in used or (d > self.gate and not single):
                continue
            used.add(i)
            rng_raw = math.hypot(slots[i].x, slots[i].y)
            fr = self._range_f.setdefault(i, OneEuro(self._range_cutoff, 0.1))
            fb = self._cam_f.setdefault(i, OneEuro(self._cam_cutoff, 0.5))
            rng = fr(rng_raw, t)
            brg = fb(p.bearing + self.offset, t)
            fused[i] = Target(rng * math.sin(brg), rng * math.cos(brg),
                              slots[i].speed, slots[i].resolution)
            self.stats.matched += 1
        for i, s in enumerate(slots):
            if s is not None and i not in used:
                fused[i] = smoothed[i]
                self.stats.radar_only += 1
                self._range_f.pop(i, None)
                self._cam_f.pop(i, None)
        self.stats.camera_only = max(0, len(persons) - self.stats.matched)
        return fused
