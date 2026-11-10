"""Engagement model from radar targets: idle → present → engaged (still, in zone) → active (hands).

Also derives the "body position as gesture" fallback values (lateral position → timeline scrub,
distance → zoom level) so the installation is fully usable without any hand tracking.
Emits contract addresses /person/{i}/pos|present, /engage/state|user|lateral|proximity.
"""
from __future__ import annotations

import time
from dataclasses import dataclass, field

from .config import Config
from .ld2450 import Target

Msg = tuple[str, list]

STATES = ("idle", "present", "engaged", "active")


@dataclass
class Engagement:
    cfg: Config
    state: str = "idle"
    user: int = -1                       # index of the locked user in the last target list
    since: float = 0.0
    still_since: float | None = None
    last_present: list[bool] = field(default_factory=lambda: [False, False, False])
    lateral: float = 0.5
    proximity: float = 0.0
    hands_active: bool = False
    _lost_since: float | None = None
    moving_since: float | None = None
    _sent_user: int = -2

    def in_zone(self, t: Target) -> bool:
        c = self.cfg
        return abs(t.x) <= c.zone_x and c.zone_y_min <= t.y <= c.zone_y_max

    def update(self, targets: list, now: float, hands_present: bool = False) -> list[Msg]:
        """`targets` are the three positional radar slots (None = empty)."""
        msgs: list[Msg] = []
        targets = list(targets) + [None] * (3 - len(targets))
        for i in range(3):
            present = targets[i] is not None
            if present != self.last_present[i]:
                msgs.append((f"/person/{i}/present", [1 if present else 0]))
                self.last_present[i] = present
            if present:
                msgs.append((f"/person/{i}/pos", [targets[i].x, targets[i].y]))

        # choose / keep the engaged user: nearest target inside the zone; keep lock ~2 s
        candidates = sorted((t.distance, i) for i, t in enumerate(targets) if t is not None and self.in_zone(t))
        any_target = any(t is not None for t in targets)
        new_state = "idle" if not any_target else "present"
        if candidates:
            _, i = candidates[0]
            cur = targets[self.user] if 0 <= self.user < 3 else None
            if cur is None or not self.in_zone(cur):
                self.user = i
                self.still_since = None
                self.moving_since = None
            tgt = targets[self.user]
            self._lost_since = None
            still = abs(tgt.speed) < 0.25
            if still:
                self.moving_since = None
                self.still_since = self.still_since or now
            else:
                self.moving_since = self.moving_since or now
                if now - self.moving_since >= 0.5:      # hysteresis: one noisy sample doesn't drop us
                    self.still_since = None
            # engaged: standing still for half a second, or simply close to the glass
            close = self.cfg.engage_within > 0 and tgt.y <= self.cfg.engage_within
            if close or (self.still_since and now - self.still_since >= 0.5):
                new_state = "active" if hands_present else "engaged"
            else:
                new_state = "present"
            # fallback controls
            c = self.cfg
            self.lateral = min(max((tgt.x + c.zone_x) / (2 * c.zone_x), 0.0), 1.0)
            self.proximity = min(max(1.0 - (tgt.y - c.zone_y_min) / (c.zone_y_max - c.zone_y_min), 0.0), 1.0)
            msgs.append(("/engage/lateral", [self.lateral]))
            msgs.append(("/engage/proximity", [self.proximity]))
        else:
            if self.user >= 0:
                self._lost_since = self._lost_since or now
                if now - self._lost_since > 2.0:
                    self.user = -1
                    self.still_since = None
        if new_state != self.state:
            self.state = new_state
            self.since = now
            msgs.append(("/engage/state", [new_state]))
        if self.user != self._sent_user:              # lock hand-over / loss is announced on its own
            self._sent_user = self.user
            msgs.append(("/engage/user", [self.user]))
        return msgs
