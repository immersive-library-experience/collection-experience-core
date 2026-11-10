"""OSC output (python-osc) with per-address rate limiting for continuous streams.

Event addresses (/intent/select, /intent/grab, /hand/*/present, /engage/*, /person/*/present)
are always sent; continuous ones (/hand/*/cursor, /hand/*/pinch, /intent/drag, /intent/zoom,
/intent/dwell, /person/*/pos, /engage/lateral|proximity) are throttled to `rate` Hz.

With `coalesce` (the Mid-360 service) some addresses are merged instead and sent by `flush(now)` at
`rate`: '/intent/drag' as 'sum' (du and dv added up, the rest of the last message: nothing of a pan
is lost), '/intent/zoom', '/hand/0/cursor' and '/intent/dwell' as 'last' (zoom is a ratio since its
start, the cursor a position). Before an event goes out, whatever is pending goes first, so the wall
sees the drag before the release and the full dwell ring before the select. A camera at 30 Hz plus a
lidar at 10 Hz would otherwise be 120 UI dispatches a second on the Explorer's drawing thread.
Everything depends on the `now` passed in, never on the wall clock, so a replay sends the same.
`sink(t, addr, args)` sees every message that was really sent (the session recording).
"""
from __future__ import annotations

import logging
import time

from pythonosc.udp_client import SimpleUDPClient

log = logging.getLogger(__name__)

CONTINUOUS_PREFIXES = ("/hand/", "/intent/drag", "/intent/zoom", "/intent/dwell", "/person/",
                       "/engage/lateral", "/engage/proximity", "/sensors/")
EVENT_ADDRESSES = ("/intent/select", "/intent/grab", "/intent/swipe", "/intent/zoom_active",
                   "/engage/state", "/engage/user",
                   # deltas must never be dropped; they are already bounded by the camera fps
                   # (with `coalesce` they are summed instead, see the module notes)
                   "/intent/drag", "/intent/zoom")
MID360_COALESCE = {"/intent/drag": "sum", "/intent/zoom": "last", "/hand/0/cursor": "last", "/intent/dwell": "last"}


class OscOut:
    """`ports` may hold several ports (e.g. 7401 for TD and 7405 for the monitor)."""

    def __init__(self, host: str, ports, rate: float = 60.0, coalesce: dict[str, str] | None = None,
                 sink=None, clients=None) -> None:
        ports = [ports] if isinstance(ports, int) else list(ports)
        self.clients = clients if clients is not None else [SimpleUDPClient(host, p) for p in ports]
        self.min_dt = 1.0 / rate if rate > 0 else 0.0
        self._last: dict[str, float] = {}
        self.coalesce = dict(coalesce or {})
        self.sink = sink
        self._pending: dict[str, list] = {}
        self._last_flush = -1e9
        self.sent = 0
        log.info("OSC → %s:%s (≤ %.0f Hz continuous%s)", host, ",".join(map(str, ports)), rate,
                 ", merged: " + ", ".join(self.coalesce) if self.coalesce else "")

    def _is_event(self, addr: str) -> bool:
        return addr in EVENT_ADDRESSES or addr.endswith("/present") or addr.endswith("/gesture")

    def _emit(self, addr: str, args: list, now: float) -> None:
        for c in self.clients:
            try:
                c.send_message(addr, args)
                self.sent += 1
            except Exception as e:  # noqa: BLE001
                log.warning("osc send failed %s: %s", addr, e)
        if self.sink is not None:
            self.sink(now, addr, args)

    def _merge(self, addr: str, args: list, mode: str) -> None:
        old = self._pending.get(addr)
        if mode == "sum" and old is not None and len(old) >= 2 and len(args) >= 2:
            self._pending[addr] = [old[0] + args[0], old[1] + args[1]] + list(args[2:])
        else:
            self._pending.pop(addr, None)            # 'last': re-insert, so the order of first arrival is kept
            self._pending[addr] = list(args)

    def _flush_pending(self, now: float) -> None:
        pending, self._pending = self._pending, {}
        for addr, args in pending.items():
            self._emit(addr, args, now)
        self._last_flush = now

    def send(self, msgs: list[tuple[str, list]], now: float | None = None) -> None:
        now = time.perf_counter() if now is None else now
        for addr, args in msgs:
            args = [a.item() if hasattr(a, "item") else a for a in args]   # numpy scalars → python
            mode = self.coalesce.get(addr)
            if mode is not None:
                self._merge(addr, args, mode)
                continue
            if self._is_event(addr):
                if self._pending:
                    self._flush_pending(now)            # what came before the event goes before it
            else:
                last = self._last.get(addr, -1e9)
                # half-period tolerance: a 60 fps source passes a 60 Hz cap despite timing jitter
                if now - last < self.min_dt * 0.5:
                    continue
                self._last[addr] = now
            self._emit(addr, args, now)

    def flush(self, now: float) -> None:
        """Sends what was merged, at most at `rate` (call it every pass of the loop)."""
        if self._pending and now - self._last_flush >= self.min_dt * 0.95:
            self._flush_pending(now)
