"""Simulated radars: people in a floor plan instead of LD2450s on serial ports, for demos and tests.

The simulator sits where the hardware sits and nowhere else: every configured radar gets a
`SimReader` with the same `latest()` as `LD2450Reader`, which reports the simulated people as
targets in that radar's own frame, at the LD2450's frame rate, with its range and bearing noise.
Everything after that is the real service: the range array, the engagement, the OSC contract, the
live view, the telemetry. So what the Explorer sees in a demo is what it sees with radars.

People come from three places, all at once if you like:
- the control page (http://localhost:7411/sim): ONE person you drag by hand, a switch for
  present/absent, and a band just in front of the glass where the simulation hands over from
  radar presence to lidar touch: inside the band the service also sends `/pointer/down|move|up`
  at the person's place along the screen (u = the same 0..1 as /engage/lateral, v from a slider),
  as the lidar touch service would. The page has a radar side and a lidar side, each with its own
  switch. Radar: `sim` (drag the person), `real` (the real radar service drives the Explorer; its
  persons are read from its live view, http://127.0.0.1:7411/state, and drawn) or `off` (nobody,
  no radar messages). Lidar: `sim` (drag a finger on the screen panel, or the person in the band)
  or `real` (the real lidar service sends to the Explorer itself; its touches are read from
  http://localhost:7410/state.json and drawn on the screen panel);
- a scenario (built-in `passerby`, `stop`, `approach`, `two`, or a JSON file) that plays and loops;
- code (`World.set_persons`), which is what the tests do.

Scenario file: {"loop": true, "persons": [{"name": "A", "path": [[t, x, y], ...]}]} with t in
seconds and x, y in metres in the OUTPUT frame: x 0 = midway between the radars, y = distance from
the radar line, as `/person/{i}/pos` reports it. A person exists from the first t to the last and
moves in straight lines between the points.
"""
from __future__ import annotations

import json
import math
import random
import threading
import time
import urllib.request
from dataclasses import dataclass, field
from pathlib import Path

from .ld2450 import Target
from .radar_array import Pose, to_world

FPS = 11.0                  # LD2450 frames per second (measured 11.2)
FIELD_DEG = 60.0            # half field of view of the LD2450
RANGE_SD = 0.025            # m, range noise at noise 1.0
BEARING_SD_DEG = 2.0        # degrees, bearing noise at noise 1.0
DROPOUT = 0.02              # share of frames in which a target is missing
MAX_TARGETS = 3

SCENARIOS: dict[str, dict] = {
    "passerby": {"loop": True, "persons": [{"name": "A", "path": [[0.0, -3.0, 1.8], [6.0, 3.5, 1.8]]}]},
    "stop": {"loop": True, "persons": [{"name": "A", "path": [[0.0, -3.0, 1.8], [3.0, 0.2, 1.6], [7.0, 0.2, 1.6], [10.0, 3.5, 1.8]]}]},
    "approach": {"loop": True, "persons": [{"name": "A", "path": [[0.0, 0.0, 2.4], [1.0, 0.0, 2.4], [4.0, 0.1, 0.8], [8.0, 0.1, 0.8], [11.0, 0.0, 2.4], [12.0, 0.0, 2.4]]}]},
    "two": {"loop": True, "persons": [
        {"name": "A", "path": [[0.0, -3.0, 1.9], [3.0, -0.4, 1.7], [9.0, -0.4, 1.7], [12.0, 3.5, 1.9]]},
        {"name": "B", "path": [[2.0, 3.5, 2.2], [5.0, 0.7, 2.0], [8.0, 0.7, 1.4], [11.0, -3.0, 2.2]]}]},
}


def to_local(wx: float, wy: float, pose: Pose) -> tuple[float, float]:
    """The floor plan seen from a radar: the inverse of radar_array.to_world."""
    a = math.radians(pose.yaw_deg)
    dx, dy = wx - pose.x, wy - pose.y
    return dx * math.cos(a) + dy * math.sin(a), -dx * math.sin(a) + dy * math.cos(a)


@dataclass
class Person:
    name: str
    x: float                      # floor plan (radar A at 0,0), metres
    y: float
    vx: float = 0.0               # m/s
    vy: float = 0.0
    moved: float = 0.0            # when the position was last set (manual persons)


@dataclass
class Scenario:
    loop: bool
    persons: list[dict]           # {"name", "path": [[t, x, y], ...]} in the output frame
    started: float = 0.0

    @property
    def length(self) -> float:
        return max((p["path"][-1][0] for p in self.persons if p["path"]), default=0.0)

    def at(self, now: float) -> list[tuple[str, float, float, float, float]]:
        """(name, x, y, vx, vy) in the output frame for every person that exists at `now`."""
        t = now - self.started
        if self.loop and self.length > 0:
            t = t % (self.length + 1.5)          # a pause before the next round
        out = []
        for p in self.persons:
            path = p["path"]
            if len(path) < 2 or t < path[0][0] or t > path[-1][0]:
                continue
            for (t0, x0, y0), (t1, x1, y1) in zip(path, path[1:]):
                if t0 <= t <= t1:
                    dt = max(t1 - t0, 1e-6)
                    u = (t - t0) / dt
                    out.append((p["name"], x0 + (x1 - x0) * u, y0 + (y1 - y0) * u, (x1 - x0) / dt, (y1 - y0) / dt))
                    break
        return out


def load_scenario(spec: str) -> Scenario:
    """A built-in name or a JSON file."""
    if spec in SCENARIOS:
        data = SCENARIOS[spec]
    else:
        path = Path(spec)
        if not path.exists():
            raise ValueError(f"unknown scenario {spec!r}: one of {', '.join(SCENARIOS)} or a JSON file")
        data = json.loads(path.read_text(encoding="utf-8"))
    persons = [{"name": str(p.get("name", i)), "path": [[float(t), float(x), float(y)] for t, x, y in p["path"]]}
               for i, p in enumerate(data.get("persons", []))]
    return Scenario(bool(data.get("loop", True)), persons)


class World:
    """The simulated people, and the radars that look at them."""

    def __init__(self, poses: list[Pose], origin=(0.0, 0.0), noise: float = 1.0, clock=None, seed: int | None = None,
                 zone: tuple[float, float, float] = (1.2, 0.3, 2.5)) -> None:
        self.poses = list(poses)
        self.origin = (float(origin[0]), float(origin[1]))
        self.noise = noise
        self.noise_on = noise if noise > 0 else 1.0    # the level the noise button switches back to
        self.zone = zone                      # half-width, y-min, y-max of the engagement zone (output frame)
        # the touch band: from the glass (the radar line, y = 0) to band_m in front of it
        self.band_m = 0.3
        self.touch_v = 0.6                    # where on the screen (0 top .. 1 bottom) the finger lands
        self.pointer_down = False
        self.pointer_id = 0
        self.pointer_u = 0.5
        self._last_move = 0.0
        # radar: sim = the person drives the radars; real = the real radar service does, we only watch;
        # off = nobody, no radar messages. lidar: sim = the finger (or the band); real = the real service
        self.radar_mode = "sim"
        self.lidar_mode = "sim"
        self.finger: tuple[float, float] | None = None       # (u, v) on the screen panel, None = lifted
        self._finger_was_down = False
        self.radar_url = "http://127.0.0.1:7411/state"
        self.lidar_url = "http://localhost:7410/state.json"
        self.radar_fetch = None               # tests inject functions; None = urllib
        self.lidar_fetch = None
        self.real_radar: dict = {"ok": False, "error": "not polled"}
        self.real_lidar: dict = {"ok": False, "error": "not polled"}
        self._pollers: dict[str, threading.Thread] = {}
        self.radar_switched = False           # the service resets its engagement once after a radar-mode change
        self.clock = clock or time.perf_counter
        self.rng = random.Random(seed)
        self.lock = threading.Lock()
        self.manual: dict[str, Person] = {}
        self.scenario: Scenario | None = None
        self.scenario_name = ""
        self.paused = False
        self._pause_t = 0.0
        self.readers: dict[str, SimReader] = {}

    # ---- what the UI and the tests set ------------------------------------------------------
    def set_persons(self, persons: list[dict], now: float | None = None) -> None:
        """Replace the manual people: [{"name", "x", "y"}] in the floor plan. The velocity comes
        from the move since the last call, and dies away when a person is not moved for a while."""
        now = self.clock() if now is None else now
        with self.lock:
            new = {}
            for p in persons:
                name, x, y = str(p["name"]), float(p["x"]), float(p["y"])
                old = self.manual.get(name)
                if old is not None and now - old.moved > 1e-3:
                    dt = min(now - old.moved, 0.5)
                    vx, vy = (x - old.x) / dt, (y - old.y) / dt
                else:
                    vx, vy = 0.0, 0.0
                new[name] = Person(name, x, y, vx, vy, now)
            self.manual = new

    def set_control(self, present: bool, x: float, y: float, v: float | None = None, band: float | None = None,
                    now: float | None = None) -> None:
        """The control page: the one person by hand (floor plan), or nobody."""
        if v is not None:
            self.touch_v = min(max(float(v), 0.0), 1.0)
        if band is not None:
            self.band_m = max(float(band), 0.0)
        self.set_persons([{"name": "p", "x": x, "y": y}] if present else [], now)

    def in_band(self, p: Person) -> bool:
        return 0.0 <= p.y - self.origin[1] <= self.band_m

    # ---- modes ------------------------------------------------------------------------------
    def set_modes(self, radar: str | None = None, lidar: str | None = None) -> None:
        if radar is not None:
            if radar not in ("sim", "real", "off"):
                raise ValueError(f"radar mode {radar!r}: sim, real or off")
            if radar != self.radar_mode:
                self.radar_switched = True
            self.radar_mode = radar
        if lidar is not None:
            if lidar not in ("sim", "real"):
                raise ValueError(f"lidar mode {lidar!r}: sim or real")
            self.lidar_mode = lidar
        for name, active in (("radar", self.radar_mode == "real"), ("lidar", self.lidar_mode == "real")):
            th = self._pollers.get(name)
            if active and (th is None or not th.is_alive()):
                th = threading.Thread(target=self._poll, args=(name,), daemon=True, name=f"sim-{name}")
                self._pollers[name] = th
                th.start()

    def set_finger(self, u: float | None, v: float | None = None) -> None:
        """The lidar simulation's finger on the screen panel: (u, v) or None for lifted."""
        self.finger = None if u is None else (min(max(float(u), 0.0), 1.0), min(max(float(v if v is not None else self.touch_v), 0.0), 1.0))

    def _fetch(self, name: str) -> dict:
        fetch = self.radar_fetch if name == "radar" else self.lidar_fetch
        if fetch is not None:
            return fetch()
        with urllib.request.urlopen(self.radar_url if name == "radar" else self.lidar_url, timeout=0.5) as r:
            return json.loads(r.read())

    def read_real_lidar(self) -> dict:
        """The real lidar service's state: its status and the pointers it holds on the screen."""
        data = self._fetch("lidar")
        st = data.get("status", {})
        tracks = [{"id": t.get("id"), "u": t.get("u"), "v": t.get("v"), "confirmed": bool(t.get("confirmed")), "surface": t.get("surface", "")}
                  for t in data.get("tracks", []) if not t.get("stuck")]
        return {"ok": True, "state": st.get("state", ""), "port": st.get("port", ""), "device": st.get("device", ""),
                "rateHz": round(float(data.get("rateHz", 0.0)), 1), "tracks": tracks}

    def read_real_radar(self) -> dict:
        """The real radar service's state: who it sees where (floor plan), and its engagement."""
        data = self._fetch("radar")
        return {"ok": True, "state": data.get("state", ""), "user": data.get("user", -1),
                "lateral": data.get("lateral", 0.5), "proximity": data.get("proximity", 0.0),
                "persons": [{"slot": p.get("slot"), "x": p.get("x"), "y": p.get("y")} for p in data.get("persons", [])],
                "radars": [{"name": r.get("name"), "alive": bool(r.get("alive")), "port": r.get("port")} for r in data.get("radars", [])],
                "install": data.get("install", "")}

    def _poll(self, name: str) -> None:
        while (self.radar_mode if name == "radar" else self.lidar_mode) == "real":
            try:
                result = self.read_real_radar() if name == "radar" else self.read_real_lidar()
            except Exception as e:  # noqa: BLE001
                url = self.radar_url if name == "radar" else self.lidar_url
                result = {"ok": False, "error": f"{url}: {e}"}
            if name == "radar":
                self.real_radar = result
            else:
                self.real_lidar = result
            time.sleep(0.1)

    def pointer_messages(self, now: float) -> list:
        """The lidar's part of the contract, only while the lidar side simulates: a finger dragged on
        the screen panel (down when it lands, a move every 0.1 s, up when it lifts), else a manual
        person in the band (u follows the place along the screen like /engage/lateral, v from the
        slider). The consumer treats 0.5 s of silence as an up, hence the steady moves."""
        if self.lidar_mode != "sim":
            if self.pointer_down:                       # the real lidar takes over: let go first
                self.pointer_down = False
                return [("/pointer/up", [self.pointer_id, self.pointer_u, self.touch_v])]
            return []
        u = v = None
        if self.finger is not None:
            u, v = self.finger
        else:
            p = next((q for q in self.persons_at(now) if q.name == "p"), None)
            if p is not None and self.in_band(p):
                half = self.zone[0]
                u, v = min(max((p.x - self.origin[0] + half) / (2 * half), 0.0), 1.0), self.touch_v
        msgs: list = []
        if u is not None:
            self.pointer_u = u
            if not self.pointer_down:
                self.pointer_down, self.pointer_id = True, self.pointer_id + 1
                self._last_move = now
                msgs.append(("/pointer/down", [self.pointer_id, u, v]))
            elif now - self._last_move >= 0.095:     # ten a second (a little under: 0.1 s steps must not skip)
                self._last_move = now
                msgs.append(("/pointer/move", [self.pointer_id, u, v]))
        elif self.pointer_down:
            self.pointer_down = False
            msgs.append(("/pointer/up", [self.pointer_id, self.pointer_u, self.touch_v]))
        return msgs

    def play(self, spec: str | None, now: float | None = None) -> None:
        """Start a scenario (None = stop the scenario, manual people stay)."""
        now = self.clock() if now is None else now
        with self.lock:
            if spec:
                self.scenario = load_scenario(spec)
                self.scenario.started = now
                self.scenario_name = spec
            else:
                self.scenario, self.scenario_name = None, ""

    def pause(self, on: bool, now: float | None = None) -> None:
        now = self.clock() if now is None else now
        with self.lock:
            if on and not self.paused:
                self.paused, self._pause_t = True, now
            elif not on and self.paused:
                self.paused = False
                if self.scenario:
                    self.scenario.started += now - self._pause_t

    # ---- what the radars see ----------------------------------------------------------------
    def persons_at(self, now: float) -> list[Person]:
        """Everyone in the floor plan at `now`: the scenario's people plus the manual ones."""
        with self.lock:
            out = []
            if self.radar_mode != "sim":
                return out
            if self.scenario:
                t = self._pause_t if self.paused else now
                ox, oy = self.origin
                for name, x, y, vx, vy in self.scenario.at(t):
                    out.append(Person("s:" + name, x + ox, y + oy, vx, vy, t))
            for p in self.manual.values():
                still = now - p.moved > 0.3
                out.append(Person(p.name, p.x, p.y, 0.0 if still else p.vx, 0.0 if still else p.vy, p.moved))
            return out

    def targets_for(self, pose: Pose, now: float) -> list:
        """Three LD2450 slots for this radar: the nearest people in its field of view, with the
        LD2450's noise and an occasional dropout. Speed = radial, + = moving away."""
        seen = []
        for p in self.persons_at(now):
            lx, ly = to_local(p.x, p.y, pose)
            r = math.hypot(lx, ly)
            if r < 0.05 or ly <= 0.0 or abs(math.degrees(math.atan2(lx, ly))) > FIELD_DEG:   # a person at the glass is still seen
                continue
            los = (lx / r, ly / r)
            a = math.radians(pose.yaw_deg)
            vlx, vly = p.vx * math.cos(a) + p.vy * math.sin(a), -p.vx * math.sin(a) + p.vy * math.cos(a)
            radial = vlx * los[0] + vly * los[1]
            seen.append((r, lx, ly, radial))
        seen.sort()
        slots: list = [None, None, None]
        for i, (r, lx, ly, radial) in enumerate(seen[:MAX_TARGETS]):
            if self.noise > 0 and self.rng.random() < DROPOUT:
                continue
            rn = r + self.rng.gauss(0.0, RANGE_SD * self.noise)
            bearing = math.atan2(lx, ly) + math.radians(self.rng.gauss(0.0, BEARING_SD_DEG * self.noise))
            slots[i] = Target(rn * math.sin(bearing), rn * math.cos(bearing), radial, 0)
        return slots

    # ---- the readers the service opens ------------------------------------------------------
    def port_of(self, pose: Pose) -> str:
        return f"sim:{pose.name}"

    def reader(self, port: str, baud: int = 0):
        """`open_reader` for RadarLink: the port names the radar ("sim:links")."""
        name = port.partition(":")[2]
        pose = next((q for q in self.poses if q.name == name), None)
        if pose is None:
            raise ValueError(f"no simulated radar named {name!r}")
        r = SimReader(self, pose)
        self.readers[port] = r
        return r

    def set_noise(self, on: bool) -> None:
        """The radar noise (range, bearing, dropout) on or off; on = the level given at start, or the LD2450's."""
        self.noise = self.noise_on if on else 0.0

    def snapshot(self, now: float | None = None) -> dict:
        now = self.clock() if now is None else now
        persons = self.persons_at(now)
        manual = next((q for q in persons if q.name == "p"), None)
        return {"scenario": self.scenario_name, "scenarios": list(SCENARIOS), "paused": self.paused, "noise": self.noise,
                "persons": [{"name": p.name, "x": round(p.x, 3), "y": round(p.y, 3), "manual": not p.name.startswith("s:")}
                            for p in persons],
                "band": self.band_m, "touchV": self.touch_v,
                "radar": {"mode": self.radar_mode, "real": self.real_radar if self.radar_mode == "real" else None},
                "lidar": {"mode": self.lidar_mode, "finger": self.finger, "real": self.real_lidar if self.lidar_mode == "real" else None},
                "pointer": {"down": self.pointer_down, "id": self.pointer_id, "u": round(self.pointer_u, 3), "v": self.touch_v},
                "control": None if manual is None else {"x": round(manual.x, 3), "y": round(manual.y, 3), "inBand": self.in_band(manual)}}


class SimReader:
    """Stands in for an LD2450Reader: a new frame every 1/FPS s, stamped with the world's clock."""

    def __init__(self, world: World, pose: Pose) -> None:
        self.world, self.pose = world, pose
        self.t0 = world.clock()
        self.n = 0
        self.ts = self.t0
        self.slots: list = [None, None, None]
        self.closed = False

    def latest(self) -> tuple[list, float, int]:
        now = self.world.clock()
        frame = int((now - self.t0) * FPS)
        if frame > self.n and not self.closed:
            self.n = frame
            self.ts = now
            self.slots = self.world.targets_for(self.pose, now)
        return self.slots, self.ts, self.n

    def mac_address(self) -> str:
        return f"sim:{self.pose.name}"

    def close(self) -> None:
        self.closed = True
