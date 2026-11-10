"""Radar presence service: two or more LD2450s -> who stands where -> OSC for the Explorer and TD.

    python -m collectionkit_sensors.radar_service --profile profiles/beeldengeluid
    python -m collectionkit_sensors.radar_service --list          # which radar (ID) hangs on which COM port

The radar counterpart of src/CollectionKit.Lidar: its own process beside the Explorer, started by
the kiosk watchdog when the profile has a `radar.<installation>.json`; which installation this
machine is stands in `<profile>/active.install`, resolved by the same rules as the lidar (named on
the command line > active.install > the only one > etalage with a warning).

Radars are found by their own ID (the module's MAC), not by COM number: Windows hands out a new
number per USB port and after every re-plug. A radar that goes silent is looked up again by its ID
and reopened; the others keep working (one radar alone still gives presence, with its poor bearing).

Position comes from the ranges only (range_array.py); the output is the sensor-service contract
(src/Renderers.TD/contract.md §2a): /person/{i}/pos|present, /engage/state|user|lateral|proximity,
/sensors/heartbeat. Health goes where the lidar's goes: a heartbeat row every 60 s and a
`sensor_dead` alarm per episode in the telemetry folder (docs/monitoring-contract.md). A live view
at http://localhost:7411/ shows every radar's targets, their range arcs and the people found.
"""
from __future__ import annotations

import argparse
import urllib.parse
import json
import logging
import math
import sys
import threading
import time
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path

from .config import Config
from .engagement import Engagement
from .osc_out import OscOut
from .radar_sim import SCENARIOS
from .radar_array import Pose, to_world
from .range_array import RangeArray

log = logging.getLogger("radar")

RESERVED = {"mask", "reference"}


# ---- configuration --------------------------------------------------------------------------
@dataclass
class RadarSpec:
    name: str
    id: str | None                  # MAC, 'ec:e6:89:71:5b:c1'; None = go by port
    port: str | None                # fallback (and a hint: tried first)
    x: float
    y: float


@dataclass
class RadarConfig:
    radars: list[RadarSpec]
    baud: int = 256000
    zone: tuple[float, float, float] = (1.2, 0.3, 2.0)     # half-width, y-min, y-max (m), centred between the radars
    engage_within: float = 1.0            # closer than this to the glass = engaged at once (0 = only by standing still)
    osc: list[tuple[str, int]] = field(default_factory=lambda: [("127.0.0.1", 7401)])
    view_port: int = 7411
    telemetry: str = ""
    instance: str = "radar"
    max_range: float = 8.0
    smooth_cutoff: float = 1.5            # One-Euro per person (Hz): lower = calmer standing still
    smooth_beta: float = 0.3              # higher = less lag when walking


def _norm_mac(s: str | None) -> str | None:
    if not s:
        return None
    h = "".join(c for c in s.lower() if c in "0123456789abcdef")
    return ":".join(h[i:i + 2] for i in range(0, 12, 2)) if len(h) == 12 else None


def parse_config(data: dict) -> RadarConfig:
    radars = []
    for i, r in enumerate(data.get("radars", [])):
        radars.append(RadarSpec(str(r.get("name", chr(65 + i))), _norm_mac(r.get("id")), r.get("port") or None,
                                float(r.get("x", 0.0)), float(r.get("y", 0.0))))
    if len(radars) < 2:
        raise ValueError("radar config: at least two radars (\"radars\": [{\"id\", \"x\", \"y\"}, ...])")
    if any(r.id is None and r.port is None for r in radars):
        raise ValueError("radar config: every radar needs an \"id\" (its MAC, see --list) or a \"port\"")
    z = data.get("zone", {})
    sm = data.get("smoothing", {})
    osc = data.get("osc", "127.0.0.1:7401")
    targets = []
    for part in (osc if isinstance(osc, list) else [osc]):
        host, _, port = str(part).rpartition(":")
        targets.append((host or "127.0.0.1", int(port)))
    return RadarConfig(radars=radars, baud=int(data.get("baud", 256000)),
                       zone=(float(z.get("halfWidth", 1.2)), float(z.get("yMin", 0.3)), float(z.get("yMax", 2.0))),
                       engage_within=float(z.get("engageWithin", 1.0)),
                       osc=targets, view_port=int(data.get("view", {}).get("port", 7411)),
                       telemetry=str(data.get("telemetry", "")), instance=str(data.get("instance", "radar")),
                       max_range=float(data.get("maxRange", 8.0)),
                       smooth_cutoff=float(sm.get("minCutoff", 1.5)), smooth_beta=float(sm.get("beta", 0.3)))


def install_name(file: Path, prefix: str = "radar") -> str | None:
    """'radar.42.json' -> '42'; anything else -> None. `prefix` = mid360 for the Mid-360's configs."""
    n = file.name
    head = prefix.lower() + "."
    if not (n.lower().startswith(head) and n.lower().endswith(".json")) or len(n) <= len(head) + 5:
        return None
    mid = n[len(head):-5]
    if mid and all(c.isalnum() or c in "-_" for c in mid) and mid.lower() not in RESERVED:
        return mid
    return None


def resolve_install(profile: Path, asked: str | None, prefix: str = "radar") -> tuple[str, Path, str, str | None]:
    """(name, path, why, warning) by the lidar's rules; raises ValueError with the reason otherwise."""
    names = sorted(filter(None, (install_name(f, prefix) for f in profile.glob(f"{prefix}.*.json")))) if profile.is_dir() else []
    listed = ", ".join(names) or "none"
    find = {n.lower(): n for n in names}
    marker = profile / "active.install"
    marked = None
    if marker.exists():
        try:
            marked = next((l.strip() for l in marker.read_text(encoding="utf-8-sig").splitlines()   # set-install.ps1 writes a BOM
                           if l.strip() and not l.strip().startswith("#")), None)
        except OSError:
            marked = None
    path = lambda n: profile / f"{prefix}.{n}.json"   # noqa: E731
    if asked:
        if asked.lower() in find:
            return find[asked.lower()], path(find[asked.lower()]), "named on the command line", None
        raise ValueError(f"there is no {prefix}.{asked}.json in {profile} (installations here: {listed})")
    if marked:
        if marked.lower() in find:
            return find[marked.lower()], path(find[marked.lower()]), "active.install says so", None
        raise ValueError(f'{marker} says "{marked}" but there is no {prefix}.{marked}.json (installations here: {listed})')
    if not names:
        raise ValueError(f"no {prefix}.<installation>.json in {profile}")
    if len(names) == 1:
        return names[0], path(names[0]), "the only installation of this profile", None
    if "etalage" in find:
        return (find["etalage"], path(find["etalage"]), "no active.install on this machine",
                f"this machine does not say which installation it is: taking etalage. Write the name ({listed}) in {marker}")
    raise ValueError(f"this machine does not say which installation it is: write one of {listed} in {marker}")


# ---- finding the radars ---------------------------------------------------------------------
def candidate_ports() -> list[str]:
    from serial.tools import list_ports
    return sorted(p.device for p in list_ports.comports() if "CH340" in (p.description or "") or "CH340" in (p.hwid or ""))


def identify(port: str, baud: int, timeout: float = 4.0) -> str | None:
    """Open the port briefly and ask the module its MAC. A port that hangs (a stuck CH340) is given
    up after `timeout` s on its own thread, so the service never blocks on it."""
    out: list = [None]

    def work():
        from .ld2450 import LD2450Reader
        try:
            r = LD2450Reader(port, baud)
        except Exception as e:  # noqa: BLE001
            log.debug("%s: %s", port, e)
            return
        try:
            time.sleep(0.3)
            out[0] = r.mac_address()
        finally:
            r.close()
    th = threading.Thread(target=work, daemon=True, name=f"identify-{port}")
    th.start(); th.join(timeout)
    return out[0]


def scan(baud: int, skip: set[str] = frozenset()) -> dict[str, str]:
    """MAC -> port for every CH340 port not in `skip`."""
    found = {}
    for p in candidate_ports():
        if p in skip:
            continue
        mac = identify(p, baud)
        if mac:
            found[mac] = p
    return found


# ---- telemetry ------------------------------------------------------------------------------
class Telemetry:
    """The lidar's TelemetryWriter in Python: JSONL rows in the monitoring envelope. Never throws."""

    def __init__(self, folder: str, instance: str) -> None:
        self.dir = Path(folder) if folder else None
        self.instance = instance
        if self.dir:
            try:
                self.dir.mkdir(parents=True, exist_ok=True)
            except OSError:
                self.dir = None

    def _write(self, kind: str, file: str, event: str, data: dict) -> None:
        if not self.dir:
            return
        row = {"schema": 1, "ts": datetime.now().astimezone().isoformat(timespec="seconds"),
               "instance": self.instance, "kind": kind, "event": event, "data": data}
        try:
            with open(self.dir / file, "a", encoding="utf-8") as fh:
                fh.write(json.dumps(row, ensure_ascii=False) + "\n")
        except OSError:
            pass

    def heartbeat(self, data: dict) -> None:
        self._write("ops", f"telemetry-{self.instance}-{datetime.now():%Y%m%d}.jsonl", "heartbeat", data)

    def alarm(self, event: str, data: dict) -> None:
        self._write("alarm", f"alarms-{datetime.now():%Y%m%d}.jsonl", event, data)


# ---- the service ----------------------------------------------------------------------------
class RadarLink:
    """One configured radar: finds its port by ID, reads it, reopens it when it falls silent."""

    def __init__(self, spec: RadarSpec, baud: int, open_reader=None) -> None:
        self.spec, self.baud = spec, baud
        self.port: str | None = None
        self.reader = None
        self.opened_t = 0.0
        self.reconnects = 0
        self.dead_since: float | None = None
        self.alarmed = False
        self._open_reader = open_reader

    def open(self, port: str, now: float) -> bool:
        from .ld2450 import LD2450Reader
        try:
            self.reader = (self._open_reader or LD2450Reader)(port, self.baud)
        except Exception as e:  # noqa: BLE001
            log.warning("radar %s: cannot open %s (%s)", self.spec.name, port, e)
            self.reader = None
            return False
        self.port, self.opened_t = port, now
        log.info("radar %s (%s) on %s", self.spec.name, self.spec.id or "no id", port)
        return True

    def close(self) -> None:
        if self.reader is not None:
            try:
                self.reader.close()
            except Exception:  # noqa: BLE001
                pass
        self.reader = None

    def frame(self, now: float, stale_s: float = 0.5):
        """(slots or [], frame count, alive)"""
        if self.reader is None:
            return [], 0, False
        slots, ts, n = self.reader.latest()
        alive = now - ts <= 1.0
        return (slots if now - ts <= stale_s else []), n, alive


class RadarService:
    def __init__(self, cfg: RadarConfig, install: str = "", scanner=scan, open_reader=None,
                 osc: OscOut | None = None, telemetry: Telemetry | None = None) -> None:
        self.cfg, self.install = cfg, install
        self.scanner = scanner
        self.poses = [Pose(r.name, r.port or "", r.x, r.y, 0.0) for r in cfg.radars]
        self.array = RangeArray(self.poses, max_range=cfg.max_range,
                                smooth_cutoff=cfg.smooth_cutoff, smooth_beta=cfg.smooth_beta)
        c = Config()
        c.zone_x, c.zone_y_min, c.zone_y_max = cfg.zone
        c.engage_within = cfg.engage_within
        self.engage = Engagement(c)
        self.links = [RadarLink(r, cfg.baud, open_reader) for r in cfg.radars]
        self.osc = osc if osc is not None else OscOut(cfg.osc[0][0], [p for _, p in cfg.osc], 60.0)
        self.telemetry = telemetry if telemetry is not None else Telemetry(cfg.telemetry, cfg.instance)
        self.slots: list = [None, None, None]
        self._counts: tuple = ()
        self.frames_now: list = [[] for _ in self.links]
        self.last_scan = -1e9
        self.hb_osc = 0.0
        self.hb_tel = 0.0
        self.started = 0.0
        self.lock = threading.Lock()
        self.sim = None                       # a radar_sim.World when the radars are simulated

    # finding / reopening
    def connect(self, now: float) -> None:
        """Open every radar that has no reader or has been silent too long; by ID, else by port."""
        silent = [l for l in self.links if l.reader is None
                  or (now - l.reader.latest()[1] > 5.0 and now - l.opened_t > 5.0)]
        if not silent or now - self.last_scan < 10.0:
            return
        self.last_scan = now
        for l in silent:
            if l.reader is not None:
                log.warning("radar %s on %s silent: looking for it again", l.spec.name, l.port)
                l.close(); l.reconnects += 1
        in_use = {l.port for l in self.links if l.reader is not None}
        need_ids = [l for l in silent if l.spec.id]
        found = self.scanner(self.cfg.baud, in_use) if need_ids else {}
        for l in silent:
            port = found.get(l.spec.id) if l.spec.id else l.spec.port
            if port is None:
                if l.spec.port and l.spec.port not in in_use and l.spec.port not in found.values() and not found:
                    port = l.spec.port             # no IDs answered at all: trust the configured port
            if port is None:
                log.warning("radar %s (%s): not found (ports answering: %s)", l.spec.name, l.spec.id,
                            ", ".join(f"{p}={m}" for m, p in found.items()) or "none")
                continue
            if l.open(port, now):
                in_use.add(port)

    def step(self, now: float) -> list:
        """One pass: read, multilaterate, engage, emit. Returns the OSC messages sent."""
        self.connect(now)
        got = [l.frame(now) for l in self.links]
        counts = tuple(n for _, n, _ in got)
        msgs: list = []
        if counts != self._counts:
            self._counts = counts
            with self.lock:
                self.frames_now = [f for f, _, _ in got]
                self.slots = self.array.update(self.frames_now, now)
        msgs += self.engage.update(self.slots, now)
        if self.sim is not None:
            if self.sim.radar_switched:
                # the radar side changed hands: the Explorer must start from idle again, and so must the
                # engagement, so that it announces its state and lock afresh when the simulation resumes
                self.sim.radar_switched = False
                present = list(self.engage.last_present)
                self.engage = Engagement(self.engage.cfg)
                msgs = [(f"/person/{i}/present", [0]) for i, was in enumerate(present) if was]
                msgs += [("/engage/state", ["idle"]), ("/engage/user", [-1])]
            elif self.sim.radar_mode != "sim":
                msgs = []                                # the real radar service (or nobody) speaks for the radars
            msgs += self.sim.pointer_messages(now)      # the lidar's part
        alive = [a for _, _, a in got]
        if now - self.hb_osc >= 1.0:
            self.hb_osc = now
            msgs.append(("/sensors/heartbeat", [0.0, 1 if any(alive) else 0, self.engage.state]))
        self._health(now, alive)
        if msgs:
            self.osc.send(msgs, now)
        return msgs

    def _health(self, now: float, alive: list[bool]) -> None:
        for l, a in zip(self.links, alive):
            if a:
                if l.alarmed:
                    log.info("radar %s streams again", l.spec.name)
                l.dead_since, l.alarmed = None, False
                continue
            l.dead_since = l.dead_since or now
            if not l.alarmed and now - l.dead_since >= 60.0:
                l.alarmed = True
                log.error("radar %s (%s) has sent nothing for 60 s", l.spec.name, l.spec.id or l.spec.port)
                self.telemetry.alarm("sensor_dead", {"instance": self.cfg.instance, "radar": l.spec.name,
                                                     "id": l.spec.id, "port": l.port})
        if now - self.hb_tel >= 60.0:
            self.hb_tel = now
            n_alive = sum(alive)
            self.telemetry.heartbeat({
                "status": "ok" if n_alive == len(alive) else ("degraded" if n_alive else "dead"),
                "install": self.install, "radars_alive": n_alive, "radars": len(alive),
                "ports": {l.spec.name: l.port for l in self.links},
                "reconnects": sum(l.reconnects for l in self.links),
                "persons": sum(1 for s in self.slots if s is not None), "state": self.engage.state,
                "uptime_s": int(now - self.started)})

    def state(self, now: float | None = None) -> dict:
        """What the live view draws, in the floor plan (radar A at 0,0) and the output frame."""
        now = time.perf_counter() if now is None else now
        with self.lock:
            ox, oy = float(self.array.origin[0]), float(self.array.origin[1])
            radars = []
            for l, q, fr in zip(self.links, self.poses, self.frames_now):
                tg = []
                for t in fr:
                    if t is None:
                        continue
                    wx, wy = to_world(t.x, t.y, q)
                    tg.append({"x": round(float(wx), 3), "y": round(float(wy), 3), "r": round(t.distance, 3), "v": t.speed})
                ts = l.reader.latest()[1] if l.reader is not None else 0.0
                radars.append({"name": l.spec.name, "id": l.spec.id, "port": l.port, "x": q.x, "y": q.y,
                               "alive": l.reader is not None and now - ts <= 1.0, "targets": tg})
            persons = [None if s is None else {"slot": i, "x": round(s.x + ox, 3), "y": round(s.y + oy, 3),
                                               "ox": round(s.x, 3), "oy": round(s.y, 3)}
                       for i, s in enumerate(self.slots)]
            zx, zy0, zy1 = self.cfg.zone
            out = {"install": self.install, "radars": radars, "persons": [p for p in persons if p],
                   "state": self.engage.state, "user": self.engage.user, "origin": [ox, oy],
                   "zone": {"x0": ox - zx, "x1": ox + zx, "y0": oy + zy0, "y1": oy + zy1, "engageWithin": self.cfg.engage_within},
                   "lateral": round(self.engage.lateral, 3), "proximity": round(self.engage.proximity, 3)}
        if self.sim is not None:
            out["sim"] = self.sim.snapshot(now)
        return out

    def run(self, seconds: float = 0.0) -> None:
        self.started = time.perf_counter()
        self.osc.send([("/engage/state", [self.engage.state]), ("/engage/user", [-1])])
        try:
            while True:
                now = time.perf_counter()
                self.step(now)
                if seconds and now - self.started >= seconds:
                    break
                time.sleep(0.02)
        except KeyboardInterrupt:
            pass
        finally:
            for l in self.links:
                l.close()
            log.info("stopped; %d OSC messages sent", self.osc.sent)


# ---- live view ------------------------------------------------------------------------------
VIEW_HTML = """<!doctype html><html lang="nl"><head><meta charset="utf-8"><title>Radar live view</title>
<meta name="viewport" content="width=device-width,initial-scale=1">
<style>
:root{--bg:#12080c;--fg:#f5f3f0;--dim:#8a7f84;--grid:#2a1d22;--ok:#4bd37a;--warn:#ff2e7a}
body{margin:0;background:var(--bg);color:var(--fg);font:14px system-ui,sans-serif}
header{padding:10px 16px;display:flex;gap:18px;flex-wrap:wrap;align-items:baseline}
header b{font-size:18px} .dim{color:var(--dim)} .warn{color:var(--warn)} .ok{color:var(--ok)}
canvas{display:block;width:100vw;height:calc(100vh - 90px)}
footer{padding:4px 16px;color:var(--dim)}
</style></head><body>
<header><b>Radar</b><span id="inst" class="dim"></span><span id="state"></span><span id="radars"></span><span id="sim" class="warn"></span></header>
<canvas id="c"></canvas>
<footer id="foot">rondje = ruw doel van een radar · boog = gemeten afstand · witte ring = persoon (afstanden) · kader = zone · rood kader = gekozen gebruiker</footer>
<script>
const COL=["#4aa3ff","#ffa040","#b07cff","#ffe14a"];
const c=document.getElementById("c"),g=c.getContext("2d");
let last=null,geom=null;
function draw(s){
  last=s;
  const W=c.width=c.clientWidth*devicePixelRatio,H=c.height=c.clientHeight*devicePixelRatio;
  const xs=s.radars.map(r=>r.x),x0=Math.min(...xs,s.zone.x0)-1.2,x1=Math.max(...xs,s.zone.x1)+1.2;
  const y0=-0.5,y1=Math.max(s.zone.y1+1.5,4.5);
  const k=Math.min(W/(x1-x0),H/(y1-y0)),ox=(W-(x1-x0)*k)/2;
  const P=(x,y)=>[ox+(Math.min(Math.max(x,x0),x1)-x0)*k,H-(Math.min(Math.max(y,y0),y1)-y0)*k];
  geom={k,ox,x0,y0,H};
  g.fillStyle="#12080c";g.fillRect(0,0,W,H);g.lineWidth=devicePixelRatio;
  g.strokeStyle="#2a1d22";g.fillStyle="#8a7f84";g.font=(11*devicePixelRatio)+"px system-ui";
  for(let x=Math.ceil(x0);x<=x1;x++){const a=P(x,y0),b=P(x,y1);g.beginPath();g.moveTo(...a);g.lineTo(...b);g.stroke()}
  for(let y=Math.ceil(y0);y<=y1;y++){const a=P(x0,y),b=P(x1,y);g.beginPath();g.moveTo(...a);g.lineTo(...b);g.stroke();g.fillText(" "+y+" m",a[0],a[1]-2)}
  const z0=P(s.zone.x0,s.zone.y1),z1=P(s.zone.x1,s.zone.y0);
  g.strokeStyle="#8a7f84";g.setLineDash([6,6]);g.strokeRect(z0[0],z0[1],z1[0]-z0[0],z1[1]-z0[1]);g.setLineDash([]);
  s.radars.forEach((r,i)=>{const col=COL[i%4],[X,Y]=P(r.x,r.y);
    r.targets.forEach(t=>{const [tx,ty]=P(t.x,t.y);g.strokeStyle=col;g.lineWidth=2*devicePixelRatio;
      g.beginPath();g.arc(X,Y,t.r*k,Math.PI*1.05,Math.PI*1.95);g.globalAlpha=.5;g.stroke();g.globalAlpha=1;
      g.beginPath();g.arc(tx,ty,7*devicePixelRatio,0,7);g.stroke()});
    g.fillStyle=r.alive?col:"#12080c";g.strokeStyle=col;g.fillRect(X-10,Y-10,20,20);g.strokeRect(X-10,Y-10,20,20);
    g.fillStyle=r.alive?col:"#ff2e7a";g.font="bold "+(13*devicePixelRatio)+"px system-ui";
    g.fillText(r.name+(r.alive?"":" GEEN DATA"),X-10,Y+28*devicePixelRatio)});
  s.persons.forEach(p=>{const [X,Y]=P(p.x,p.y),me=p.slot===s.user;
    g.strokeStyle=me?"#ff2e7a":"#f5f3f0";g.lineWidth=3*devicePixelRatio;g.beginPath();g.arc(X,Y,13*devicePixelRatio,0,7);g.stroke();
    g.fillStyle="#f5f3f0";g.font=(12*devicePixelRatio)+"px system-ui";
    g.fillText(p.slot+"  x "+p.ox.toFixed(2)+"  y "+p.oy.toFixed(2),X+16*devicePixelRatio,Y-8*devicePixelRatio)});
  if(s.sim){s.sim.persons.forEach(p=>{const [X,Y]=P(p.x,p.y);g.strokeStyle=p.manual?"#ffe14a":"#4bd37a";g.lineWidth=2*devicePixelRatio;
    g.setLineDash([3,3]);g.beginPath();g.arc(X,Y,20*devicePixelRatio,0,7);g.stroke();g.setLineDash([]);
    g.fillStyle=g.strokeStyle;g.font=(11*devicePixelRatio)+"px system-ui";g.fillText(p.name,X-8*devicePixelRatio,Y+34*devicePixelRatio)})}
  document.getElementById("inst").textContent="installatie "+(s.install||"?");
  document.getElementById("state").innerHTML="engage <b>"+s.state+"</b> · lateral "+s.lateral+" · proximity "+s.proximity;
  document.getElementById("radars").innerHTML=s.radars.map(r=>`<span class="${r.alive?"ok":"warn"}">${r.name} ${r.port||"—"} ${r.id||""}</span>`).join(" · ");
  if(s.sim){document.getElementById("sim").textContent="SIMULATIE"+(s.sim.scenario?" · scenario "+s.sim.scenario+(s.sim.paused?" (pauze)":""):"")+(s.sim.noise>0?" · ruis x"+s.sim.noise:" · ruis uit");
    document.getElementById("foot").textContent="simulatie: klik = persoon erbij · slepen = verplaatsen · dubbelklik = weg · c = iedereen weg · 1-"+s.sim.scenarios.length+" = scenario ("+s.sim.scenarios.join(", ")+") · 0 = scenario uit · spatie = pauze";}
}
// ---- simulation: the mouse moves the people (floor plan metres, radar A at 0,0) ----
const floor=(ev)=>{if(!geom)return null;const r=c.getBoundingClientRect(),px=(ev.clientX-r.left)*devicePixelRatio,py=(ev.clientY-r.top)*devicePixelRatio;
  return [(px-geom.ox)/geom.k+geom.x0,(geom.H-py)/geom.k+geom.y0]};
let manual=[],drag=null,seq=1;
async function push(){await fetch("sim/persons",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify({persons:manual})})}
function nearest(x,y){let best=null,d=0.35;manual.forEach(p=>{const e=Math.hypot(p.x-x,p.y-y);if(e<d){d=e;best=p}});return best}
c.addEventListener("mousedown",ev=>{if(!last||!last.sim||ev.button!==0)return;const f=floor(ev);if(!f)return;
  drag=nearest(f[0],f[1]);if(!drag){drag={name:"m"+(seq++),x:f[0],y:f[1]};manual.push(drag)}push()});
c.addEventListener("mousemove",ev=>{if(!drag)return;const f=floor(ev);if(!f)return;drag.x=f[0];drag.y=f[1];push()});
window.addEventListener("mouseup",()=>{drag=null});
c.addEventListener("dblclick",ev=>{if(!last||!last.sim)return;const f=floor(ev);const p=f&&nearest(f[0],f[1]);if(p){manual=manual.filter(q=>q!==p);push()}});
window.addEventListener("keydown",ev=>{if(!last||!last.sim)return;
  if(ev.key==="c"){manual=[];push()}
  else if(ev.key===" "){fetch("sim/pause",{method:"POST"});ev.preventDefault()}
  else if(ev.key==="0"){fetch("sim/scenario?name=",{method:"POST"})}
  else if(/^[1-9]$/.test(ev.key)){const n=last.sim.scenarios[+ev.key-1];if(n)fetch("sim/scenario?name="+encodeURIComponent(n),{method:"POST"})}});
async function tick(){try{draw(await (await fetch("state")).json())}catch(e){}setTimeout(tick,120)}
tick();
</script></body></html>"""


SIM_HTML = """<!doctype html><html lang="nl"><head><meta charset="utf-8"><title>Sensor-simulator</title>
<meta name="viewport" content="width=device-width,initial-scale=1">
<style>
:root{--bg:#12080c;--fg:#f5f3f0;--dim:#8a7f84;--grid:#2a1d22;--ok:#4bd37a;--warn:#ff2e7a;--cyan:#34d9ff}
body{margin:0;background:var(--bg);color:var(--fg);font:14px system-ui,sans-serif;display:flex;flex-direction:column;height:100vh}
header{padding:8px 16px;display:flex;gap:16px;flex-wrap:wrap;align-items:center}
header b{font-size:18px} .dim{color:var(--dim)} .warn{color:var(--warn)} .ok{color:var(--ok)} .cyan{color:var(--cyan)}
label{display:flex;gap:6px;align-items:center} input[type=number]{width:5em}
button{background:#2a1d22;color:var(--fg);border:1px solid #5a4a50;border-radius:6px;padding:5px 10px;font:inherit;cursor:pointer}
button.on{background:var(--warn);border-color:var(--warn);color:#12080c;font-weight:600}
main{flex:1;display:grid;grid-template-columns:3fr 2fr;min-height:0}
section{display:flex;flex-direction:column;min-height:0;border-left:1px solid #2a1d22}
section:first-child{border-left:0}
.bar{padding:6px 12px;display:flex;gap:12px;align-items:center;flex-wrap:wrap}
canvas{display:block;width:100%;flex:1;min-height:0;cursor:grab}
footer{padding:6px 16px;color:var(--dim)}
.read{font-variant-numeric:tabular-nums}
</style></head><body>
<header><b>Sensor-simulator</b><span id="inst" class="dim"></span><span id="read" class="read"></span></header>
<main>
<section>
 <div class="bar"><b>Radar</b><span id="rmodes"><button data-mode="sim" class="on">simulatie</button><button data-mode="real">echt signaal</button><button data-mode="off">uit</button></span>
  <button id="present" class="on">aanwezig</button>
  <button id="noise" title="de ruis van de LD2450: 2,5 cm afstand, 2 graden peiling, 2 % uitval">ruis</button>
  <label>band vóór het glas <input id="band" type="number" min="0" max="2" step="0.05" value="0.3"> m</label><span id="rread" class="read dim"></span></div>
 <canvas id="floor"></canvas>
</section>
<section>
 <div class="bar"><b>Lidar</b><span id="lmodes"><button data-mode="sim" class="on">simulatie</button><button data-mode="real">echt signaal</button></span>
  <label>v bij band <input id="v" type="range" min="0" max="1" step="0.01" value="0.6"> <span id="vv">0.60</span></label><span id="lread" class="read dim"></span></div>
 <canvas id="screen"></canvas>
</section>
</main>
<footer>radar: sleep de gele persoon (boven de roze band = lopen/stilstaan/lateral/proximity; in de band = ook een aanraking via de lidar-simulatie) · "echt signaal" toont wat de echte radar-service ziet (die zendt dan zelf naar de Explorer) · "uit" = geen radar · lidar: sleep een vinger over het scherm rechts = /pointer/down, move, up · "echt signaal" toont de aanrakingen van de echte lidar-service · spatie = aanwezig aan/uit</footer>
<script>
const fc=document.getElementById("floor"),fg=fc.getContext("2d"),sc=document.getElementById("screen"),sg=sc.getContext("2d");
const S={present:true,x:0.78,y:1.6,v:0.6,band:0.3};let st=null,geom=null,drag=false,dirty=false,fdrag=false;
const P=(x,y)=>[geom.ox+(x-geom.x0)*geom.k,geom.oy+(y-geom.y0)*geom.k];
const floor=ev=>{const r=fc.getBoundingClientRect();const px=(ev.clientX-r.left)*devicePixelRatio,py=(ev.clientY-r.top)*devicePixelRatio;return [(px-geom.ox)/geom.k+geom.x0,(py-geom.oy)/geom.k+geom.y0]};
function drawFloor(s){
  const W=fc.width=fc.clientWidth*devicePixelRatio,H=fc.height=fc.clientHeight*devicePixelRatio,d=devicePixelRatio;
  const xs=s.radars.map(r=>r.x),x0=Math.min(...xs,s.zone.x0)-1.5,x1=Math.max(...xs,s.zone.x1)+1.5,y0=-0.6,y1=Math.max(s.zone.y1+1.5,4.0);
  const k=Math.min(W/(x1-x0),H/(y1-y0));geom={k,ox:(W-(x1-x0)*k)/2,oy:0,x0,y0};const g=fg;
  g.fillStyle="#12080c";g.fillRect(0,0,W,H);g.strokeStyle="#2a1d22";g.lineWidth=d;g.fillStyle="#8a7f84";g.font=(11*d)+"px system-ui";
  for(let x=Math.ceil(x0);x<=x1;x++){const a=P(x,y0),b=P(x,y1);g.beginPath();g.moveTo(...a);g.lineTo(...b);g.stroke()}
  for(let y=Math.ceil(y0);y<=y1;y++){const a=P(x0,y),b=P(x1,y);g.beginPath();g.moveTo(...a);g.lineTo(...b);g.stroke();g.fillText(" "+y+" m",a[0],a[1]-3)}
  const sim=s.sim||{},rm=(sim.radar||{}).mode||"sim",lm=(sim.lidar||{}).mode||"sim",band=S.band;
  const [gx0,gy]=P(s.zone.x0,0),[gx1]=P(s.zone.x1,0),[,by]=P(0,band);
  g.fillStyle="rgba(255,46,122,0.18)";g.fillRect(gx0,gy,gx1-gx0,by-gy);
  g.strokeStyle="#ff2e7a";g.setLineDash([6,4]);g.beginPath();g.moveTo(gx0,by);g.lineTo(gx1,by);g.stroke();g.setLineDash([]);
  g.fillStyle="#34d9ff";g.fillRect(gx0,gy-6*d,gx1-gx0,6*d);g.font="bold "+(12*d)+"px system-ui";g.fillText("scherm / glas",gx0,gy-10*d);
  g.fillStyle="#ff2e7a";g.font=(11*d)+"px system-ui";g.fillText("band "+band.toFixed(2)+" m",gx1+8*d,by-4*d);
  const z0=P(s.zone.x0,s.zone.y0),z1=P(s.zone.x1,s.zone.y1);
  g.strokeStyle="#8a7f84";g.setLineDash([6,6]);g.strokeRect(z0[0],z0[1],z1[0]-z0[0],z1[1]-z0[1]);g.setLineDash([]);g.fillStyle="#8a7f84";g.fillText("zone",z0[0]+4*d,z1[1]-6*d);
  if(s.zone.engageWithin>0){const [,ey]=P(0,s.zone.engageWithin);g.strokeStyle="#4bd37a";g.setLineDash([2,6]);g.beginPath();g.moveTo(z0[0],ey);g.lineTo(z1[0],ey);g.stroke();g.setLineDash([]);
    g.fillStyle="#4bd37a";g.fillText("engaged binnen "+s.zone.engageWithin.toFixed(1)+" m",z1[0]+8*d,ey+4*d)}
  s.radars.forEach((r,i)=>{const col=["#4aa3ff","#ffa040"][i%2],[X,Y]=P(r.x,r.y);g.fillStyle=col;g.fillRect(X-8*d,Y-8*d,16*d,16*d);g.font=(12*d)+"px system-ui";g.fillText(r.name,X-8*d,Y+24*d);
    if(rm==="sim")r.targets.forEach(t=>{const [tx,ty]=P(t.x,t.y);g.strokeStyle=col;g.lineWidth=2*d;g.beginPath();g.arc(tx,ty,7*d,0,7);g.stroke()})});
  let rr="";
  if(rm==="sim"){s.persons.forEach(p=>{const [X,Y]=P(p.x,p.y),me=p.slot===s.user;g.strokeStyle=me?"#ff2e7a":"#f5f3f0";g.lineWidth=3*d;g.beginPath();g.arc(X,Y,13*d,0,7);g.stroke()});
    if(S.present){const [X,Y]=P(S.x,S.y),inb=lm==="sim"&&S.y>=0&&S.y<=band;g.fillStyle=inb?"#ff2e7a":"#ffe14a";g.beginPath();g.arc(X,Y,22*d,0,7);g.fill();
      g.fillStyle="#12080c";g.font="bold "+(12*d)+"px system-ui";g.fillText(inb?"TOUCH":"RADAR",X-20*d,Y+4*d)}
    rr="engage <b>"+s.state+"</b> · lateral "+s.lateral+" · proximity "+s.proximity}
  else if(rm==="real"){const R=(sim.radar||{}).real||{};
    if(R.ok){R.persons.forEach(p=>{const [X,Y]=P(p.x,p.y),me=p.slot===R.user;g.strokeStyle=me?"#ff2e7a":"#4bd37a";g.lineWidth=3*d;g.beginPath();g.arc(X,Y,16*d,0,7);g.stroke();
        g.fillStyle="#4bd37a";g.font=(12*d)+"px system-ui";g.fillText("echt "+p.slot+"  x "+p.x.toFixed(2)+"  y "+p.y.toFixed(2),X+20*d,Y+4*d)});
      rr="<span class='ok'>echte radar</span> engage <b>"+R.state+"</b> · lateral "+R.lateral+" · proximity "+R.proximity+" · "+R.radars.map(r=>r.name+(r.alive?" ok":" GEEN DATA")).join(", ")}
    else rr="<span class='warn'>echte radar: "+(R.error||"geen verbinding")+"</span> (draait de radar-service, met de live view op de standaardpoort 7411?)"}
  else rr="<span class='dim'>radar uit: geen aanwezigheid</span>";
  document.getElementById("rread").innerHTML=rr;
  document.querySelectorAll("#rmodes button").forEach(b=>b.classList.toggle("on",b.dataset.mode===rm));
  document.getElementById("present").style.visibility=rm==="sim"?"visible":"hidden";
  const nb=document.getElementById("noise");nb.style.visibility=rm==="sim"?"visible":"hidden";nb.classList.toggle("on",s.sim.noise>0);nb.textContent=s.sim.noise>0?"ruis x"+s.sim.noise:"ruis uit";
}
function drawScreen(s){
  const W=sc.width=sc.clientWidth*devicePixelRatio,H=sc.height=sc.clientHeight*devicePixelRatio,d=devicePixelRatio,g=sg;
  g.fillStyle="#12080c";g.fillRect(0,0,W,H);
  const m=24*d,w=W-2*m,h=Math.min(H-2*m,w*9/16),x=m,y=(H-h)/2;sc.rect={x,y,w,h};
  g.fillStyle="#1b1020";g.fillRect(x,y,w,h);g.strokeStyle="#34d9ff";g.lineWidth=2*d;g.strokeRect(x,y,w,h);
  g.strokeStyle="#2a1d22";g.lineWidth=d;for(let i=1;i<10;i++){g.beginPath();g.moveTo(x+w*i/10,y);g.lineTo(x+w*i/10,y+h);g.stroke();g.beginPath();g.moveTo(x,y+h*i/10);g.lineTo(x+w,y+h*i/10);g.stroke()}
  g.fillStyle="#8a7f84";g.font=(11*d)+"px system-ui";g.fillText("u 0",x,y+h+14*d);g.fillText("u 1",x+w-22*d,y+h+14*d);g.fillText("v 0",x-22*d,y+10*d);g.fillText("v 1",x-22*d,y+h);
  const sim=s.sim||{},L=sim.lidar||{},lm=L.mode||"sim",pt=sim.pointer||{};let lr="";
  if(lm==="sim"){if(pt.down){const X=x+pt.u*w,Y=y+pt.v*h;g.fillStyle="#ff2e7a";g.beginPath();g.arc(X,Y,16*d,0,7);g.fill();g.fillStyle="#12080c";g.font="bold "+(11*d)+"px system-ui";g.fillText("#"+pt.id,X-8*d,Y+4*d)}
    lr=pt.down?"<span class='warn'>pointer #"+pt.id+" u "+pt.u+" v "+pt.v+"</span>":"<span class='dim'>geen aanraking: sleep over het scherm</span>"}
  else{const R=L.real||{};
    if(R.ok){(R.tracks||[]).forEach(t=>{const X=x+t.u*w,Y=y+t.v*h;g.fillStyle=t.confirmed?"#34d9ff":"rgba(52,217,255,0.5)";g.beginPath();g.arc(X,Y,16*d,0,7);g.fill();
        g.fillStyle="#12080c";g.font="bold "+(11*d)+"px system-ui";g.fillText("#"+t.id,X-8*d,Y+4*d);g.fillStyle="#34d9ff";g.font=(11*d)+"px system-ui";g.fillText("u "+t.u.toFixed(3)+" v "+t.v.toFixed(3),X+20*d,Y+4*d)});
      lr="<span class='ok'>echte lidar</span> "+R.state+" "+R.port+" "+R.device+" "+R.rateHz+" Hz · "+(R.tracks||[]).length+" aanraking(en)"}
    else lr="<span class='warn'>echte lidar: "+(R.error||"geen verbinding")+"</span>"}
  document.getElementById("lread").innerHTML=lr;
  document.querySelectorAll("#lmodes button").forEach(b=>b.classList.toggle("on",b.dataset.mode===lm));
}
function draw(s){st=s;drawFloor(s);drawScreen(s);document.getElementById("inst").textContent="installatie "+(s.install||"?");
  document.getElementById("read").innerHTML=""}
async function post(path,body){await fetch(path,{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify(body)})}
async function push(){dirty=false;await post("sim/control",S)}
function touch(){if(!dirty){dirty=true;setTimeout(push,30)}}
fc.addEventListener("mousedown",ev=>{if(!geom)return;const f=floor(ev);S.x=f[0];S.y=f[1];drag=true;touch()});
fc.addEventListener("mousemove",ev=>{if(!drag||!geom)return;const f=floor(ev);S.x=f[0];S.y=f[1];touch()});
window.addEventListener("mouseup",()=>{drag=false;if(fdrag){fdrag=false;post("sim/finger",{u:null})}});
let fdirty=false,fpos=null;
const uv=ev=>{const r=sc.getBoundingClientRect(),q=sc.rect;if(!q)return null;const px=(ev.clientX-r.left)*devicePixelRatio,py=(ev.clientY-r.top)*devicePixelRatio;
  return {u:Math.min(Math.max((px-q.x)/q.w,0),1),v:Math.min(Math.max((py-q.y)/q.h,0),1)}};
function fpush(){fdirty=false;if(fpos)post("sim/finger",fpos)}
sc.addEventListener("mousedown",ev=>{const p=uv(ev);if(!p)return;fdrag=true;fpos=p;fpush()});
sc.addEventListener("mousemove",ev=>{if(!fdrag)return;fpos=uv(ev);if(!fdirty){fdirty=true;setTimeout(fpush,30)}});
document.querySelectorAll("#rmodes button").forEach(b=>b.addEventListener("click",()=>post("sim/mode",{radar:b.dataset.mode})));
document.querySelectorAll("#lmodes button").forEach(b=>b.addEventListener("click",()=>post("sim/mode",{lidar:b.dataset.mode})));
document.getElementById("noise").addEventListener("click",()=>post("sim/noise",{on:!(last&&last.sim&&last.sim.noise>0)}));
document.getElementById("present").addEventListener("click",ev=>{S.present=!S.present;ev.target.classList.toggle("on",S.present);ev.target.textContent=S.present?"aanwezig":"weg / buiten bereik";touch()});
document.getElementById("band").addEventListener("input",ev=>{S.band=+ev.target.value||0;touch()});
document.getElementById("v").addEventListener("input",ev=>{S.v=+ev.target.value;document.getElementById("vv").textContent=S.v.toFixed(2);touch()});
window.addEventListener("keydown",ev=>{if(ev.key===" "&&ev.target.tagName!=="INPUT"){document.getElementById("present").click();ev.preventDefault()}});
async function tick(){try{draw(await (await fetch("state")).json())}catch(e){}setTimeout(tick,100)}
push();tick();
</script></body></html>"""


def start_view(service: RadarService, port: int):
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):  # noqa: N802
            if self.path.startswith("/state"):
                body, ctype = json.dumps(service.state()).encode(), "application/json"
            elif self.path in ("/", "/index.html"):
                body, ctype = VIEW_HTML.encode(), "text/html; charset=utf-8"
            elif self.path in ("/sim", "/sim/") and service.sim is not None:
                body, ctype = SIM_HTML.encode(), "text/html; charset=utf-8"
            else:
                self.send_error(404); return
            self.send_response(200)
            self.send_header("Content-Type", ctype); self.send_header("Cache-Control", "no-store")
            self.end_headers(); self.wfile.write(body)

        def do_POST(self):  # noqa: N802
            sim = service.sim
            if sim is None:
                self.send_error(404); return
            length = int(self.headers.get("Content-Length") or 0)
            body = json.loads(self.rfile.read(length) or b"{}") if length else {}
            path, _, query = self.path.partition("?")
            if path == "/sim/persons":
                sim.set_persons(body.get("persons", []))
            elif path == "/sim/control":
                sim.set_control(bool(body.get("present", True)), float(body.get("x", 0.0)), float(body.get("y", 1.5)),
                                body.get("v"), body.get("band"))
            elif path == "/sim/scenario":
                name = urllib.parse.parse_qs(query).get("name", [""])[0]
                try:
                    sim.play(name or None)
                except ValueError as e:
                    self.send_error(400, str(e)); return
            elif path == "/sim/pause":
                sim.pause(not sim.paused)
            elif path == "/sim/mode":
                try:
                    sim.set_modes(body.get("radar"), body.get("lidar"))
                except ValueError as e:
                    self.send_error(400, str(e)); return
            elif path == "/sim/finger":
                sim.set_finger(body.get("u"), body.get("v"))
            elif path == "/sim/noise":
                sim.set_noise(bool(body.get("on", True)))
            else:
                self.send_error(404); return
            self.send_response(204); self.end_headers()

        def log_message(self, *a):
            pass
    try:
        srv = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    except OSError as e:
        log.warning("live view: port %d not available (%s)", port, e)
        return None
    threading.Thread(target=srv.serve_forever, daemon=True, name="radar-view").start()
    log.info("live view on http://localhost:%d/", port)
    return srv


def disable_quick_edit() -> bool:
    """Switch "quick edit" off on our own console window (Windows). A click in the window otherwise
    freezes the process on its next print until someone presses a key: a demo without presence.
    True when it was on and is off now; False without a console, elsewhere, or on any error."""
    if sys.platform != "win32":
        return False
    try:
        import ctypes
        k = ctypes.windll.kernel32
        k.GetStdHandle.restype = ctypes.c_void_p
        k.GetConsoleMode.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_uint32)]
        k.SetConsoleMode.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
        handle = k.GetStdHandle(-10)                       # STD_INPUT_HANDLE
        mode = ctypes.c_uint32()
        if not handle or not k.GetConsoleMode(handle, ctypes.byref(mode)):
            return False
        if not mode.value & 0x0040:                        # ENABLE_QUICK_EDIT_MODE
            return False
        return bool(k.SetConsoleMode(handle, (mode.value | 0x0080) & ~0x0040))  # 0x0080 = ENABLE_EXTENDED_FLAGS
    except Exception:
        return False


# ---- entry ----------------------------------------------------------------------------------
def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="radar_service", description="LD2450 radar array -> presence -> OSC (contract §2a)")
    ap.add_argument("--profile", help="profile folder with radar.<installation>.json")
    ap.add_argument("--install", help="installation name (overrides active.install)")
    ap.add_argument("--config", help="a single radar config file instead of --profile")
    ap.add_argument("--list", action="store_true", help="show which radar ID hangs on which port, and exit")
    ap.add_argument("--osc", help="host:port[,host:port] (overrides the config)")
    ap.add_argument("--view", type=int, help="live view port (overrides the config; 0 = off)")
    ap.add_argument("--telemetry", help="telemetry folder (overrides the config)")
    ap.add_argument("--seconds", type=float, default=0.0, help="stop by itself after N s")
    ap.add_argument("--simulate", nargs="?", const="manual", metavar="SCENARIO",
                    help="no radars: simulated people instead (same contract, same live view). SCENARIO = "
                         + ", ".join(SCENARIOS) + ", a JSON file, or nothing: only the people you drag in the live view")
    ap.add_argument("--sim-noise", type=float, default=0.0,
                    help="scale of the simulated radar noise at start (default 0 = exact; 1 = the LD2450's); the control page has a button for it")
    ap.add_argument("--sim-lidar", default="http://localhost:7410/state.json",
                    help="the real lidar service's live view, for the lidar side's 'echt signaal'")
    ap.add_argument("--sim-radar", default="http://127.0.0.1:7411/state",
                    help="the real radar service's live view, for the radar side's 'echt signaal'")
    ap.add_argument("--log", default="info")
    a = ap.parse_args(argv)
    try:                                   # the kiosk redirects stdout to radar.log: cp1252 there chokes on "→"
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except (AttributeError, ValueError):
        pass
    logging.basicConfig(level=getattr(logging, a.log.upper(), logging.INFO), stream=sys.stdout,
                        format="%(asctime)s %(levelname)-5s %(message)s", datefmt="%Y-%m-%d %H:%M:%S")

    if a.list:
        ports = candidate_ports()
        print(f"{len(ports)} CH340 port(s): {', '.join(ports) or 'none'}")
        for p in ports:
            print(f"  {p:6s} {identify(p, 256000) or 'no answer (in use, other baud rate, or stuck: re-plug it)'}")
        return 0

    install = ""
    if a.config:
        path = Path(a.config)
    elif a.profile:
        try:
            install, path, why, warning = resolve_install(Path(a.profile), a.install)
        except ValueError as e:
            log.error("%s", e)
            return 2
        log.info("installation %s (%s): %s", install, why, path)
        if warning:
            log.warning("%s", warning)
    else:
        ap.error("--profile or --config (or --list)")
    try:
        cfg = parse_config(json.loads(path.read_text(encoding="utf-8")))
    except (OSError, ValueError) as e:
        log.error("radar config %s: %s", path, e)
        return 2
    if a.osc:
        cfg.osc = [((h.rpartition(":")[0] or "127.0.0.1"), int(h.rpartition(":")[2])) for h in a.osc.split(",")]
    if a.view is not None:
        cfg.view_port = a.view
    if a.telemetry is not None:
        cfg.telemetry = a.telemetry
    elif cfg.telemetry and not Path(cfg.telemetry).is_absolute():
        cfg.telemetry = str(path.parent / cfg.telemetry)        # like the lidar: relative to the config file
    if disable_quick_edit():
        log.info("console: quick edit off (a click in this window no longer freezes the service)")
    log.info("radars: %s; zone ±%.2f m, %.2f-%.2f m; OSC %s", ", ".join(
        f"{r.name} {r.id or r.port} at ({r.x:g},{r.y:g})" for r in cfg.radars), *cfg.zone,
        ", ".join(f"{h}:{p}" for h, p in cfg.osc))
    if a.simulate:
        from .radar_sim import World
        for r in cfg.radars:                     # every radar goes by id in the simulation
            r.id = r.id or r.name
        poses = [Pose(r.name, "", r.x, r.y, 0.0) for r in cfg.radars]
        world = World(poses, noise=a.sim_noise, zone=cfg.zone)
        world.lidar_url, world.radar_url = a.sim_lidar, a.sim_radar
        if a.view is None and cfg.view_port == 7411:
            cfg.view_port = 7412                 # leave 7411 to a real radar service, which the page can then watch
        ports = {r.id: world.port_of(q) for r, q in zip(cfg.radars, poses)}
        service = RadarService(cfg, install, scanner=lambda baud, skip: dict(ports), open_reader=world.reader,
                               telemetry=Telemetry("", cfg.instance))       # a simulation writes no telemetry
        world.origin = (float(service.array.origin[0]), float(service.array.origin[1]))
        service.sim = world
        if a.simulate != "manual":
            try:
                world.play(a.simulate)
            except ValueError as e:
                log.error("%s", e)
                return 2
        log.warning("SIMULATION: no radars; people from %s%s", a.simulate if a.simulate != "manual" else "the control page",
                    f" (noise x{a.sim_noise:g})" if a.sim_noise > 0 else " (noise off; button on the control page)")
        if cfg.view_port:
            log.warning("control page http://localhost:%d/sim (live view http://localhost:%d/); real radar read from %s, real lidar from %s",
                        cfg.view_port, cfg.view_port, a.sim_radar, a.sim_lidar)
    else:
        service = RadarService(cfg, install)
    if cfg.view_port:
        start_view(service, cfg.view_port)
    service.run(a.seconds)
    return 0


if __name__ == "__main__":
    sys.exit(main())
