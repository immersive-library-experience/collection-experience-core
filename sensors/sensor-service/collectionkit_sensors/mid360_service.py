"""Mid-360 service: one Livox Mid-360 above the window -> who stands where, what their arms do -> OSC.

    python -m collectionkit_sensors.mid360_service --profile profiles/beeldengeluid
    python -m collectionkit_sensors.mid360_service --profile profiles/beeldengeluid --install bureau --record
    python -m collectionkit_sensors.mid360_service --simulate demo          # no lidar: a simulated street
    python -m collectionkit_sensors.mid360_service --discover               # which Mid-360s answer on the network
    python -m collectionkit_sensors.mid360_service --config mid360.example.json --replay recordings/mid360_x.cklivox

The 3D counterpart of radar_service.py, with the same contract (src/Renderers.TD/contract.md §2a):
/person/{i}/pos|present and /engage/* for presence (unless "presence": false, when the radars keep
that job), and for the engaged visitor the arm gestures of arm_gestures.py as /hand/0/* and
/intent/*, which the Explorer already maps to cursor, select, pan through time, swipe and zoom.

A camera can be the second source (docs/beeldengeluid-camera-lidar-gebaren.md): its 2D joints are put
in depth with the lidar (fusion3d.py) and, while a fresh camera observation and a valid projection are
there, the camera frames drive the cursor and the drag; the push stays on the lidar. One process, one
clock: `now` (the loop time) is the only time that reaches ArmIntents, Engagement, the background and
the OSC output. Every change from the live view (record, takes, calibration, mount) goes through a
command queue onto the main loop: the HTTP threads change nothing themselves.

Configuration in `<profile>/mid360.<installation>.json` (copy mid360.example.json), found by the
radars' rules (named on the command line > active.install > the only one > etalage). Health like the
radars': /sensors/heartbeat every second, a heartbeat row every 60 s and a `sensor_dead` alarm per
episode in the telemetry folder. Live view on http://localhost:7413/ (simulation: 7414), the direction
page for recorded sessions on /regie. What to check on day one: docs/beeldengeluid-mid360-bediening.md.
"""
from __future__ import annotations

import argparse
import json
import logging
import math
import socket
import sys
import threading
import time
import urllib.parse
import urllib.request
from collections import deque
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path

import numpy as np

from . import livox
from .arm_gestures import ArmIntents, GestureConfig
from .calibration import (Projection, camera_matrix, corr_head, corr_index, fit_floor, fit_pose, fit_pose_search, fov_coverage,
                          measure_latency, mount_from_floor, mount_hash, screen_from_touches)
from .camera_arms import CameraConfig, Lens, undistort_obs
from .config import Config
from .engagement import Engagement
from .fusion3d import DRIVES, BodyFusion, FusionConfig
from .osc_out import MID360_COALESCE, OscOut
from .pointcloud import Background, BodyModel, Mount, Pipeline, Roi, Screen, Tracker, measure, pointing_uv, thin
from .radar_service import Telemetry, disable_quick_edit, resolve_install

log = logging.getLogger("mid360")

EVENTS = ("/intent/select", "/intent/grab", "/intent/swipe", "/intent/zoom_active", "/hand/0/present",
          "/engage/state", "/engage/user")
TOUCH_MIN_POINTS = 10                      # an arm seen this well can be a fist on the screen
# a wall that outlived a crashed service would stay "grabbed": these go out at start and at a clean stop
RESET_MSGS = [("/hand/0/present", [0]), ("/intent/grab", [0, 0]), ("/intent/zoom_active", [0]), ("/intent/dwell", [0.0])]
HERE = Path(__file__).resolve().parent
RECORDINGS = HERE.parent / "recordings"
ROOM_SAVE_S = 60.0          # s: the learnt room is kept on disk at most this often ...
ROOM_EMPTY_S = 5.0          # ... once nobody was tracked for this long ...
ROOM_SUSPECT = 5            # ... and fewer voxels than this are room at head height in front of the screens:
ROOM_BOX_Y = (0.2, 1.6)     # m from the glass ...
ROOM_BOX_Z = (1.15, 1.95)   # ... m high, 0.5 m wider than the screens on both sides. The same count, over the engagement
                            # zone too, switches the room rules (pointcloud.ROOM_SCORE) off (Tracker.room_gate) ...
GATE_CHECK_S = 1.0          # s: ... looked at this often
# A free-standing object is no person either (26-10, 024025): the empty desk chair pushed back into open space at
# (0.21, 0.88), 1.12 m high, stands free of the room, so the room rules (pointcloud.ROOM_SCORE) never see it, and it was
# engaged as the user for the whole 65 s while the camera saw nobody. The room keeps protecting it (in the dark the camera
# sees nobody either, and a person must never be learnt into the room because of that); the service only stops counting
# it as a person (engagement, /person/i/present, the room kept on disk: _keep_room) while the camera layer, valid and
# fresh and looking there, sees no head
# within choose_person's limit of where its head projects, and it has no arm and stands still (_furniture). That limit is
# 1.5x a person's box, so in practice: while the camera sees nobody at all (with Titus in view the chairs of 185530 and
# 165553 stay engaged, as before). Normal light, 70 recordings: only 024025 changes (651 engaged frames -> 16), no frame
# lost while the camera saw someone.
FURNITURE_S = 1.5           # s: that long without an arm, still and without a camera head: an object
FURNITURE_STILL_M = 0.15    # m: still = within this of where the count began (the chair's centre wanders 0.14 m in y)
FURNITURE_MARGIN = 0.20     # share of the crop the pose ran in (or of the image) the projected head lies inside its edges
                            # (0.10: standing Titus at the image's edge, 165103, came within 0.4 s of being hidden)
FURNITURE_ARM_POINTS = 40   # an arm with at least this many points ends it. Thinned to 0.5 the chair grows 'arms' of 4-38
                            # points in 19 % of its frames (none unthinned): ending it on any arm hid it in 181 of its 651
                            # frames with 39 presence flips, from 40 points on in 635 with 2. A user's arm at the desk has
                            # fewer than 40 points in 13-17 % of its frames (FURNITURE_MAX_H keeps him a person anyway)
FURNITURE_MAX_H = 1.25      # m: a body higher than this is never an object. The camera cannot tell "nobody there" from
                            # "cannot see" (a dark room, a covered or knocked lens): with every camera person removed, a
                            # still, armless seated user was hidden in 22-30 % of his engaged frames, stretches up to 25 s;
                            # with this cap in none (39 recordings with a camera layer, every camera person removed). The
                            # chair is 1.12-1.17 m, seated Titus 1.38-1.44; a child or someone sitting low, in the dark and
                            # still without an arm, is still hidden until he moves
FURNITURE_STALL_S = 6.0     # s: an object already hidden stays hidden while the camera only stalls (~5 s gaps, ~21 an hour):
                            # otherwise the chair was engaged again in every stall


# ---- configuration --------------------------------------------------------------------------
@dataclass
class Mid360Config:
    lidar_ip: str = ""                    # "" = the first Mid-360 that answers the discovery
    host_ip: str = ""                     # this PC on the lidar's network; "" = the address that reaches it
    point_port: int = livox.HOST_POINT_PORT
    configure: bool = True                # tell the lidar where to send its points (else: as it is set)
    imu: bool = True                      # also ask for the IMU (the floor fit's up direction)
    drop_tagged: bool = False
    frame_seconds: float = 0.1
    mount: Mount = field(default_factory=Mount.axis_to_street)
    mount_preset: str = "axisToStreet"
    screen: Screen = field(default_factory=Screen)
    roi: Roi = field(default_factory=Roi)
    background: dict = field(default_factory=dict)
    body: BodyModel = field(default_factory=BodyModel)
    accumulate: int = 3
    thin_keep: float = 1.0                # share of the lidar points the people pipeline keeps
    cursor_affine: list | None = None      # 2x3 cursor correction from the script cursor-ijken (config "cursor": {"affine"})
    thin_where: str = "before"            # "foreground": the room learns from every point, only the foreground is
                                          # thinned (Pipeline.process); "before": the frame is thinned first (pointcloud.thin;
                                          # recordings until 19-10, whose config has no 'where')
    zone: tuple[float, float, float] = (1.2, 0.3, 2.5)    # half-width, y-min, y-max (m), from the screens' middle
    engage_within: float = 1.0
    gestures: GestureConfig = field(default_factory=GestureConfig)
    gestures_on: bool = True
    presence: bool = True                 # send /person and /engage (off when the radars do that)
    osc: list[tuple[str, int]] = field(default_factory=lambda: [("127.0.0.1", 7401)])
    osc_rate: float = 30.0                # merged streams to the Explorer (design §3.5)
    view_port: int = 7413
    view_host: str = "127.0.0.1"          # "0.0.0.0" lets a phone show the direction page
    telemetry: str = ""
    instance: str = "mid360"
    camera: CameraConfig = field(default_factory=CameraConfig)
    fusion: FusionConfig = field(default_factory=FusionConfig)
    projection: Projection | None = None
    explorer: dict = field(default_factory=lambda: {"w": 1920, "h": 1080, "dragGain": 1.15, "zoomGain": 0.55})
    s3: dict | None = None                # {"url", "hz", "surface"}: the S3's touches as ground truth (S3Poller)
    raw: dict = field(default_factory=dict)   # the file as read, for the session manifest and for saving


def parse_config(data: dict) -> Mid360Config:
    li = data.get("lidar", {})
    z = data.get("zone", {})
    bg = data.get("background", {})
    g = data.get("gestures", {})
    osc = data.get("osc", "127.0.0.1:7401")
    targets = []
    for part in (osc if isinstance(osc, list) else [osc]):
        host, _, port = str(part).rpartition(":")
        targets.append((host or "127.0.0.1", int(port)))
    view = data.get("view", {})
    mount_d = data.get("mount", {})
    explorer = {"w": 1920, "h": 1080, "dragGain": 1.15, "zoomGain": 0.55}
    explorer.update(data.get("explorer", {}) or {})
    return Mid360Config(
        lidar_ip=str(li.get("ip", "") or ""), host_ip=str(li.get("hostIp", "") or ""),
        point_port=int(li.get("pointPort", livox.HOST_POINT_PORT)), configure=bool(li.get("configure", True)),
        imu=bool(li.get("imu", True)),
        drop_tagged=bool(li.get("dropTagged", False)), frame_seconds=float(li.get("frameSeconds", 0.1)),
        mount=Mount.from_dict(mount_d), mount_preset=str(mount_d.get("preset", "rows" if "rows" in mount_d else "axisToStreet")),
        screen=Screen.from_dict(data.get("screen", {})),
        roi=Roi.from_dict(data.get("roi", {})),
        background={k: float(bg[c]) for k, c in (("voxel", "voxel"), ("tau", "tau"), ("warmup", "warmup"),
                                                   ("threshold", "threshold"), ("protect_radius", "protectRadius")) if c in bg},
        body=BodyModel.from_dict(data.get("body", {})), accumulate=int(data.get("accumulate", 3)),
        thin_keep=min(1.0, max(0.05, float((data.get("thin") or {}).get("keep", 1.0)))),
        thin_where=_thin_where((data.get("thin") or {}).get("where", "before")),
        cursor_affine=(data.get("cursor") or {}).get("affine"),
        zone=(float(z.get("halfWidth", 1.2)), float(z.get("yMin", 0.3)), float(z.get("yMax", 2.5))),
        engage_within=float(z.get("engageWithin", 1.0)),
        gestures=GestureConfig.from_dict(g), gestures_on=bool(g.get("enabled", True)),
        presence=bool(data.get("presence", True)), osc=targets, osc_rate=float(data.get("oscRate", 30.0)),
        view_port=int(view.get("port", 7413)), view_host=str(view.get("host", "127.0.0.1")),
        telemetry=str(data.get("telemetry", "")), instance=str(data.get("instance", "mid360")),
        camera=CameraConfig.from_dict(data.get("camera")), fusion=FusionConfig.from_dict(data.get("fusion")),
        projection=Projection.from_dict(data["projection"]) if data.get("projection") else None,
        explorer=explorer, s3=_s3_config(data.get("s3")), raw=json.loads(json.dumps(data)))


def _s3_config(d) -> dict | None:
    if not d or not d.get("url") or d.get("enabled") is False:
        return None
    return {"url": str(d["url"]), "hz": float(d.get("hz", 20.0)), "surface": str(d.get("surface", "scherm"))}


def _top_level_spans(text: str) -> dict[str, tuple[int, int]]:
    """Where each top-level value of a JSON object sits in its text: {key: (start, end)}."""
    dec, ws = json.JSONDecoder(), " \t\r\n"
    i = text.index("{") + 1
    spans: dict[str, tuple[int, int]] = {}
    while True:
        while text[i] in ws:
            i += 1
        if text[i] == "}":
            return spans
        key, i = dec.raw_decode(text, i)
        while text[i] in ws:
            i += 1
        i += 1                                          # the colon
        while text[i] in ws:
            i += 1
        _, end = dec.raw_decode(text, i)
        spans[key] = (i, end)
        i = end
        while text[i] in ws:
            i += 1
        if text[i] == ",":
            i += 1


def _thin_where(v) -> str:
    if v not in ("before", "foreground"):
        raise ValueError(f"thin.where {v!r}: 'before' or 'foreground'")
    return v


def save_config_blocks(path: Path, blocks: dict) -> None:
    """Writes the given top-level blocks into the config file (a dict block merged one level deep).
    Only those blocks are rewritten, each on one line; every other line, the comments ("_..." keys)
    and the order stay exactly as they were, so a hand-kept config stays readable and its diff small."""
    text = path.read_text(encoding="utf-8")
    data = json.loads(text)
    for key, value in blocks.items():
        if isinstance(value, dict) and isinstance(data.get(key), dict) and key not in ("mount", "projection"):
            data[key].update(value)
        else:
            data[key] = value
    spans = _top_level_spans(text)

    def compact(v) -> str:
        return json.dumps(v, ensure_ascii=False, separators=(", ", ": "))
    out = text
    for key in sorted((k for k in blocks if k in spans), key=lambda k: spans[k][0], reverse=True):
        a, b = spans[key]
        out = out[:a] + compact(data[key]) + out[b:]
    new = [k for k in blocks if k not in spans]
    if new:
        end = out.rindex("}")
        head = out[:end].rstrip()
        sep = "" if head.endswith("{") else ","
        out = head + sep + ",".join(f"\n  {json.dumps(k, ensure_ascii=False)}: {compact(data[k])}" for k in new) + "\n" + out[end:]
    if json.loads(out) != data:
        raise RuntimeError(f"{path}: writing the blocks back went wrong; the file is left as it was")
    path.write_text(out, encoding="utf-8")


# ---- the lidar on the network -----------------------------------------------------------------
def local_ip_towards(ip: str) -> str | None:
    """The address of this PC that the system would use to reach `ip` (no packet is sent)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect((ip, livox.LIDAR_CMD_PORT))
        return s.getsockname()[0]
    except OSError:
        return None
    finally:
        s.close()


class LidarLink:
    """Finds the Mid-360 and tells it where to send its points (and its IMU): at start, and again
    whenever it has been silent for a while (a power cut on the facade). Runs beside the main loop:
    discovery takes two seconds."""

    def __init__(self, cfg: Mid360Config) -> None:
        self.cfg = cfg
        self.ip = cfg.lidar_ip or None
        self.serial = ""
        self.configured = False
        self.imu_configured = False
        self.attempts = 0
        self.last_try = -1e9
        self._busy = False

    IMU_TRIES = 3

    def due(self, last_packet: float, now: float) -> bool:
        """Configure when the points are silent, and also while they stream but the IMU was not asked
        for yet: the lidar remembers where its points go, so a restarted service finds them flowing
        and would otherwise never ask for the IMU (15-10). Every 10 s at most; the IMU three times."""
        if not self.cfg.configure or self._busy or now - self.last_try < 10.0:
            return False
        silent = last_packet <= 0.0 or now - last_packet > 5.0
        want_imu = self.cfg.imu and not self.imu_configured and self.attempts < self.IMU_TRIES
        return silent or want_imu

    def ensure(self, last_packet: float, now: float) -> None:
        if not self.due(last_packet, now):
            return
        self.last_try = now
        self._busy = True
        threading.Thread(target=self._work, daemon=True, name="mid360-link").start()

    def _work(self) -> None:
        try:
            self.attempts += 1
            if not self.cfg.lidar_ip:
                found = livox.discover(2.0)
                if not found:
                    log.warning("no Mid-360 answered the discovery (cable, power, or the PC not on 192.168.1.x?)")
                    return
                f = found[0]
                if len(found) > 1:
                    log.warning("%d Mid-360s answer; taking %s (%s). Name one in lidar.ip", len(found), f.ip, f.serial)
                self.ip, self.serial = f.ip, f.serial
                log.info("Mid-360 %s at %s", f.serial, f.ip)
            host = self.cfg.host_ip or local_ip_towards(self.ip)
            if not host:
                log.warning("no route to the Mid-360 at %s: give this PC an address on its network", self.ip)
                return
            self.configured = livox.configure(self.ip, host, self.cfg.point_port)
            if self.cfg.imu:
                self.imu_configured = livox.configure_imu(self.ip, host)
        except Exception as e:  # noqa: BLE001
            log.warning("Mid-360: %s", e)
        finally:
            self._busy = False


# ---- ijken: the cursor on day one -----------------------------------------------------------------
class CursorFit:
    """Someone points at spots that can be found on the screens (a corner, the middle where the four
    meet) and the operator clicks the same spot in the live view once the cursor is still. The eye and
    hand offsets of the body model (pointcloud.BodyModel) are then fitted to those samples, applied
    at once, and on request written into the config file."""

    GRID = (np.round(np.arange(-0.02, 0.121, 0.01), 2), np.round(np.arange(0.04, 0.161, 0.01), 2),
            np.round(np.arange(-0.04, 0.061, 0.01), 2))          # eyeForward, eyeBelowTop, handDrop

    def __init__(self, window: float = 1.5, need: int = 4) -> None:
        self.on = False
        self.window, self.need = window, need
        self.recent: deque = deque(maxlen=40)           # (t, head x, y, height, raw hand x, y, z)
        self.last_t = 0.0
        self.samples: list[tuple[np.ndarray, tuple[float, float]]] = []
        self.result: dict | None = None

    def observe(self, body, hand_drop: float, now: float) -> None:
        """Per frame while ijken is on: the head axis, the height and the raw hand of the arm reaching
        furthest towards the glass (whether or not the present offsets put its cursor on the screens)."""
        if not self.on:
            return
        self.last_t = now
        arms = [a for a in (body.arms if body is not None else []) if a.forward >= 0.15]
        if arms:
            hand = max(arms, key=lambda a: a.forward).hand
            self.recent.append((now, np.array([body.x, body.y, body.height, hand[0], hand[1], hand[2] + hand_drop])))

    def ready(self) -> list[np.ndarray]:
        return [v for t, v in self.recent if self.last_t - t <= self.window]

    def sample(self, u: float, v: float) -> bool:
        """The visitor points at (u, v) now: the mean of the last moment's measurements."""
        seen = self.ready()
        if len(seen) < self.need:
            return False
        self.samples.append((np.mean(np.array(seen), axis=0), (float(u), float(v))))
        self.result = None
        return True

    @staticmethod
    def error(samples, screen: Screen, eye_forward: float, eye_below: float, hand_drop: float) -> float:
        err = []
        for s, (u, v) in samples:
            eye = np.array([s[0], s[1] - eye_forward, s[2] - eye_below])
            uv = pointing_uv(eye, s[3:6] - np.array([0.0, 0.0, hand_drop]), screen, min_ahead=0.02)
            err.append(1.0 if uv is None else (uv[0] - u) ** 2 + (uv[1] - v) ** 2)
        return float(math.sqrt(sum(err) / len(err))) if err else 0.0

    def fit(self, screen: Screen, body: BodyModel) -> dict:
        """The eye's height and the hand's drop both move the cursor up and down, so several settings
        fit about equally well: of those, the one nearest to the body model's defaults."""
        before = self.error(self.samples, screen, body.eye_forward, body.eye_below_top, body.hand_drop)
        tried = [(self.error(self.samples, screen, ef, eb, hd), ef, eb, hd)
                 for ef in self.GRID[0] for eb in self.GRID[1] for hd in self.GRID[2]]
        low = min(e for e, *_ in tried)
        d0 = BodyModel()
        best = min((x for x in tried if x[0] <= low + 0.003),
                   key=lambda x: abs(x[1] - d0.eye_forward) + abs(x[2] - d0.eye_below_top) + abs(x[3] - d0.hand_drop))
        self.result = {"before": round(before, 3), "after": round(best[0], 3), "samples": len(self.samples),
                       "eyeForward": float(best[1]), "eyeBelowTop": float(best[2]), "handDrop": float(best[3])}
        return self.result


def save_body(path: Path, body: BodyModel) -> None:
    """Writes the fitted offsets into the "body" block of the config file; the rest stays as it was."""
    save_config_blocks(path, {"body": {"eyeForward": body.eye_forward, "eyeBelowTop": body.eye_below_top,
                                       "handDrop": body.hand_drop}})


class S3Poller:
    """The S3 lidar's touches on the screen glass (its own service, s3.url) as a ground truth next to the
    Mid-360's cursors (Titus 20-10): polled on its own thread, the service takes the newest poll each step.
    u, v as the S3 service gives them on its surface: 0..1 over the image, like the direction page's dot;
    'stuck' tracks (ghosts) are left out (a TU lesson: they are no measurement)."""

    def __init__(self, url: str, hz: float = 20.0, surface: str = "scherm", fetch=None, clock=time.perf_counter) -> None:
        self.url, self.hz, self.surface, self.clock = url, max(1.0, float(hz)), surface, clock
        self._fetch = fetch or self._http
        self._lock = threading.Lock()
        self._latest: tuple[int, float, list] | None = None
        self.seq, self.ok, self.error = 0, False, "not polled yet"
        self._run = True
        self._thread = threading.Thread(target=self._loop, daemon=True, name="s3-poll")
        self._thread.start()

    def _http(self) -> dict:
        with urllib.request.urlopen(self.url, timeout=0.5) as r:
            return json.loads(r.read())

    def tracks_of(self, data: dict) -> list[dict]:
        return [{"id": t.get("id"), "u": round(float(t["u"]), 4), "v": round(float(t["v"]), 4), "confirmed": bool(t.get("confirmed"))}
                for t in data.get("tracks", []) if not t.get("stuck") and t.get("surface", self.surface) == self.surface
                and t.get("u") is not None and t.get("v") is not None]

    def _loop(self) -> None:
        while self._run:
            t0 = self.clock()
            try:
                tracks = self.tracks_of(self._fetch())
                with self._lock:
                    self.seq += 1
                    self._latest = (self.seq, self.clock(), tracks)
                self.ok, self.error = True, ""
            except Exception as e:  # noqa: BLE001 - the S3 service may be off; the cursors go on without it
                self.ok, self.error = False, f"{self.url}: {e}"[:160]
            time.sleep(max(0.0, 1.0 / self.hz - (self.clock() - t0)))

    def latest(self) -> tuple[int, float, list] | None:
        with self._lock:
            return self._latest

    def status(self) -> dict:
        return {"ok": self.ok, "error": self.error, "hz": self.hz, "url": self.url}

    def close(self) -> None:
        self._run = False
        self._thread.join(timeout=1.0)


STILL_DRIFT_M = 0.02            # m: a held cursor's median moves at most this much between the halves of the window
STILL_SPREAD_M = 0.08           # m: ... and 80 % of it lies within this of the median (the hand wandering off)


def cursor_stillness(pts_uv: np.ndarray, size: tuple[float, float] | None = None) -> dict:
    """Whether a cursor held still over a window: the median of the window's first half against its second
    half (a moving hand shows there; the lidar's arm end jumping 2-5 cm from frame to frame averages out),
    and the spread not wider than a hand wandering. In metres on the screen when its size is known (u and v
    alike: 4 % of the screen was 3.8 cm across but 2.2 cm up), else in screen units. 21-10, touch run
    110325: the old rule (80 % within 0.04 of the screen) refused 17 of 21 takes while the S3 had the
    finger still within 1 mm. spread and drift are reported as a share of the screen's width."""
    pts_uv = np.asarray(pts_uv, dtype=float).reshape(-1, 2)
    n = len(pts_uv)
    if n < 5:
        return {"n": n, "still": False}
    scale = np.array(size if size else (1.0, 1.0), dtype=float)
    p = pts_uv * scale
    med = np.median(p, axis=0)
    h = n // 2
    drift = float(np.linalg.norm(np.median(p[:h], axis=0) - np.median(p[h:], axis=0)))
    spread = float(np.percentile(np.linalg.norm(p - med, axis=1), 80))
    return {"n": n, "still": drift <= STILL_DRIFT_M and spread <= STILL_SPREAD_M, "spread": spread / scale[0],
            "drift": drift / scale[0], "median": np.median(pts_uv, axis=0)}


class ShadowCursor:
    """One source's cursor to watch (Titus 19-10: "Kun je de posities van LIDAR en Camera allebei live
    tekenen, zodat ik mee kan kijken?"): its own ArmIntents fed with that source's Body, whoever drives,
    its messages going nowhere; the stillness by cursor-ijken's rule (CursorCal) on its raw cursor."""

    STALE_S = 0.5                     # no update from the source this long: no cursor

    def __init__(self, screen, gestures, correction=None) -> None:
        self.size = (screen.x1 - screen.x0, screen.z1 - screen.z0)
        self.arms = ArmIntents(screen, gestures)
        self.arms.correction = None if correction is None else np.asarray(correction, dtype=float)
        self.buf: deque = deque(maxlen=150)
        self.t = -1e9

    def _primary(self):
        return self.arms.slots[self.arms.primary] if self.arms.primary is not None else None

    def update(self, body, user_id, now: float, ext_override=None) -> None:
        self.arms.update(body, user_id, now, ext_override=ext_override)
        self.t = now
        raw = self.fresh_raw(now)
        if raw is not None:
            self.buf.append((now, np.array(raw, dtype=float)))

    def fresh_raw(self, now: float):
        """The raw cursor when the source saw the arm at `now` (not the value held for lost_after)."""
        a = self._primary()
        return a.raw if a is not None and a.uv is not None and a.raw is not None and a.seen >= now - 1e-9 else None

    def snapshot(self, now: float) -> dict | None:
        a = self._primary()
        if now - self.t > self.STALE_S or a is None or a.uv is None:
            return None
        pts = np.array([p for t, p in self.buf if t >= now - CursorCal.WINDOW])
        out = {"uv": [round(float(v), 4) for v in a.uv], "raw": [round(float(v), 4) for v in a.raw], "n": len(pts)}
        if len(pts) >= 5:
            st = cursor_stillness(pts, self.size)
            out.update(still=st["still"], spread=round(st["spread"], 3))
        return out


class CursorCal:
    """The script 'cursor-ijken' (Titus 19-10: calibrate 1:1 on the screen itself, without clicking): per
    dot the uncorrected cursor of the take's last 2 s; when it held still (cursor_stillness), one sample
    (dot, median). Not when only the S3 says the finger held still: on 21-10 (110325) that added the takes
    whose lidar cursor jumped 11-28 % of the screen, and the fit got worse (3.5 -> 8.9 %). fit(): the affine
    correction A (2x3, u,v <- A @ (u,v,1)) by least squares, with the error per dot before and after; it
    applies whatever mode drives the cursor. size: the screen's width and height in metres."""

    WINDOW = 2.0

    def __init__(self, size: tuple[float, float] | None = None) -> None:
        self.size = size
        self.samples: list[tuple[tuple[float, float], np.ndarray]] = []
        self.buf: deque = deque(maxlen=200)
        self.target: tuple[float, float] | None = None
        self.result: dict | None = None
        self.last_note = ""

    def begin(self, target) -> None:
        self.target = (float(target[0]), float(target[1])) if target else None
        self.buf.clear()

    def observe(self, now: float, uv) -> None:
        if self.target is not None and uv is not None:
            self.buf.append((now, np.array(uv, dtype=float)))

    def stillness(self, t_end: float) -> dict:
        return cursor_stillness(np.array([p for t, p in self.buf if t >= t_end - self.WINDOW]), self.size)

    def end(self, t_end: float) -> str:
        target, self.target = self.target, None
        if target is None:
            return ""
        st = self.stillness(t_end)
        if st["n"] < 5:
            self.last_note = f"niet genoeg cursor gezien ({st['n']} in de laatste {self.WINDOW:.0f} s)"
        elif not st["still"]:
            self.last_note = f"niet stil genoeg (cursor {st['spread'] * 100:.0f} % van het scherm)"
        else:
            self.samples.append((target, st["median"]))
            self.last_note = f"cursor: punt {len(self.samples)} genomen"
        return self.last_note

    def live(self, now: float) -> dict | None:
        if self.target is None:
            return None
        st = self.stillness(now)
        return {"n": st["n"], "still": st["still"], "spread": round(st.get("spread", 0.0), 3)}

    def fit(self) -> dict:
        if len(self.samples) < 4:
            raise RuntimeError(f"{len(self.samples)} cursorpunten, minstens 4 nodig")
        T = np.array([t for t, _ in self.samples])
        M = np.array([m for _, m in self.samples])
        X = np.c_[M, np.ones(len(M))]
        A = np.linalg.lstsq(X, T, rcond=None)[0].T            # 2x3
        after = np.linalg.norm(X @ A.T - T, axis=1)
        before = np.linalg.norm(M - T, axis=1)
        self.result = {"affine": [[round(float(v), 5) for v in row] for row in A], "samples": len(self.samples),
                       "before": round(float(before.mean()), 3), "after": round(float(after.mean()), 3),
                       "perDot": [{"dot": [round(t[0], 2), round(t[1], 2)], "before": round(float(b), 3), "after": round(float(a), 3)}
                                  for t, b, a in zip(T, before, after)]}
        return self.result

    def snapshot(self, now: float) -> dict:
        return {"samples": len(self.samples), "result": self.result, "note": self.last_note, "live": self.live(now)}


# ---- camera calibration: correspondences from still postures, the latency from a slow wave ----------
CAMCAL_LIDAR_TOL = 0.06          # m: a held lidar hand/head lies within this of its median
CAMCAL_CAM_TOL = 0.01            # share of the image width for the fingertip/head
CAMCAL_INLIERS = 0.6             # share of a take's last seconds that must lie within those
CAMCAL_WINDOW = 3.0              # s: the end of a take that counts (the takes last 5 s: 2 s to get there)
CURSORCAL_MARGIN = 0.35          # share of the screens: how far off an uncorrected cursor may be during cursor-ijken
HANDS_HOLD_S = 1.0               # s: the camera's hand model keeps running this long after the lidar last saw an arm


class CamCal:
    """Collects while the 'ijken-camera' script runs. Per take the last 2 s of the lidar's hand (or head)
    and the camera's fingertip (or head); at the end of the take one correspondence when both held still:
    at least 60 % of the samples within 6 cm (lidar) and 1 % of the image width (camera) of their median,
    and the correspondence is the median of those. (19-10: the maximum distance to the mean let one
    stray sample reject nearly every take.) During 'zwaai-langzaam' the fingertip x and a fresh lidar
    hand (the newest frame alone, at the time of its points) are kept for the latency."""

    def __init__(self) -> None:
        self.on = False
        self.samples: list = []                  # calibration.Correspondence
        self.label = ""
        self.lidar: deque = deque(maxlen=200)    # (t, kind, world (3,))
        self.cam: deque = deque(maxlen=400)      # (t_read, kind, pixel (2,))
        self.wave_cam: list[tuple[float, float]] = []
        self.wave_lidar: list[tuple[float, np.ndarray]] = []
        self.wave_tip: np.ndarray | None = None  # the waving fingertip of the previous frame (pixel)
        self.result: Projection | None = None
        self.saved = False                       # the samples/result are in the config (camcal_save)
        self.latency: float | None = None
        self.last_note = ""
        self.size: tuple[int, int] | None = None

    def begin(self, label: str) -> None:
        self.label = label
        self.lidar.clear()
        self.cam.clear()
        if label == "zwaai-langzaam":
            self.wave_cam, self.wave_lidar, self.wave_tip = [], [], None

    def end(self, t_end: float, width: int) -> str:
        label, self.label = self.label, ""
        if label not in ("ijk-hand", "ijk-hoofd"):
            return ""
        kind = "index" if label == "ijk-hand" else "head"
        L = [(t, w) for t, k, w in self.lidar if k == kind and t >= t_end - CAMCAL_WINDOW]
        C = [(t, p) for t, k, p in self.cam if k == kind and t >= t_end - CAMCAL_WINDOW]
        if len(L) < 5 or len(C) < 10:
            self.last_note = f"niet genoeg gezien ({len(L)} lidar, {len(C)} camera in de laatste {CAMCAL_WINDOW:.0f} s)"
            return self.last_note
        W = np.array([w for _, w in L])
        P = np.array([p for _, p in C])
        st = self.stillness(W, P, width)
        if not st["still"]:
            self.last_note = (f"niet stil genoeg (lidar {st['lidarCm']:.0f} cm, vinger {st['fingerPx']:.0f} px; "
                              f"{st['lidarIn']:.0%} en {st['camIn']:.0%} binnen {CAMCAL_LIDAR_TOL * 100:.0f} cm en "
                              f"{CAMCAL_CAM_TOL * width:.0f} px, nodig {CAMCAL_INLIERS:.0%})")
            return self.last_note
        from .calibration import Correspondence
        speed = st["lidarCm"] / 100.0 / 2.0
        self.samples.append(Correspondence(t_end, st["lidar"], st["finger"], kind, speed))
        self.result = None
        self.saved = False
        self.last_note = f"{kind}: punt {len(self.samples)} genomen"
        return self.last_note

    @staticmethod
    def stillness(W: np.ndarray, P: np.ndarray, width: int) -> dict:
        """Median, the 80th percentile of the distances to it, and the share within the tolerance, for the
        lidar points W (m) and the camera points P (px); the medians of the samples within."""
        wm, pm = np.median(W, axis=0), np.median(P, axis=0)
        wd, pd = np.linalg.norm(W - wm, axis=1), np.linalg.norm(P - pm, axis=1)
        win, pin = wd <= CAMCAL_LIDAR_TOL, pd <= CAMCAL_CAM_TOL * width
        return {"still": bool(win.mean() >= CAMCAL_INLIERS and pin.mean() >= CAMCAL_INLIERS),
                "lidarCm": float(np.percentile(wd, 80)) * 100, "fingerPx": float(np.percentile(pd, 80)),
                "lidarIn": float(win.mean()), "camIn": float(pin.mean()),
                "lidar": np.median(W[win], axis=0) if win.any() else wm, "finger": np.median(P[pin], axis=0) if pin.any() else pm}

    def live(self) -> dict | None:
        """The running take's stillness over its last CAMCAL_WINDOW s, for the direction page."""
        if self.label not in ("ijk-hand", "ijk-hoofd"):
            return None
        if not self.lidar or not self.cam:
            return {"lidar": len(self.lidar), "camera": len(self.cam)}
        kind = "index" if self.label == "ijk-hand" else "head"
        t_end = max(self.lidar[-1][0], self.cam[-1][0])
        W = [w for t, k, w in self.lidar if k == kind and t >= t_end - CAMCAL_WINDOW]
        P = [p for t, k, p in self.cam if k == kind and t >= t_end - CAMCAL_WINDOW]
        if len(W) < 3 or len(P) < 3:
            return {"lidar": len(W), "camera": len(P)}
        st = self.stillness(np.array(W), np.array(P), (self.size or (1920, 1080))[0])
        return {"lidar": len(W), "camera": len(P), "still": st["still"], "lidarCm": round(st["lidarCm"], 1),
                "fingerPx": round(st["fingerPx"]), "lidarIn": round(st["lidarIn"], 2), "camIn": round(st["camIn"], 2)}

    def snapshot(self) -> dict:
        r = self.result
        return {"on": self.on, "live": self.live(), "samples": len(self.samples), "byKind": {k: sum(1 for c in self.samples if c.kind == k) for k in ("index", "head")},
                "rms": None if r is None else round(r.rms_px, 1), "rmsByKind": None if r is None else r.rms_by_kind,
                "inliers": None if r is None else r.inliers, "checks": None if r is None else r.checks,
                "latencyS": self.latency, "note": self.last_note, "label": self.label,
                "wave": {"camera": len(self.wave_cam), "lidar": len(self.wave_lidar)},
                # samples or a fit that are in no config: a restart would lose them (21-10, 123659)
                "unsaved": bool(self.samples or r is not None) and not self.saved}

    def dump(self) -> dict:
        """Everything a fit needs, for camcal.json beside a recording."""
        return {"size": list(self.size) if self.size else None, "latencyS": self.latency,
                "correspondences": [{"t": round(c.t, 4), "kind": c.kind, "world": [round(float(v), 4) for v in c.world],
                                     "pixel": [round(float(v), 1) for v in c.pixel], "speed": round(float(c.speed), 4)}
                                    for c in self.samples]}


def pointing_arm(arms, previous=None):
    """The arm of a take's held pointing hand: among the arms reaching forward (> 0.15 m, >= 10 points),
    the one whose hand lies nearest the previous frame's, within 0.25 m, or None when none does (the
    frame is skipped); the first frame of a take takes the highest hand. 19-10: the pointing arm was in
    only half of the frames, the others offered a 3-9 point stub or the other arm, and taking one of
    those spread the samples over 67-107 cm."""
    cands = [a for a in arms if a.forward > 0.15 and a.points >= 10]
    if not cands:
        return None
    if previous is not None:
        near = min(cands, key=lambda a: float(np.linalg.norm(a.hand - previous)))
        return near if float(np.linalg.norm(near.hand - previous)) <= 0.25 else None
    return max(cands, key=lambda a: float(a.hand[2]))


def fingertips(person, min_visibility: float) -> list[np.ndarray]:
    """The index fingertips for the camera calibration: the whole-body model's, one source in every frame
    (20-10, S3 benchmark: the hand model's lay 250-550 px from the touch, the body model's 94-100 px; with
    the 1873 fingertips it then gives, the lab's fit had an index rms of 51 px, where it had none)."""
    return [p for p in (person.xy("r_index", min_visibility), person.xy("l_index", min_visibility)) if p is not None]


def held_point(points: list[np.ndarray], previous=None, reach: float = 60.0) -> np.ndarray | None:
    """The point nearest the previous frame's, within `reach` px, or None (the frame is skipped); the
    first frame of a take takes the highest (smallest y)."""
    if previous is not None:
        near = min(points, key=lambda p: float(np.linalg.norm(p - previous)))
        return near if float(np.linalg.norm(near - previous)) <= reach else None
    return min(points, key=lambda p: p[1])


# ---- the service --------------------------------------------------------------------------------
@dataclass
class Person:
    """A track in the shape the engagement model takes a radar target."""
    x: float
    y: float
    speed: float

    @property
    def distance(self) -> float:
        return math.hypot(self.x, self.y)


def _r(v, nd=3):
    return None if v is None else round(float(v), nd)


def _rl(v, nd=3):
    return None if v is None else [round(float(x), nd) for x in v]


class Mid360Service:
    def __init__(self, cfg: Mid360Config, source, install: str = "", osc: OscOut | None = None,
                 telemetry: Telemetry | None = None, link: LidarLink | None = None, sim=None,
                 config_path: Path | None = None, camera=None, imu=None, s3=None, room_file: Path | None = None) -> None:
        self.cfg, self.source, self.install = cfg, source, install
        # the learnt room, kept on disk (live only): a restart, or the lidar coming back, no longer takes in
        # whoever is in view during the fast first seconds (22-10: Titus in the chair after five restarts)
        self.room_file = room_file
        self._room_kept = self._load_room() if room_file is not None else None
        self.room = {"restored": False, "suspect": None, "saved": None}
        self._room_empty_since: float | None = None
        self._room_saved_at: float | None = None
        self._room_checked = False
        self._gate_at: float | None = None             # when the room rules' switch last looked (GATE_CHECK_S)
        self._gate_suspect = 0
        self._gate_room: tuple | None = None           # (Background, its room when learnt): only that room counts there
        self._furn: dict[int, tuple[float, float, float]] = {}   # track id -> (since, x, y): looks like an object (_furniture)
        self._furn_ids: set[int] = set()               # ... for FURNITURE_S: not counted as a person now
        self._cam_at = -1e9                            # when the newest observation of the calibrated camera came in
        self.config_path = config_path
        self.camera, self.imu = camera, imu
        self.s3 = s3
        self._s3_seq = 0
        self.s3_last: tuple[float, list] | None = None         # (tProc, tracks) of the newest S3 poll
        self.touch_last: tuple[float, float, float, str] | None = None   # (tProc, u, v, type) on the page
        self.cursor_prev: np.ndarray | None = None   # the correction before a new cursor-ijken (for its ring)
        self.calib = CursorFit()
        self.camcal = CamCal()
        self.cursorcal = CursorCal(self._screen_size())
        self._build_pipeline()
        self.osc = osc if osc is not None else OscOut(cfg.osc[0][0], [p for _, p in cfg.osc], cfg.osc_rate,
                                                      coalesce=MID360_COALESCE)
        self.osc.sink = self._osc_sink
        self.replay_osc = None                   # replay: where the sent messages go
        self.trace_sink = None                   # replay: where the trace rows go
        self.telemetry = telemetry if telemetry is not None else Telemetry(cfg.telemetry, cfg.instance)
        self.link = link
        self.sim = sim
        self.lock = threading.Lock()
        self.commands: deque = deque()
        self.result = None
        self.frame = None
        self.raw_frames: deque = deque(maxlen=10)    # raw sensor frames for the floor fit and /raw.json
        self.thin = cfg.thin_keep                    # the share the pipeline keeps now (the page can switch it)
        self.events: deque = deque(maxlen=14)
        self.strip: deque = deque()                  # (t, present, pushed, grabbed, zoom, label): the last 5 s
        self.frames = 0
        self.fps = 0.0
        self._fps_t, self._fps_n = 0.0, 0
        self.last_frame = 0.0
        self.step_ms = 0.0
        self.hb_osc = 0.0
        self.hb_tel = 0.0
        self.dead_since: float | None = None
        self.alarmed = False
        self.started = 0.0
        self._quiet = False
        self._osc_count = 0
        self.driver = "lidar"
        self.session = None
        self.take: dict | None = None
        self.touches: dict[str, np.ndarray] = {}     # montage: sensor coordinates of the fist per label
        self._touch_buf: deque = deque(maxlen=60)
        self.mountfit: dict | None = None
        self.last_obs = None
        self._cam_seen: deque = deque(maxlen=60)     # (t, found) for the detection share over 2 s
        self.focus: tuple[int, int, int, int] | None = None
        self._hands_until = -1e9
        self.lens = Lens.from_config(cfg.camera)     # None until a chessboard lens calibration is in the config
        self.cam_other: tuple[int, int] | None = None  # the size of a camera that is not the calibrated one
        self.last_report: str | None = None
        self.boot = datetime.now().isoformat(timespec="seconds")   # a page loaded before this reloads itself

    # ---- building -------------------------------------------------------------------------------
    def _build_pipeline(self) -> None:
        cfg = self.cfg
        self.pipeline = Pipeline(cfg.mount, cfg.roi, Background(cfg.roi, **cfg.background), Tracker(),
                                 model=cfg.body, accumulate=cfg.accumulate)
        c = Config()
        c.zone_x, c.zone_y_min, c.zone_y_max = cfg.zone
        c.engage_within = cfg.engage_within
        self.engage = Engagement(c)
        self.arms = ArmIntents(cfg.screen, cfg.gestures)
        if cfg.cursor_affine is not None:
            self.arms.correction = np.asarray(cfg.cursor_affine, dtype=float)
        self.shadows = {src: ShadowCursor(cfg.screen, cfg.gestures, cfg.cursor_affine) for src in ("lidar", "camera")}
        self.fusion = self._make_fusion()
        # _furniture's state is per track id of this tracker, and a recording starts (record_start) like its replay's
        # new service: without a camera observation, until the next one comes in
        self._furn, self._furn_ids, self._cam_at = {}, set(), -1e9

    def _make_fusion(self) -> BodyFusion | None:
        proj = self.cfg.projection
        if proj is None:
            return None
        f = BodyFusion(proj, self.cfg.fusion, mount_hash(self.cfg.mount), self.cfg.mount.t)
        if not f.valid:
            log.warning("the camera projection was made for mount %s, this mount is %s: no fusion until the camera "
                        "is calibrated again", proj.mount_hash, mount_hash(self.cfg.mount))
        return f

    # ---- the command queue --------------------------------------------------------------------------
    def post(self, fn, wait: bool = False, timeout: float = 3.0):
        """Runs `fn(now)` on the main loop (at the start of the next step). With `wait`, the HTTP thread
        gets its result (or its exception) back."""
        box: dict = {}
        done = threading.Event()

        def run(now):
            try:
                box["result"] = fn(now)
            except Exception as e:  # noqa: BLE001
                box["error"] = e
            finally:
                done.set()
        self.commands.append(run)
        if not wait:
            return None
        if not done.wait(timeout):
            raise TimeoutError("the main loop did not take the command (is the service running?)")
        if "error" in box:
            raise box["error"]
        return box.get("result")

    def _run_commands(self, now: float) -> None:
        while self.commands:
            self.commands.popleft()(now)

    # ---- the loop step ----------------------------------------------------------------------------------
    def step(self, now: float, cam_obs=None) -> list:
        """One pass at loop time `now`: the newest lidar frame, or (with `cam_obs`) one camera
        observation; then the heartbeat, the health and the merged OSC. Reads no clock of its own except
        to time itself. Returns the messages handed to the OSC output."""
        self._run_commands(now)
        self._take_s3()
        msgs: list = []
        processed = None
        sent_before = self._osc_count
        if cam_obs is not None:
            msgs += self._on_camera(cam_obs, now)
            processed = ("camera", cam_obs.t_read, cam_obs.seq)
        else:
            if self.link is not None:
                self.link.ensure(self.source.last_packet, now)
            frame = self.source.latest()
            if frame is not None:
                msgs += self._on_lidar(frame, now)
                self.frames += 1
                processed = ("lidar", frame.t, self.frames)
            elif not self._quiet and self.last_frame and now - self.last_frame > 1.0:
                # the lidar fell silent: nobody can be pointing, and after a while nobody is there either
                self._quiet = True
                msgs += self.arms.update(None, None, now)
                if self.cfg.presence:
                    msgs += self.engage.update([None, None, None], now)
        for addr, args in msgs:
            if addr in EVENTS:
                self.events.append((round(now - self.started, 1), addr, [a if isinstance(a, str) else round(float(a), 3) for a in args]))
        alive = self.source.last_packet > 0 and now - self.source.last_packet <= 1.0
        if now - self.hb_osc >= 1.0:
            self.hb_osc = now
            msgs.append(("/sensors/heartbeat", [round(self.fps, 1), 1 if alive else 0, self.engage.state]))
        self._health(now, alive)
        if msgs:
            self.osc.send(msgs, now)
        self.osc.flush(now)
        self._strip(now, msgs)
        if self.session is not None and (processed is not None or self._osc_count != sent_before):
            kind, t, seq = processed if processed is not None else ("tick", now, 0)
            self.session.input(now, kind, t, seq)
        return msgs

    def _osc_sink(self, t: float, addr: str, args: list) -> None:
        self._osc_count += 1
        if self.session is not None:
            self.session.osc(t, addr, args)
        if self.replay_osc is not None:
            self.replay_osc(t, addr, args)

    FRONT_BEHIND = 0.15        # m: a track this much behind the user ...
    FRONT_SIDE = 0.60          # ... and within this sideways of him is not seen by the engagement

    def _front_only(self, tracks, hide=()) -> list:
        """One person operates the screen (Titus 21-10: "de lidar mag alles achter de voorste persoon
        negeren"): while there is a user, the engagement sees no track behind him, so it never switches to
        whatever stands behind (a chair that took over his track id, someone waiting). Behind the user, not
        behind the front-most track: an arm against the glass is sometimes a short track of its own in front
        of him, and then he dropped out (121727: 16 switches instead of 0). `hide`: ids of tracks that are no
        person (_furniture): not seen at all, so they hide nobody either."""
        if hide:
            tracks = [None if t is not None and t.id in hide else t for t in tracks]
        u = self.engage.user
        cur = tracks[u] if 0 <= u < len(tracks) and self.engage.state in ("engaged", "active") else None
        out = []
        for t in tracks:
            behind = (t is not None and cur is not None and t is not cur and t.y > cur.y + self.FRONT_BEHIND
                      and abs(t.x - cur.x) < self.FRONT_SIDE)
            out.append(None if t is None or behind else Person(t.x, t.y, t.speed))
        return out

    def _camera_sees_head(self, track, now: float) -> bool | None:
        """Whether the camera sees a head where `track`'s head projects: True when a camera person's head is within
        BodyFusion.choose_person's limit of it, False when the camera layer (a projection for this mount, the calibrated
        camera, an observation younger than fusion.camTimeoutS) looked there and saw no one, None when it cannot tell
        (no such camera, the head behind it, or not within FURNITURE_MARGIN inside the crop the pose ran in). By the
        observation's own arrival: BodyFusion.cam_t only moves when a person was matched."""
        f, obs = self.fusion, self.last_obs
        if f is None or not f.valid or obs is None or self.cam_other is not None or track.body is None:
            return None
        if not 0.0 <= now - self._cam_at <= f.cfg.cam_timeout_s:
            return None
        px, depth = f.proj.project(np.array([track.x, track.y, track.body.height - 0.11]))
        if depth[0] <= 0:
            return None
        hx, hy = px[0] if self.lens is None else self.lens.distort(px, obs.width, obs.height)[0]   # the crop is unrectified
        x0, y0, x1, y1 = obs.crop if obs.crop else (0, 0, obs.width, obs.height)
        mx, my = FURNITURE_MARGIN * (x1 - x0), FURNITURE_MARGIN * (y1 - y0)
        if not (x0 + mx <= hx <= x1 - mx and y0 + my <= hy <= y1 - my):
            return None
        return f.choose_person(obs.persons, (track.x, track.y), track.body.height) is not None

    def _furniture(self, tracks, now: float) -> set[int]:
        """The ids of the tracks that are a free-standing object now: for FURNITURE_S no arm, within FURNITURE_STILL_M of
        where the count began, and the camera saw no head where its head projects (_camera_sees_head False). An arm, a
        step, a camera head, a body taller than FURNITURE_MAX_H, or a camera that cannot tell ends it at once; a camera
        that only stalls, after it was hidden, for longer than FURNITURE_STALL_S."""
        live = set()
        for t in tracks:
            if t is None or t.body is None:
                continue
            live.add(t.id)
            st = self._furn.get(t.id)
            seen = self._camera_sees_head(t, now)
            f = self.fusion
            stalled = (seen is None and st is not None and now - st[0] >= FURNITURE_S and f is not None and f.valid
                       and self.cam_other is None and f.cfg.cam_timeout_s < now - self._cam_at <= FURNITURE_STALL_S)
            if (t.body.height > FURNITURE_MAX_H or any(a.points >= FURNITURE_ARM_POINTS for a in t.body.arms)
                    or (st is not None and math.hypot(t.x - st[1], t.y - st[2]) > FURNITURE_STILL_M)
                    or (seen is not False and not stalled)):
                self._furn.pop(t.id, None)
            elif st is None:
                self._furn[t.id] = (now, t.x, t.y)
        for k in [k for k in self._furn if k not in live]:
            del self._furn[k]
        return {k for k, (since, _, _) in self._furn.items() if now - since >= FURNITURE_S}

    def _engaged(self):
        res = self.result
        if res is None:
            return None
        track = res.tracks[self.engage.user] if 0 <= self.engage.user < len(res.tracks) else None
        if track is None or self.engage.state not in ("engaged", "active"):
            return None
        return track

    def _set_driver(self, driver: str, now: float) -> None:
        if driver != self.driver:
            log.info("cursor driven by the %s from now on", "camera" if driver == "camera" else "lidar")
            self.driver = driver
            self.arms.reset_smoothing()

    def _load_room(self) -> dict | None:
        f = self.room_file
        if f is None or not f.exists():
            return None
        try:
            d = np.load(f)
            if str(d["mountHash"]) != mount_hash(self.cfg.mount):
                log.info("the kept room %s belongs to mount %s: learning the room", f.name, d["mountHash"])
                return None
            return {"occ": d["occ"], "voxel": float(d["voxel"]), "lo": d["lo"], "shape": tuple(int(v) for v in d["shape"]),
                    "started": None, "last": None, "saved": str(d["saved"])}
        except (OSError, KeyError, ValueError) as e:
            log.warning("could not read the kept room %s: %s", f, e)
            return None

    def _room_suspect(self) -> int:
        """Room voxels at head height in front of the screens: none in a room learnt empty (0-1 in eight rooms at the
        desk), 32-33 where the fast first seconds took in someone in the chair (145642, 150901)."""
        sc = self.cfg.screen
        return self.pipeline.background.occupied((sc.x0 - 0.5, ROOM_BOX_Y[0], ROOM_BOX_Z[0]), (sc.x1 + 0.5, ROOM_BOX_Y[1], ROOM_BOX_Z[1]))

    def _gate_count(self) -> int:
        """The room rules' switch (Tracker.room_gate): room voxels at head height in front of the screens and over the
        engagement zone (the street's reaches 2.5 m from the glass, ROOM_BOX 1.6: someone the warm-up took in at 2.1 m
        was absorbed with the rules on), but only those the room held when it was learnt: something the rules took in
        since (a board at a pillar, street simulator) switched them off for good, and its leftovers then kept the
        phantom behind it alive (v3 review 26-10)."""
        bg = self.pipeline.background
        sc, (zx, _, zy1) = self.cfg.screen, self.cfg.zone
        lo = (min(sc.x0 - 0.5, -zx), ROOM_BOX_Y[0], ROOM_BOX_Z[0])
        hi = (max(sc.x1 + 0.5, zx), max(ROOM_BOX_Y[1], zy1), ROOM_BOX_Z[1])
        c = [bg.lo[k] + (np.arange(bg.shape[k]) + 0.5) * bg.voxel for k in range(3)]
        sel = [(c[k] >= lo[k]) & (c[k] <= hi[k]) for k in range(3)]
        return int(((bg.occ >= bg.threshold) & self._gate_room[1])[np.ix_(*sel)].sum())

    def _keep_room(self, res, now: float) -> None:
        """After the fast first seconds: check the room once; then keep it on disk when it is clean and nobody was
        tracked for ROOM_EMPTY_S, at most every ROOM_SAVE_S. A free-standing object (_furniture) is nobody, as long as
        a track is left for someone else: the chair pushed into open space kept the room from being kept for as long
        as it stood there (Titus 02-11: keep the room, never learn the chair). Its protection (protectRadius) freezes
        its column: nothing of it is added to the room, and what was room there before stays. With every slot taken by
        objects someone else gets no track, so no protection, and the room learns him: then it is not kept."""
        bg = self.pipeline.background
        if bg.learning(now):
            self._room_checked = False
            self._room_empty_since = None                # nobody tracked says nothing yet: 5 s from the end of the warm-up
            return
        if not self._room_checked:
            self._room_checked = True
            self.room["suspect"] = n = self._room_suspect()
            if n >= ROOM_SUSPECT:
                log.warning("the room just learnt holds something at head height in front of the screens (%d voxels): "
                            "someone was in view; step out of view and reset the room", n)
        if self.room_file is None:
            return
        full = all(s is not None for s in self.pipeline.tracker.slots)
        if any(t is not None and (full or t.id not in self._furn_ids) for t in res.tracks):
            self._room_empty_since = None
            return
        self._room_empty_since = self._room_empty_since if self._room_empty_since is not None else now
        if now - self._room_empty_since < ROOM_EMPTY_S or (self._room_saved_at is not None and now - self._room_saved_at < ROOM_SAVE_S):
            return
        self._room_saved_at = now
        self.room["suspect"] = n = self._room_suspect()
        if n >= ROOM_SUSPECT:
            return
        saved = datetime.now().isoformat(timespec="seconds")
        tmp = self.room_file.with_name(self.room_file.stem + ".tmp.npz")
        try:
            np.savez(tmp, occ=bg.occ, voxel=bg.voxel, lo=bg.lo, shape=np.array(bg.shape), mountHash=mount_hash(self.cfg.mount),
                     saved=saved)
            tmp.replace(self.room_file)
            self.room["saved"] = saved
        except OSError as e:
            log.warning("could not keep the room in %s: %s", self.room_file, e)

    def _on_lidar(self, frame, now: float) -> list:
        t0 = time.perf_counter()
        msgs: list = []
        if self._room_kept is not None:              # the first frame: take over the kept room as of now
            kept, self._room_kept = self._room_kept, None
            if self.pipeline.background.restore(kept, now):
                self.room["restored"] = True
                log.info("took over the room kept at %s (%s)", kept["saved"], self.room_file.name)
            else:
                log.info("the kept room was learnt on another grid: learning the room")
        self.raw_frames.append(frame.xyz)                # all points: the floor fit measures geometry, not hands
        bg = self.pipeline.background                    # the room rules only in a room learnt empty (Tracker.room_gate)
        if not bg.learning(now) and (self._gate_room is None or self._gate_room[0] is not bg):
            self._gate_room, self._gate_at = (bg, bg.occ >= bg.threshold), None     # learnt, restored or relearnt
        if not bg.learning(now) and (self._gate_at is None or not 0.0 <= now - self._gate_at < GATE_CHECK_S):
            self._gate_at, self._gate_suspect = now, self._gate_count()
        self.pipeline.tracker.room_gate = bg.learning(now) or self._gate_suspect < ROOM_SUSPECT
        if self.cfg.thin_where == "foreground":
            res = self.pipeline.process(frame.xyz, now, frame.times, thin_keep=self.thin, seed=frame.timestamp_ns)
        else:
            xyz, times = thin(frame.xyz, frame.times, self.thin, frame.timestamp_ns)
            res = self.pipeline.process(xyz, now, times)
        self._furn_ids = self._furniture(res.tracks, now)
        self._keep_room(res, now)                        # after _furniture: an object counts as nobody there
        persons = self._front_only(res.tracks, self._furn_ids)
        em = self.engage.update(persons, now, hands_present=self.arms.present)
        if self.cfg.presence:
            msgs += em
        with self.lock:
            self.result, self.frame = res, frame
        track = self._engaged()
        body = track.body if track is not None else None
        if self.fusion is not None and body is not None:
            self.fusion.update_lidar(body, res.t_mid if res.t_mid is not None else now)
        if self.driver == "camera" and (self.cfg.fusion.drive != "camera"
                                        or not (self.fusion is not None and self.fusion.camera_fresh(now))):
            self._set_driver("lidar", now)
        if self.cfg.gestures_on and self.driver == "lidar":
            msgs += self.arms.update(body, track.id if track is not None else None, now)
            self.cursorcal.observe(now, self.arms.primary_raw0(now))
        if self.cfg.gestures_on:
            self.shadows["lidar"].update(body, track.id if track is not None else None, now)
        self.calib.observe(body, self.cfg.body.hand_drop, now)
        self._collect_lidar(res, track, now)
        if self.camera is not None:
            self.camera.set_idle(track is None and not self.camcal.on and not any(t is not None for t in res.tracks))
            # anyone with an arm out, not only the engaged user: engagement may still be coming, and the
            # hand model must be warm by then
            if self.camcal.on or any(t is not None and t.body is not None and t.body.arms for t in res.tracks):
                self._hands_until = now + HANDS_HOLD_S
            if hasattr(self.camera, "set_hands"):
                self.camera.set_hands(now < self._hands_until)
        self._fps_n += 1
        if now - self._fps_t >= 1.0:
            self.fps = self._fps_n / max(now - self._fps_t, 1e-3) if self._fps_t else 0.0
            self._fps_t, self._fps_n = now, 0
        self.last_frame = now
        self._quiet = False
        self.step_ms = 1000.0 * (time.perf_counter() - t0)
        self._trace("lidar", now, track, msgs)
        return msgs

    def camera_size(self) -> tuple[int, int]:
        """The (rotated) image size the camera layer is calibrated for: the lens's, else the config's."""
        if self.lens is not None:
            return tuple(int(v) for v in self.lens.size)
        c = self.cfg.camera
        return (c.height, c.width) if c.rotation in ("cw", "ccw") else (c.width, c.height)

    def _screen_size(self) -> tuple[float, float]:
        sc = self.cfg.screen
        return (sc.x1 - sc.x0, sc.z1 - sc.z0)

    def _take_s3(self) -> None:
        got = self.s3.latest() if self.s3 is not None else None
        if got is None or got[0] == self._s3_seq:
            return
        self._s3_seq, t, tracks = got
        self.s3_last = (t, tracks)
        if self.session is not None:
            self.session.s3({"tProc": round(t, 6), "tracks": tracks})

    def touch_event(self, now: float, body: dict) -> dict:
        """A touch on the direction page (the CTouch is a touchscreen): where the finger really is, a second
        ground truth next to the S3 that also checks where the page put the dot."""
        kind = str(body.get("type", "move"))
        if kind not in ("down", "move", "up"):
            raise ValueError("type: down | move | up")
        u, v = min(1.0, max(0.0, float(body["u"]))), min(1.0, max(0.0, float(body["v"])))
        self.touch_last = (now, u, v, kind)
        if self.session is not None:
            self.session.touch({"tProc": round(now, 6), "u": round(u, 4), "v": round(v, 4), "type": kind,
                                "label": self.take["label"] if self.take else None})
        return {"ok": True}

    def user_pose(self) -> dict | None:
        """Where the engaged visitor sits, for the direction page (Titus 21-10): the eye's distance to the glass,
        how high the crown is in the lidar's band (+52 degrees is its edge: beyond it the head is cut, the eye
        comes out low and the cursor high; 113332 at 1.1 m: 7 cm), and the lever eye -> glass / eye -> hand
        (a centimetre of hand error is that many on the screen)."""
        track = self._engaged()
        if track is None or track.body is None:
            return None
        b = track.body
        R, t = np.asarray(self.cfg.mount.rows, dtype=float), np.asarray(self.cfg.mount.t, dtype=float)
        s = R.T @ (np.array([b.x, b.y, b.height]) - t)
        out = {"eyeY": round(float(b.eye[1]), 3), "headElevDeg": round(math.degrees(math.atan2(s[2], math.hypot(s[0], s[1]))), 1),
               "lever": None}
        a = self.arms.slots[self.arms.primary] if self.arms.primary is not None else None
        if a is not None and a.hand is not None and a.uv is not None:
            out["lever"] = round(float(b.eye[1]) / max(0.05, float(b.eye[1] - a.hand[1])), 2)
        return out

    def _truths(self, now: float) -> dict:
        """cursors.s3 and cursors.touch for /state: fresh ones only; and while a cursor-ijken runs without a
        correction, cursors.prev: the lidar's cursor with the correction it had before."""
        out: dict = {"s3": None, "touch": None, "prev": None}
        lidar = self.shadows["lidar"].snapshot(now)
        if self.cursor_prev is not None and self.cfg.cursor_affine is None and lidar is not None:
            u, v = self.cursor_prev @ np.array([lidar["uv"][0], lidar["uv"][1], 1.0])
            out["prev"] = {"uv": [round(float(u), 4), round(float(v), 4)]}
        if self.s3_last is not None and now - self.s3_last[0] <= 0.5 and self.s3_last[1]:
            tr = self.s3_last[1]
            first = next((t for t in tr if t["confirmed"]), tr[0])
            out["s3"] = {"uv": [first["u"], first["v"]], "n": len(tr), "age": round(now - self.s3_last[0], 3),
                         "tracks": [[t["u"], t["v"], t["confirmed"]] for t in tr]}
        # a finger held still on the glass sends nothing after 'down': it stays until 'up' (or 30 s), and an
        # 'up' shows for a second (21-10: with only the last second, a held touch vanished from /state)
        if self.touch_last is not None:
            t, u, v, kind = self.touch_last
            if now - t <= (1.0 if kind == "up" else 30.0):
                out["touch"] = {"uv": [u, v], "type": kind, "age": round(now - t, 3)}
        return out

    def _on_camera(self, obs, now: float) -> list:
        msgs: list = []
        if self.session is not None:
            self.session.camera(obs)                 # as the model saw it: a later lens calibration still applies
        want = self.camera_size()
        if (obs.width, obs.height) != want:
            # another camera (21-10: the laptop's webcam on index 0 after the USB came loose): the lens and the
            # projection belong to the calibrated one, so no fusion, no camera calibration, no lifted hands
            if self.cam_other != (obs.width, obs.height):
                log.warning("camera: %dx%d, calibrated %dx%d: another device? camera layer off until it is back",
                            obs.width, obs.height, *want)
            self.cam_other = (obs.width, obs.height)
            self.last_obs = obs
            self._cam_seen.append((now, bool(obs.persons)))
            return msgs
        self.cam_other = None
        if self.lens is not None:
            obs = undistort_obs(obs, self.lens)
        self.last_obs, self._cam_at = obs, now
        self._cam_seen.append((now, bool(obs.persons)))
        track = self._engaged()
        person = None
        if self.fusion is not None and self.fusion.valid and track is not None and track.body is not None:
            person = self.fusion.choose_person(obs.persons, (track.x, track.y), track.body.height)
            body_f, ext = self.fusion.update_camera(person, obs.t, now)
            if self.fusion.mode == "fused" and body_f is not None and self.cfg.gestures_on:
                self.shadows["camera"].update(body_f, track.id, now, ext_override=ext)
            if self.fusion.mode == "fused" and body_f is not None and self.cfg.fusion.drive == "camera":
                self._set_driver("camera", now)
                if self.cfg.gestures_on:
                    msgs += self.arms.update(body_f, track.id, now, ext_override=ext)
                    self.cursorcal.observe(now, self.arms.primary_raw0(now))
            self._update_focus(track, obs)
        elif obs.persons:
            person = max(obs.persons, key=lambda p: p.score * max(1.0, (p.bbox[2] - p.bbox[0]) * (p.bbox[3] - p.bbox[1])))
        self._collect_camera(obs, person)
        self._trace("camera", now, track, msgs, obs, person)
        return msgs

    def _update_focus(self, track, obs) -> None:
        """Move the crop only when the projected head leaves the middle 60 % of the current crop."""
        if self.camera is None or self.fusion is None or track is None or track.body is None:
            return
        head, depth = self.fusion.proj.project(np.array([track.x, track.y, track.body.height - 0.11]))
        if depth[0] <= 0:
            return
        hx, hy = head[0] if self.lens is None else self.lens.distort(head, obs.width, obs.height)[0]
        cur = self.focus
        if cur is not None:
            x0, y0, x1, y1 = cur
            mx, my = 0.2 * (x1 - x0), 0.2 * (y1 - y0)
            if x0 + mx <= hx <= x1 - mx and y0 + my <= hy <= y1 - my:
                return
        box = self.fusion.focus_box((track.x, track.y), track.body.height, obs.width, obs.height)
        if box is not None and self.lens is not None:
            box = self.lens.distort_box(box, obs.width, obs.height)
        if box is not None:
            self.focus = box
            self.camera.set_focus(box)

    # ---- what the calibrations collect ------------------------------------------------------------------
    def _collect_lidar(self, res, track, now: float) -> None:
        take = self.take
        if take is None:
            return
        label = take["label"]
        if label in ("raak-midden", "raak-hoek"):
            # the fist on the screen: the best-seen, longest arm of anyone. Not the engaged 'person': a
            # chair moved after the room was learnt stays a tracked body, and on 15-10 it was the one
            # engaged (4 points on its 'arm' against 309 on the real one)
            arms = [a for t in res.tracks if t is not None and t.body is not None for a in t.body.arms]
            if arms:
                arm = max(arms, key=lambda a: (a.points >= TOUCH_MIN_POINTS, a.reach))
                if arm.points >= TOUCH_MIN_POINTS:
                    # the fist itself, not carried on along the arm (body.handExtend): it lies on the glass
                    fist = arm.end if arm.end is not None else arm.hand
                    self._touch_buf.append((now, self.cfg.mount.to_sensor(fist)))
            return
        body = track.body if track is not None else None
        if body is None:                              # montage: the person need not be engaged yet
            bodies = [t.body for t in res.tracks if t is not None and t.body is not None]
            body = min(bodies, key=lambda b: math.hypot(b.x, b.y)) if bodies else None
        if body is None:
            return
        if not self.camcal.on:
            return
        if label == "ijk-hand" and body.arms:
            prev = [w for _, k, w in self.camcal.lidar if k == "index"]
            arm = pointing_arm(body.arms, prev[-1] if prev else None)
            if arm is not None:                       # a frame without the held hand adds nothing
                self.camcal.lidar.append((now, "index", corr_index(now, arm, (0, 0)).world))
        elif label == "ijk-hoofd":
            self.camcal.lidar.append((now, "head", corr_head(now, body, (0, 0)).world))
        elif label == "zwaai-langzaam":
            # a fresh hand: this frame's points alone, at the time of the points around the hand
            fg = res.foreground
            w, times = res.world[fg], (res.times[fg] if res.times is not None else np.full(int(fg.sum()), now))
            near = np.hypot(w[:, 0] - body.x, w[:, 1] - body.y) <= 0.9
            fresh = measure(w[near], self.cfg.body, times[near]) if near.sum() >= 10 else None
            if fresh is not None and fresh.arms:
                arm = max(fresh.arms, key=lambda a: a.forward)
                self.camcal.wave_lidar.append((arm.t if arm.t is not None else now, arm.hand.copy()))

    def _collect_camera(self, obs, person) -> None:
        if not self.camcal.on or self.take is None or person is None:
            return
        label = self.take["label"]
        mv = self.cfg.camera.min_visibility
        if label == "ijk-hand":
            tips = fingertips(person, mv)
            if tips:
                prev = [p for _, k, p in self.camcal.cam if k == "index"]
                tip = held_point(tips, prev[-1] if prev else None, 0.03 * obs.width)
                if tip is not None:
                    self.camcal.cam.append((obs.t_read, "index", tip))
        elif label == "zwaai-langzaam":
            # the wrist, not the fingertip: the hand model loses a moving hand (score < 0.3, 165103), the body
            # model keeps the wrist, and the lidar 'hand' ends near the wrist anyway
            wrists = [p for p in (person.xy("r_wrist", mv), person.xy("l_wrist", mv)) if p is not None]
            tip = self._wave_tip(wrists, obs) if wrists else None
            if tip is not None:
                self.camcal.wave_tip = tip
                self.camcal.wave_cam.append((obs.t_read, float(tip[0])))
        elif label == "ijk-hoofd":
            head = person.head_xy(mv)
            if head is not None:
                self.camcal.cam.append((obs.t_read, "head", head))
        self.camcal.size = (obs.width, obs.height)

    def _wave_tip(self, wrists: list[np.ndarray], obs) -> np.ndarray | None:
        """The waving wrist: the one nearest the projected lidar hand of the moment (which of the two, not
        where: the lag still comes from the camera's own pixels), else the one nearest last frame's (a wave
        moves up to ~8 % of the width a frame), else the highest. 19-10 (165103): the highest fingertip every
        frame swapped between the waving hand and the one in the lap (from a camera 2.4 m up a raised hand
        is not higher in the image), so the latency was never found."""
        cc = self.camcal
        proj = cc.result or self.cfg.projection
        if proj is not None and cc.wave_lidar:
            px, depth = proj.project(cc.wave_lidar[-1][1])
            if depth[0] > 0:
                return min(wrists, key=lambda p: float(np.linalg.norm(p - px[0])))
        if cc.wave_tip is not None:
            return held_point(wrists, cc.wave_tip, 0.08 * obs.width)
        return held_point(wrists)

    # ---- the trace and the strip -----------------------------------------------------------------------
    def _trace(self, kind: str, now: float, track, msgs: list, obs=None, person=None) -> None:
        if self.session is None and self.trace_sink is None:
            return
        snap = self.arms.snapshot()
        prim = self.arms.slots[self.arms.primary] if self.arms.primary is not None else None
        fus = {a["side"]: a for a in (self.fusion.last_arms if self.fusion is not None else [])}
        arms = []
        for a in snap["arms"]:
            f = fus.get(a["side"], {}) if self.driver == "camera" else {}
            arms.append({"side": a["side"], "points": a["points"], "extension": a["extension"], "extLow": a["extLow"],
                         "pushed": a["pushed"], "primary": a["primary"], "why": a["why"],
                         "depthSource": f.get("depthSource", "lidar"), "depthAge": f.get("depthAge")})
        zoom_s = next((x[0] for addr, x in reversed(msgs) if addr == "/intent/zoom"), None)
        b = track.body if track is not None else None
        row = {"tProc": round(now, 6), "kind": kind, "slot": None if track is None else track.slot,
               "trackId": None if track is None else track.id, "engage": self.engage.state,
               "height": None if b is None else _r(b.height), "eye": None if b is None else _rl(b.eye),
               "mode": self.fusion.mode if self.fusion is not None and self.driver == "camera" else "lidar",
               "arms": arms, "seen": snap["seen"],
               "cursorRaw": None if prim is None or prim.raw is None else _rl(prim.raw, 4),
               "cursor": None if snap["cursor"] is None else _rl(snap["cursor"], 4),
               "primary": self.arms.primary, "grabbed": snap["grabbed"], "zoom": snap["zoom"], "zoomS": _r(zoom_s, 4)}
        # the cursor this row's own source gives, whoever drives (with drive lidar the camera rows above are
        # an echo of the lidar's ArmIntents): None when that source did not see a pointing arm at this step
        sh = self.shadows.get(kind)
        own = sh.fresh_raw(now) if sh is not None else None
        row["srcCursorRaw"] = None if own is None else _rl(own, 4)
        if kind == "camera":
            row.update({"camFound": person is not None, "camScore": None if person is None else _r(person.score),
                        "crop": list(obs.crop) if obs is not None and obs.crop else None})
        if self.session is not None:
            self.session.trace(row)
        if self.trace_sink is not None:
            self.trace_sink(row)

    def _strip(self, now: float, msgs: list) -> None:
        a = self.arms
        pushed = any(t.pushed for t in a.slots if t.uv is not None)
        self.strip.append((round(now, 2), a.present, pushed, a.grabbed, a.zoom_active, self.take["label"] if self.take else None))
        while self.strip and now - self.strip[0][0] > 5.0:
            self.strip.popleft()

    # ---- health ------------------------------------------------------------------------------------
    def _health(self, now: float, alive: bool) -> None:
        if alive:
            if self.alarmed:
                log.info("the Mid-360 streams again")
            self.dead_since, self.alarmed = None, False
        else:
            self.dead_since = self.dead_since or now
            if not self.alarmed and now - self.dead_since >= 60.0:
                self.alarmed = True
                log.error("the Mid-360 has sent nothing for 60 s")
                self.telemetry.alarm("sensor_dead", {"instance": self.cfg.instance, "lidar": self.link.ip if self.link else None})
        if now - self.hb_tel >= 60.0:
            self.hb_tel = now
            res = self.result
            self.telemetry.heartbeat({
                "status": "ok" if alive else "dead", "install": self.install,
                "lidar": getattr(self.source, "sender", None), "packets": self.source.packets,
                "fps": round(self.fps, 1), "points": int(len(self.frame.xyz)) if self.frame is not None else 0,
                "persons": sum(1 for t in (res.tracks if res else []) if t is not None and t.id not in self._furn_ids),
                "state": self.engage.state, "step_ms": round(self.step_ms, 1),
                "camera": self.camera.stats() if self.camera is not None else None,
                "uptime_s": int(now - self.started)})

    # ---- commands from the live view (run on the main loop) ---------------------------------------------
    def manifest(self) -> dict:
        cam = self.cfg.camera
        stats = self.camera.stats() if self.camera is not None else {}
        return {"config": self._current_config(), "mount": self.cfg.mount.to_dict(), "mountHash": mount_hash(self.cfg.mount),
                "projection": self.cfg.projection.to_dict() if self.cfg.projection is not None else None,
                "camera": {"rotation": stats.get("rotation", cam.rotation), "model": stats.get("model", cam.model),
                           "crop": list(cam.crop) if cam.crop else None, "latencyS": cam.latency_s, "intrinsics": cam.intrinsics,
                           "distortion": cam.distortion,
                           "enabled": self.camera is not None},
                "explorer": {**self.cfg.explorer, "oscPort": self.cfg.osc[0][1] if self.cfg.osc else None},
                "install": self.install, "frozen": True, "notes": "",
                # a source says whether its packets are real (UdpSource, ReplaySource); one that does not say counts
                # as simulated, so that no made-up session passes for a real one in a training set
                "source": {"sender": getattr(self.source, "sender", None),
                           "simulated": self.sim is not None or bool(getattr(self.source, "simulated", True))}}

    def _current_config(self) -> dict:
        data = json.loads(json.dumps(self.cfg.raw)) if self.cfg.raw else {}
        data["mount"] = self.cfg.mount.to_dict()
        data["screen"] = dict(self.cfg.screen.__dict__)
        data["projection"] = self.cfg.projection.to_dict() if self.cfg.projection is not None else None
        data.setdefault("camera", {}).update({"latencyS": self.cfg.camera.latency_s})
        data.setdefault("body", {}).update({"eyeForward": self.cfg.body.eye_forward, "eyeBelowTop": self.cfg.body.eye_below_top,
                                            "handDrop": self.cfg.body.hand_drop})
        data["thin"] = {"keep": self.thin, "where": self.cfg.thin_where}
        data.setdefault("fusion", {})["drive"] = self.cfg.fusion.drive
        if self.cfg.cursor_affine is not None:
            data["cursor"] = {"affine": self.cfg.cursor_affine}
        else:
            data.pop("cursor", None)
        return data

    def record_start(self, now: float, note: str = "", folder: Path | None = None) -> str:
        if self.session is not None:
            raise RuntimeError("er loopt al een opname")
        from .session import SessionRecorder
        folder = folder or RECORDINGS / f"mid360_sessie_{datetime.now():%Y%m%d_%H%M%S}"
        m = self.manifest()
        m["notes"] = note
        # live and replay start alike: a fresh tracker, engagement, gestures and fusion (as a replay's new
        # service has them) on the room learnt so far, which goes into the recording (background.npz)
        room = self.pipeline.background.state()
        self._build_pipeline()
        self.pipeline.background.restore(room)
        self.driver = "lidar"
        self.session = SessionRecorder(folder, m)
        self.session.background(room)
        if hasattr(self.source, "set_recorder"):
            self.source.set_recorder(self.session.lidar_recorder())
        log.info("recording the session to %s", folder)
        return str(folder)

    def record_stop(self, now: float) -> str | None:
        s = self.session
        if s is None:
            return None
        if hasattr(self.source, "set_recorder"):
            self.source.set_recorder(None)
        s.set_drops(getattr(self.source, "dropped", 0), self.camera.stats().get("drops", 0) if self.camera is not None else 0)
        self.session = None
        s.close()
        log.info("session recorded: %s (%.0f MB)", s.folder, s.size_mb())
        return str(s.folder)

    def take_event(self, now: float, action: str, body: dict) -> dict:
        label = str(body.get("label", self.take["label"] if self.take else ""))
        index = int(body.get("index", self.take["index"] if self.take else 0))
        script = str(body.get("script", self.take["script"] if self.take else ""))
        instruction = str(body.get("instruction", self.take["instruction"] if self.take else ""))
        target = body.get("target", self.take["target"] if self.take else None)
        if action == "start":
            self.take = {"label": label, "index": index, "script": script, "instruction": instruction, "target": target, "t0": now}
            self._touch_buf.clear()
            self.camcal.begin(label)
            if label == "cursor-ijk":
                self.cursorcal.begin(target)
                for a in (self.arms, *(sh.arms for sh in self.shadows.values())):
                    a.margin_extra = CURSORCAL_MARGIN
            if label == "leeg":                       # nobody in view: learn the room again, forget every track
                self.reset_room(now)
        note = ""
        if action in ("end", "skip") and self.take is not None:
            if action == "end":
                if label in ("raak-midden", "raak-hoek"):
                    pts = [p for t, p in self._touch_buf if t >= now - 2.0]
                    if len(pts) >= 3:
                        self.touches[label] = np.mean(np.array(pts), axis=0)
                        note = f"{label}: {len(pts)} metingen"
                    else:
                        note = f"{label}: geen hand gezien in de laatste 2 s"
                if self.camcal.on:
                    note = self.camcal.end(now, self.camcal.size[0] if self.camcal.size else 1920) or note
                if label == "cursor-ijk":
                    note = self.cursorcal.end(now) or note
            self.take = None
            for a in (self.arms, *(sh.arms for sh in self.shadows.values())):
                a.margin_extra = 0.0
        if self.session is not None:
            self.session.take(now, action, index, label, script=script, instruction=instruction, target=target, note=note or None)
        return {"note": note}

    def mount_fit(self) -> dict:
        """The floor fit on the HTTP thread (numpy lets the GIL go): the up direction from the IMU when it
        streams, else the current mount's; the touches of the last 'montage' script."""
        frames = list(self.raw_frames)
        if not frames:
            raise RuntimeError("nog geen lidarframes")
        pts = np.concatenate(frames).astype(np.float64)
        up = None
        if self.imu is not None and self.imu.alive():
            up = self.imu.gravity_sensor()
        up_src = "imu" if up is not None else "montage"
        if up is None:                                # the current mount's Z axis, in sensor coordinates (= UP_HINTS of a preset)
            up = np.asarray(self.cfg.mount.rows[2], dtype=float)
        fit = fit_floor(pts, up_hint_sensor=up)
        if fit is None:
            raise RuntimeError(f"geen vloer gevonden binnen 35° van omhoog ({up_src}) op {len(pts)} punten")
        centre, corner = self.touches.get("raak-midden"), self.touches.get("raak-hoek")
        if centre is not None and corner is not None:
            prop = mount_from_floor(fit, x_axis_sensor=corner - centre, origin_sensor=centre)
        else:
            prop = mount_from_floor(fit, forward_sensor=self.cfg.mount.rows[1])
        screen = None
        if prop.positioned:
            try:
                screen = screen_from_touches(prop.mount.to_world(centre), prop.mount.to_world(corner))
            except ValueError as e:
                log.warning("%s", e)
        fov = fov_coverage(prop.mount, self.cfg.zone)
        self.mountfit = {"fit": fit, "proposal": prop, "screen": screen, "fov": fov, "up": up_src}
        return self.mountfit_dict()

    def mountfit_dict(self) -> dict | None:
        m = self.mountfit
        if m is None:
            return None
        return {"fit": m["fit"].to_dict(), "mount": m["proposal"].mount.to_dict(), "positioned": m["proposal"].positioned,
                "touchZ": _r(m["proposal"].touch_z), "screen": None if m["screen"] is None else dict(m["screen"].__dict__),
                "fov": m["fov"], "up": m["up"], "touches": sorted(self.touches)}

    def mount_save(self, now: float) -> dict:
        if self.session is not None:
            raise RuntimeError("stop de opname eerst")
        m = self.mountfit
        if m is None:
            raise RuntimeError("eerst /mount/fit")
        if not m["fov"]["ok"]:
            raise RuntimeError("deze montage dekt de zone niet: " + "; ".join(m["fov"]["reasons"]))
        self.cfg.mount = m["proposal"].mount
        self.cfg.mount_preset = "rows"
        if m["screen"] is not None:
            self.cfg.screen = m["screen"]
        self.cfg.projection = None                    # a camera projection belongs to the old mount
        self._build_pipeline()
        blocks = {"mount": self.cfg.mount.to_dict(), "projection": None}
        if m["screen"] is not None:
            blocks["screen"] = dict(self.cfg.screen.__dict__)
        self.cfg.raw.update(json.loads(json.dumps(blocks)))
        if self.config_path is not None:
            save_config_blocks(self.config_path, blocks)
        self.mountfit = None
        log.info("new mount saved (%s): learning the room again; the camera needs calibrating again", mount_hash(self.cfg.mount))
        return {"mountHash": mount_hash(self.cfg.mount)}

    def background_reset(self, now: float) -> None:
        self.pipeline.background = Background(self.cfg.roi, **self.cfg.background)
        self.pipeline.tracker.reset_counts()             # /state room.rulesRefused / rulesReleased: since the last reset
        log.info("learning the room again (background reset)")

    def end_script(self, now: float, script: str) -> str | None:
        """The end of a direction-page script: the camera calibration stops collecting after 'ijken-camera',
        and a recording the direction page started (notes 'regie: ...') stops, so that the montage or the
        camera can be saved before the next script. Here and not only in the page: on 19-10 a page loaded
        before the service was restarted ran without that step. Returns the stopped recording's folder."""
        if script == "ijken-camera":
            self.camcal.on = False
        folder = None
        if self.session is not None and str(self.session.manifest.get("notes", "")).startswith("regie:"):
            folder = self.record_stop(now)
        if script == "ijken-camera" and self.session is None and self.camcal.samples:
            self._camcal_keep(now, folder)
        return folder

    def _camcal_keep(self, now: float, folder) -> None:
        """At the end of 'ijken-camera': the fit on the heads alone (the view's default), in memory as after
        /camcal/fit, and with the correspondences as camcal.json in the recording's folder, so that a restart
        loses nothing (21-10: 123659's correspondences were gone after one). Saving stays a step of its own."""
        out = self.camcal.dump()
        try:
            self.camcal_fit(now, kinds=["head"])
            out["projection"] = self.camcal.result.to_dict()
            out["projection"]["mountHash"] = mount_hash(self.cfg.mount)
        except (RuntimeError, ValueError) as e:
            out["fitError"] = str(e)
            log.warning("camera calibration: no fit at the end of the script: %s", e)
        if folder:
            out["made"] = datetime.now().isoformat(timespec="seconds")
            (Path(folder) / "camcal.json").write_text(json.dumps(out, indent=1), encoding="utf-8")

    def cursor_fit(self, now: float) -> dict:
        return self.cursorcal.fit()

    def cursor_save(self, now: float) -> dict:
        """The fitted correction: applied at once and written into the config (cursor.affine). Not during a
        recording: the manifest holds the correction its replay uses."""
        if self.session is not None:
            raise RuntimeError("stop de opname eerst")
        r = self.cursorcal.result
        if r is None:
            raise RuntimeError("eerst /cursor/fit")
        self.cfg.cursor_affine = r["affine"]
        self.arms.correction = np.asarray(r["affine"], dtype=float)
        for sh in self.shadows.values():
            sh.arms.correction = self.arms.correction
        self.cfg.raw["cursor"] = {"affine": r["affine"]}
        if self.config_path is not None:
            save_config_blocks(self.config_path, {"cursor": {"affine": r["affine"]}})
        log.info("cursor correction saved: mean error %.3f -> %.3f of the screen on %d dots", r["before"], r["after"], r["samples"])
        return r

    def cursor_reset(self, now: float) -> dict:
        """No correction and no samples (a new round); the config keeps its correction until a save. The one
        that was on is kept as cursor_prev, for a ring on the direction page next to the raw one (Titus 21-10)."""
        if self.session is not None:
            raise RuntimeError("stop de opname eerst")
        self.cursorcal = CursorCal(self._screen_size())
        if self.cfg.cursor_affine is not None:
            self.cursor_prev = np.asarray(self.cfg.cursor_affine, dtype=float)
        self.cfg.cursor_affine = None
        self.arms.correction = None
        for sh in self.shadows.values():
            sh.arms.correction = None
        self.cfg.raw.pop("cursor", None)
        return {"samples": 0}

    def reset_room(self, now: float) -> None:
        """Learn the room again and forget every track: the take 'leeg', live and in a replay."""
        self.background_reset(now)
        self.pipeline.tracker = Tracker()

    def set_thin(self, now: float, keep: float) -> dict:
        """The share of the points the people pipeline keeps, live; the recording and the floor fit keep
        them all. Not during a recording: the manifest holds the value its replay uses."""
        if self.session is not None:
            raise RuntimeError("stop de opname eerst")
        keep = min(1.0, max(0.05, float(keep)))
        if keep != self.thin:
            self.thin = keep
            self.background_reset(now)            # thinner frames hit sparse voxels less often: learn the room again
            log.info("the pipeline keeps %.0f %% of the points", 100 * keep)
        return {"keep": self.thin}

    def set_drive(self, now: float, drive: str) -> dict:
        """Who drives the gestures, live (not written to the config file): "camera" (a fresh fused hand) or
        "lidar" (the camera and the fusion keep running and are traced, for an A/B). Not during a
        recording: the manifest holds the value its replay uses."""
        if self.session is not None:
            raise RuntimeError("stop de opname eerst")
        if drive not in DRIVES:
            raise ValueError(f"drive: {' | '.join(DRIVES)}")
        self.cfg.fusion.drive = drive
        if drive != "camera" and self.driver == "camera":
            self._set_driver("lidar", now)
        log.info("the gestures are driven by: %s", drive)
        return {"drive": drive}

    def camcal_fit(self, now: float, refine_focal: bool = False, tape_m: float | None = None,
                   hfov_deg: float | None = None, kinds: list[str] | None = None) -> dict:
        """The camera's pose from the collected correspondences. hfov_deg: try that horizontal field of
        view instead of the config's; refine_focal: search the field of view (fit_pose_search) instead
        of trusting the config's. kinds: only these correspondences (e.g. ["head"]: on 19-10 the lidar
        'hand' ended ~0.4 m short of the camera's fingertip, at the forearm)."""
        if self.session is not None:
            raise RuntimeError("stop de opname eerst")
        cc = self.camcal
        samples = cc.samples if not kinds else [c for c in cc.samples if c.kind in kinds]
        size = cc.size or (self.cfg.camera.width, self.cfg.camera.height)
        z = self.cfg.zone
        kw = dict(mount_hash=mount_hash(self.cfg.mount), near=self.cfg.mount.t, target=(0.0, (z[1] + z[2]) / 2, 1.1),
                  tape_m=tape_m, lidar_position=self.cfg.mount.t)
        if self.lens is not None:                    # the lens is measured: its K, no search
            proj = fit_pose(samples, self.lens.K_at(*size), size=size, **kw)
        elif refine_focal and hfov_deg is None:
            proj = fit_pose_search(samples, size, rotation=self.cfg.camera.rotation, **kw)
        else:
            K = (camera_matrix(size[0], size[1], hfov_deg, self.cfg.camera.rotation) if hfov_deg is not None
                 else np.array(self.cfg.camera.intrinsics) if self.cfg.camera.intrinsics
                 else camera_matrix(size[0], size[1], self.cfg.camera.hfov_deg, self.cfg.camera.rotation))
            proj = fit_pose(samples, K, size=size, **kw)
        if kinds:
            proj.checks["kinds"] = list(kinds)
        cc.result = proj
        return cc.snapshot()

    def camcal_lag(self, now: float) -> dict:
        cc = self.camcal
        proj = cc.result or self.cfg.projection
        if proj is None:
            raise RuntimeError("eerst de camera ijken (fit), dan de vertraging")
        found = measure_latency(cc.wave_cam, cc.wave_lidar, proj)
        if found is None:
            raise RuntimeError(f"geen vertraging gevonden in 0..0,25 s ({len(cc.wave_cam)} camerabeelden, "
                               f"{len(cc.wave_lidar)} lidarhanden in 'zwaai-langzaam'): zwaai langzaam en ver genoeg")
        cc.latency = round(found[0], 3)
        return cc.snapshot()

    def camcal_save(self, now: float) -> dict:
        if self.session is not None:
            raise RuntimeError("stop de opname eerst")
        cc = self.camcal
        if cc.result is None:
            raise RuntimeError("eerst /camcal/fit")
        cc.saved = True
        self.cfg.projection = cc.result
        if cc.latency is not None:
            self.cfg.camera.latency_s = cc.latency
        refined = self.lens is None and not np.allclose(cc.result.K, camera_matrix(cc.result.K[0, 2] * 2, cc.result.K[1, 2] * 2, self.cfg.camera.hfov_deg,
                                                             self.cfg.camera.rotation))
        if refined:
            self.cfg.camera.intrinsics = cc.result.K.tolist()
        self.fusion = self._make_fusion()
        blocks = {"projection": cc.result.to_dict(), "camera": {"latencyS": self.cfg.camera.latency_s}}
        if refined:
            blocks["camera"]["intrinsics"] = self.cfg.camera.intrinsics
        self.cfg.raw.update(json.loads(json.dumps({"projection": blocks["projection"]})))
        self.cfg.raw.setdefault("camera", {}).update(blocks["camera"])
        if self.config_path is not None:
            save_config_blocks(self.config_path, blocks)
        log.info("camera projection saved (rms %.1f px, %d/%d inliers, latency %.3f s)", cc.result.rms_px,
                 cc.result.inliers, cc.result.samples, self.cfg.camera.latency_s)
        return cc.snapshot()

    # ---- the live view's numbers ------------------------------------------------------------------------
    def state(self) -> dict:
        """What the live view draws, without the points (those are on /points)."""
        with self.lock:
            res, frame = self.result, self.frame
        now = time.perf_counter()
        cam = self.camera.stats() if self.camera is not None else None
        if cam is not None:
            recent = [f for t, f in self._cam_seen if now - t <= 2.0]
            cam["detect2s"] = round(sum(recent) / len(recent), 2) if recent else None
            cam["persons"] = len(self.last_obs.persons) if self.last_obs is not None else 0
            cam["otherDevice"] = None if self.cam_other is None else {"size": list(self.cam_other), "calibrated": list(self.camera_size())}
            cam["latencyS"] = self.cfg.camera.latency_s
        snap = self.arms.snapshot()
        out: dict = {"install": self.install, "boot": self.boot, "fps": round(self.fps, 1), "stepMs": round(self.step_ms, 1),
                     "source": {"sender": getattr(self.source, "sender", None), "packets": self.source.packets,
                                "alive": self.source.last_packet > 0 and now - self.source.last_packet <= 1.0,
                                "points": int(len(frame.xyz)) if frame is not None else 0,
                                "badCrc": int(frame.bad_crc) if frame is not None else 0,
                                "dropped": getattr(self.source, "dropped", 0)},
                     "mount": self.cfg.mount.to_dict(), "mountHash": mount_hash(self.cfg.mount), "screen": self.cfg.screen.__dict__,
                     "roi": {"x": list(self.cfg.roi.x), "y": list(self.cfg.roi.y)},
                     "zone": {"halfWidth": self.cfg.zone[0], "yMin": self.cfg.zone[1], "yMax": self.cfg.zone[2],
                              "engageWithin": self.cfg.engage_within},
                     "engage": {"state": self.engage.state, "user": self.engage.user,
                                "lateral": round(self.engage.lateral, 3), "proximity": round(self.engage.proximity, 3)},
                     "arms": snap, "driver": self.driver, "events": list(self.events), "presence": self.cfg.presence,
                     "gestures": {"pushDelta": self.cfg.gestures.push_delta, "releaseDelta": self.cfg.gestures.release_delta},
                     "calib": {"on": self.calib.on, "samples": [list(t) for _, t in self.calib.samples],
                               "ready": len(self.calib.ready()) >= self.calib.need, "result": self.calib.result,
                               "canSave": self.config_path is not None,
                               "body": {"eyeForward": self.cfg.body.eye_forward, "eyeBelowTop": self.cfg.body.eye_below_top,
                                        "handDrop": self.cfg.body.hand_drop}},
                     "learning": self.pipeline.background.learning(now if frame is not None else now),
                     "room": {**self.room, "suspectNow": None if self.pipeline.background.learning(now) else self._room_suspect(),
                              "suspectAt": ROOM_SUSPECT, "kept": self.room_file is not None,
                              "rules": self.pipeline.tracker.room_gate, "rulesCount": self._gate_suspect,
                              "rulesRefused": self.pipeline.tracker.refused, "rulesReleased": self.pipeline.tracker.released},
                     "furniture": sorted(self._furn_ids),
                     "camera": cam,
                     "fusion": None if self.fusion is None else self.fusion.snapshot(now), "drive": self.cfg.fusion.drive,
                     "userPose": self.user_pose(),
                     "cursors": {"driver": self.driver, **{src: sh.snapshot(now) for src, sh in self.shadows.items()},
                                 **self._truths(now)},
                     "s3": self.s3.status() if self.s3 is not None else None,
                     "projection": None if self.cfg.projection is None else {"rmsPx": _r(self.cfg.projection.rms_px, 1),
                                                                            "valid": self.fusion is not None and self.fusion.valid},
                     "camcal": self.camcal.snapshot(), "mountfit": self.mountfit_dict(), "touches": sorted(self.touches),
                     "cursorcal": self.cursorcal.snapshot(now), "cursorCorrected": self.cfg.cursor_affine is not None,
                     "recording": None if self.session is None else {"folder": str(self.session.folder), "since": round(now - self.session.since, 1),
                                                                     "take": self.take, "sizeMb": self.session.size_mb()},
                     "take": self.take, "imu": None if self.imu is None else {"alive": self.imu.alive(now), "gravity": _rl(self.imu.gravity_sensor())},
                     "strip": list(self.strip), "report": self.last_report is not None,
                     "thin": self.thin, "thinDefault": self.cfg.thin_keep if self.cfg.thin_keep < 1.0 else 0.5,
                     "tracks": []}
        if res is not None:
            for t in res.tracks:
                if t is None:
                    continue
                b = t.body
                arms = []
                for a in (b.arms if b is not None else []):
                    uv = pointing_uv(b.eye, a.hand, self.cfg.screen)
                    arms.append({"side": a.side, "shoulder": _rl(a.shoulder), "hand": _rl(a.hand),
                                 "uv": None if uv is None else [round(uv[0], 3), round(uv[1], 3)], "points": a.points})
                out["tracks"].append({"slot": t.slot, "id": t.id, "x": round(t.x, 3), "y": round(t.y, 3),
                                      "speed": round(t.speed, 2), "height": round(b.height, 2) if b else None,
                                      "eye": _rl(b.eye) if b else None, "arms": arms, "user": t.slot == self.engage.user,
                                      "furniture": t.id in self._furn_ids})
        obs = self.last_obs
        if obs is not None:
            pj = self.cfg.projection
            hands = []
            if pj is not None:
                for t in out["tracks"]:
                    if not t["user"]:                     # only the user's hands (Titus 21-10: a chair's 'arm' in mid-air)
                        continue
                    for a in t["arms"]:
                        px, depth = pj.project(np.array(a["hand"]))
                        if depth[0] > 0:
                            hands.append([round(float(px[0, 0]), 1), round(float(px[0, 1]), 1)])
            out["cam"] = {"w": obs.width, "h": obs.height, "crop": list(obs.crop) if obs.crop else None,
                          "persons": [{k: [round(j.x, 1), round(j.y, 1), round(j.visibility, 2)] for k, j in p.joints.items()}
                                      for p in obs.persons[:3]], "lidarHands": hands,
                          "lidarSkeleton": self._skeleton_px(res, pj)}
        if self.sim is not None:
            out["sim"] = self.sim.snapshot()
        return out

    def _skeleton_px(self, res, pj) -> dict | None:
        """The user's lidar body in the camera image (Titus 21-10: what the lidar takes for his arms): the eye, both
        shoulders (22-10: always, so that a body without an arm out shows as one, not as an empty panel), and per
        arm shoulder and hand with whether it points and why not (the gestures' own verdict of this frame)."""
        u = self.engage.user
        t = res.tracks[u] if res is not None and pj is not None and 0 <= u < len(res.tracks) else None
        if t is None or t.body is None:
            return None
        b = t.body

        def px(p):
            q, depth = pj.project(np.asarray(p, dtype=float))
            return [round(float(q[0, 0]), 1), round(float(q[0, 1]), 1)] if depth[0] > 0 else None
        seen = {tuple(d["hand"]): d for d in self.arms.diag}
        arms = []
        for a in b.arms:
            d = seen.get(tuple(round(float(v), 3) for v in a.hand))
            arms.append({"shoulder": px(a.shoulder), "hand": px(a.hand), "pointing": bool(d and d["pointing"]),
                         "why": d["why"] if d else None})
        shoulders = [px(b.shoulders[s]) for s in (-1, 1)] if b.shoulders else None      # left, right
        return {"eye": px(b.eye), "shoulders": shoulders, "arms": arms}

    def points(self) -> dict:
        with self.lock:
            res = self.result
        if res is None:
            return {"points": []}
        w, fg = res.world, res.foreground
        rng = np.random.default_rng(0)
        fore = np.nonzero(fg)[0]
        back = np.nonzero(~fg)[0]
        if len(fore) > 1500:
            fore = rng.choice(fore, 1500, replace=False)
        if len(back) > 1500:
            back = rng.choice(back, 1500, replace=False)
        pts = np.concatenate([np.c_[w[fore], np.ones(len(fore))], np.c_[w[back], np.zeros(len(back))]])
        return {"points": np.round(pts, 2).tolist()}

    def raw(self) -> dict:
        frames = list(self.raw_frames)
        if not frames:
            return {"points": [], "mount": self.cfg.mount.to_dict()}
        xyz = frames[-1]
        if len(xyz) > 4000:
            xyz = xyz[np.random.default_rng(0).choice(len(xyz), 4000, replace=False)]
        return {"points": np.round(xyz, 3).tolist(), "mount": self.cfg.mount.to_dict(),
                "imu": None if self.imu is None else _rl(self.imu.gravity_sensor())}

    def afstel(self, glass_y: float = 0.0) -> dict:
        """The adjusting page (Titus 21-10: watch what the lidar sees in front of and under itself while turning
        it, as he did the camera on the live view). The configured mount, tilted the way the IMU says the lidar
        hangs now (the yaw cannot be seen, so it stays), the last frames' raw points in that frame (no roi,
        no room: the glass and the desk too) in a side slice over the screen's width and a slice along the
        glass, and the camera's view as rays through the middles of its image's edges. The page works out
        the lidar's band (-7..+52 degrees) itself from rows and t. glass_y: where the page has the glass; the
        slice along it is a thin layer there (-2..+6 cm) from all frames kept (1 s), every point: sparse things
        like the screen's top edge and the S3 on it were lost in a sample of 3 frames (Titus 21-10)."""
        rows = np.asarray(self.cfg.mount.rows, dtype=float)
        t = np.asarray(self.cfg.mount.t, dtype=float)
        live, tilt = rows, None
        up = self.imu.gravity_sensor() if self.imu is not None and self.imu.alive() else None
        if up is not None:
            a, b = rows[2] / np.linalg.norm(rows[2]), np.asarray(up, dtype=float) / np.linalg.norm(up)
            v, c = np.cross(a, b), float(a @ b)
            if np.linalg.norm(v) > 1e-9 and c > -0.99:
                k = np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])
                live = rows @ (np.eye(3) + k + k @ k / (1.0 + c)).T      # the window axes, turned with the lidar
            u = rows @ b                                                  # today's up in the mount's window frame
            tilt = {"deg": round(math.degrees(math.acos(max(-1.0, min(1.0, c)))), 2),
                    "towardsGlassDeg": round(math.degrees(math.atan2(-u[1], u[2])), 2),
                    "sidewaysDeg": round(math.degrees(math.atan2(u[0], u[2])), 2)}
        sc = self.cfg.screen
        out = {"rows": [_rl(r, 6) for r in live], "t": _rl(t, 4), "tilt": tilt, "imu": up is not None,
               "screen": dict(sc.__dict__), "roiY": list(self.cfg.roi.y), "zone": list(self.cfg.zone),
               "side": [], "front": [], "camera": None}
        frames = list(self.raw_frames)
        if frames:
            w = np.concatenate(frames).astype(np.float64) @ live.T + t
            rng = np.random.default_rng(0)
            side = w[(w[:, 0] >= sc.x0 - 0.15) & (w[:, 0] <= sc.x1 + 0.15) & (w[:, 1] >= -0.6) & (w[:, 1] <= 1.8)
                     & (w[:, 2] >= 0.3) & (w[:, 2] <= 2.6)]
            near = side[:, 1] <= glass_y + 0.30                  # near the glass: all of them; the room: a sample
            far = side[~near]
            if len(far) > 4000:
                far = far[rng.choice(len(far), 4000, replace=False)]
            side = np.concatenate([side[near][:8000], far])
            front = w[(w[:, 1] >= glass_y - 0.02) & (w[:, 1] <= glass_y + 0.06) & (w[:, 0] >= sc.x0 - 0.35)
                      & (w[:, 0] <= sc.x1 + 0.35) & (w[:, 2] >= sc.z0 - 0.35) & (w[:, 2] <= sc.z1 + 0.35)]
            if len(front) > 12000:
                front = front[rng.choice(len(front), 12000, replace=False)]
            out["side"] = np.round(side[:, 1:3], 3).tolist()
            out["front"] = np.round(front[:, [0, 2, 1]], 3).tolist()
        proj = self.cfg.projection
        if proj is not None:
            w_px, h_px = 2.0 * float(proj.K[0, 2]), 2.0 * float(proj.K[1, 2])
            centre, dirs = proj.rays(np.array([[w_px / 2, 0.0], [w_px / 2, h_px], [0.0, h_px / 2], [w_px, h_px / 2],
                                               [w_px / 2, h_px / 2]]))
            out["camera"] = {"centre": _rl(centre, 4), "top": _rl(dirs[0], 4), "bottom": _rl(dirs[1], 4),
                             "left": _rl(dirs[2], 4), "right": _rl(dirs[3], 4), "middle": _rl(dirs[4], 4)}
        return out

    # ---- running -----------------------------------------------------------------------------------------
    def run(self, seconds: float = 0.0) -> None:
        self.started = time.perf_counter()
        if self.cfg.presence:
            self.osc.send([("/engage/state", [self.engage.state]), ("/engage/user", [-1])], self.started)
        self.osc.send(list(RESET_MSGS), self.started)
        try:
            while True:
                now = time.perf_counter()
                self.step(now)
                if self.camera is not None:
                    obs = self.camera.latest()
                    if obs is not None:
                        self.step(time.perf_counter(), obs)
                if seconds and now - self.started >= seconds:
                    break
                time.sleep(0.005)
        except KeyboardInterrupt:
            pass
        finally:
            now = time.perf_counter()
            self._run_commands(now)
            if self.session is not None:
                self.record_stop(now)
            self.osc.send(list(RESET_MSGS), now)
            self.osc.flush(now + 1.0)
            if self.camera is not None:
                self.camera.close()
            if self.imu is not None:
                self.imu.close()
            if self.s3 is not None:
                self.s3.close()
            self.source.close()
            log.info("stopped after %d frames; %d OSC messages sent", self.frames, self.osc.sent)


def replay_factory(cfg_dict: dict, source, osc_sink, trace_sink, manifest: dict | None = None) -> Mid360Service:
    """A fresh service for session.replay_session: no network, no telemetry, no view, no camera device."""
    cfg = parse_config(cfg_dict)
    if manifest and manifest.get("projection") and cfg.projection is None:
        cfg.projection = Projection.from_dict(manifest["projection"])
    osc = OscOut("127.0.0.1", [], cfg.osc_rate, coalesce=MID360_COALESCE, clients=[])
    svc = Mid360Service(cfg, source, "replay", osc=osc, telemetry=Telemetry("", cfg.instance))
    svc.replay_osc, svc.trace_sink = osc_sink, trace_sink
    return svc


# ---- live view and direction page -----------------------------------------------------------------------------
def _page(name: str) -> bytes:
    return (HERE / name).read_bytes()


def start_view(service: Mid360Service, port: int, host: str = "127.0.0.1"):
    """Returns the server, or None when the port is taken (another instance holds it)."""
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
    from .mid360_sim import ArmPose, Scenario, SimPerson
    from .session import SCRIPTS, LABELS

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"             # with Content-Length: fetch keeps the connection

        def _send(self, code: int, body: bytes = b"", ctype: str = "application/json", headers: dict | None = None) -> None:
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            headers = dict(headers or {})
            self.send_header("Cache-Control", headers.pop("Cache-Control", "no-store"))
            for k, v in headers.items():
                self.send_header(k, v)
            self.end_headers()
            if body and self.command != "HEAD":
                self.wfile.write(body)

        def _json(self, data, code: int = 200) -> None:
            self._send(code, json.dumps(data, ensure_ascii=False).encode("utf-8"))

        def _error(self, code: int, msg: str) -> None:
            self._json({"error": msg}, code)

        def do_GET(self):  # noqa: N802
            path = self.path.split("?", 1)[0]
            if path == "/state":
                self._json(service.state())
            elif path == "/points":
                self._json(service.points())
            elif path == "/raw.json":
                self._json(service.raw())
            elif path == "/afstel.json":
                q = urllib.parse.parse_qs(self.path.split("?", 1)[1] if "?" in self.path else "")
                try:
                    glass = float(q.get("glass", ["0"])[0])
                except ValueError:
                    glass = 0.0
                self._json(service.afstel(max(-0.5, min(0.5, glass))))
            elif path == "/afstel":
                self._send(200, _page("mid360_afstel.html"), "text/html; charset=utf-8")
            elif path == "/scripts":
                self._json({"scripts": SCRIPTS, "labels": LABELS})
            elif path == "/report":
                if service.last_report is None:
                    self._error(404, "nog geen rapport")
                else:
                    self._send(200, service.last_report.encode("utf-8"), "text/markdown; charset=utf-8")
            elif path == "/camera.jpg":
                cam = service.camera
                got = cam.preview_jpeg() if cam is not None else None
                if got is None:
                    self._error(404, "geen preview (camera.preview staat uit)")
                    return
                jpeg, seq = got
                etag = f'"{seq}"'
                if self.headers.get("If-None-Match") == etag:
                    self._send(304, b"", "image/jpeg", {"ETag": etag, "Cache-Control": "no-cache"})
                else:
                    self._send(200, jpeg, "image/jpeg", {"ETag": etag, "Cache-Control": "no-cache"})
            elif path in ("/", "/index.html"):
                self._send(200, _page("mid360_view.html"), "text/html; charset=utf-8")
            elif path == "/regie":
                self._send(200, _page("mid360_regie.html"), "text/html; charset=utf-8")
            else:
                self._error(404, "onbekend")

        def do_POST(self):  # noqa: N802
            length = int(self.headers.get("Content-Length") or 0)
            try:
                body = json.loads(self.rfile.read(length) or b"{}") if length else {}
            except ValueError:
                body = {}
            path, _, query = self.path.partition("?")
            try:
                self._post(path, query, body)
            except (RuntimeError, ValueError, TimeoutError) as e:
                self._error(409, str(e))

        def _post(self, path: str, query: str, body: dict) -> None:
            s = service
            if path.startswith("/calibrate/"):
                self._calibrate(path, body)
                return
            if path == "/record/start":
                if s.mountfit is not None:
                    raise RuntimeError("er staat een montagevoorstel open: sla het op of maak het leeg")
                self._json({"folder": s.post(lambda now: s.record_start(now, str(body.get("note", ""))), wait=True)})
            elif path == "/record/stop":
                self._json({"folder": s.post(s.record_stop, wait=True)})
            elif path in ("/take/start", "/take/end", "/take/redo", "/take/skip"):
                action = path.rsplit("/", 1)[1]
                self._json(s.post(lambda now: s.take_event(now, action, body), wait=True))
            elif path == "/take/touch":
                self._json(s.post(lambda now: s.touch_event(now, body), wait=True))
            elif path == "/script/end":
                report = self._report()
                self._json({"report": report, "stopped": s.post(lambda now: s.end_script(now, str(body.get("script", ""))), wait=True)})
            elif path == "/mount/fit":
                self._json(s.mount_fit())
            elif path == "/mount/save":
                self._json(s.post(s.mount_save, wait=True))
            elif path == "/mount/clear":
                s.mountfit = None
                self._json({})
            elif path == "/background/reset":
                s.post(s.background_reset, wait=True)
                self._json({})
            elif path == "/cursor/fit":
                self._json(s.post(s.cursor_fit, wait=True))
            elif path == "/cursor/save":
                self._json(s.post(s.cursor_save, wait=True))
            elif path == "/cursor/reset":
                self._json(s.post(s.cursor_reset, wait=True))
            elif path == "/fusion/drive":
                self._json(s.post(lambda now: s.set_drive(now, str(body.get("drive", ""))), wait=True))
            elif path == "/thin":
                self._json(s.post(lambda now: s.set_thin(now, float(body.get("keep", 1.0))), wait=True))
            elif path == "/camcal/start":                 # collecting may run during a recording: it changes
                s.post(lambda now: setattr(s.camcal, "on", True), wait=True)   # nothing a replay depends on
                self._json(s.camcal.snapshot())
            elif path == "/camcal/stop":
                s.post(lambda now: setattr(s.camcal, "on", False), wait=True)
                self._json(s.camcal.snapshot())
            elif path == "/camcal/clear":
                def clear(now):
                    s.camcal.samples.clear()
                    s.camcal.result, s.camcal.latency = None, None
                s.post(clear, wait=True)
                self._json(s.camcal.snapshot())
            elif path == "/camcal/fit":
                tape, hfov, kinds = body.get("tapeM"), body.get("hfovDeg"), body.get("kinds")
                self._json(s.post(lambda now: s.camcal_fit(now, bool(body.get("refineFocal")), None if tape in (None, "") else float(tape),
                                                           None if hfov in (None, "") else float(hfov),
                                                           [str(k) for k in kinds] if kinds else None), wait=True))
            elif path == "/camcal/lag":
                self._json(s.post(s.camcal_lag, wait=True))
            elif path == "/camcal/save":
                self._json(s.post(s.camcal_save, wait=True))
            elif path.startswith("/sim/"):
                self._sim(path, query, body)
            else:
                self._error(404, "onbekend")

        def _report(self) -> str:
            from .session import ReplayResult, _rows, evaluate, write_report
            sess = service.session
            if sess is None:
                raise RuntimeError("geen opname: het rapport komt uit de sessiemap")
            sess.flush()
            osc = [(r["t"], r["addr"], r["args"]) for r in _rows(sess.folder / "osc.jsonl")]
            trace = _rows(sess.folder / "trace.jsonl")
            path = write_report(sess.folder, evaluate(sess.folder, ReplayResult(osc, trace)))
            service.last_report = path.read_text(encoding="utf-8")
            return service.last_report

        def _calibrate(self, path: str, body: dict) -> None:
            s = service
            cal, b = s.calib, s.cfg.body

            def run(now):
                if path == "/calibrate/on":
                    cal.on = not cal.on
                    cal.recent.clear()
                elif path == "/calibrate/sample":
                    if not cal.sample(float(body.get("u", 0.5)), float(body.get("v", 0.5))):
                        raise RuntimeError("no pointing arm seen")
                elif path == "/calibrate/undo":
                    if cal.samples:
                        cal.samples.pop()
                    cal.result = None
                elif path == "/calibrate/fit":
                    if s.session is not None:
                        raise RuntimeError("stop de opname eerst")
                    if len(cal.samples) < 3:
                        raise RuntimeError("at least three points")
                    r = cal.fit(s.cfg.screen, b)
                    b.eye_forward, b.eye_below_top, b.hand_drop = r["eyeForward"], r["eyeBelowTop"], r["handDrop"]
                    log.info("cursor fitted on %d points: error %.3f -> %.3f (eyeForward %.2f, eyeBelowTop %.2f, handDrop %.2f)",
                             r["samples"], r["before"], r["after"], b.eye_forward, b.eye_below_top, b.hand_drop)
                elif path == "/calibrate/save":
                    if s.config_path is None:
                        raise RuntimeError("no config file (simulation without --config)")
                    save_body(s.config_path, b)
                    log.info("cursor offsets written to %s", s.config_path)
                else:
                    raise ValueError("onbekend")
            s.post(run, wait=True)
            self._send(204)

        def _sim(self, path: str, query: str, body: dict) -> None:
            sim = service.sim
            if sim is None:
                self._error(404, "geen simulatie")
                return
            now = time.perf_counter()
            if path == "/sim/scenario":
                name = urllib.parse.parse_qs(query).get("name", [""])[0]
                sim.play(Scenario.load(name) if name else None)
            elif path == "/sim/pause":
                sim.pause(not sim.paused, now)
            elif path == "/sim/manual":
                if body.get("off"):
                    sim.set_manual(None)
                else:
                    def arm(d: dict) -> ArmPose:
                        d = d or {}
                        return ArmPose(str(d.get("mode", "rest")), float(d.get("u", 0.5)), float(d.get("v", 0.5)))
                    p = SimPerson("hand", float(body.get("x", 0.0)), float(body.get("y", 1.4)),
                                  float(body.get("height", 1.75)), arm(body.get("right")), arm(body.get("left")),
                                  seated=bool(body.get("seated", False)))
                    p.push = {1: 1.0 if p.right.mode == "push" else 0.0, -1: 1.0 if p.left.mode == "push" else 0.0}
                    sim.set_manual(p)
            else:
                self._error(404, "onbekend")
                return
            self._send(204)

        def log_message(self, *a):
            pass

    try:
        srv = ThreadingHTTPServer((host, port), Handler)
        srv.daemon_threads = True
    except OSError as e:
        log.error("live view: port %d is taken (%s): is another Mid-360 service running? Stop it (by its PID) "
                  "or start this one with --view 0", port, e)
        return None
    threading.Thread(target=srv.serve_forever, daemon=True, name="mid360-view").start()
    log.info("live view on http://%s:%d/ (direction page /regie)", "localhost" if host == "127.0.0.1" else host, port)
    return srv


# ---- entry ----------------------------------------------------------------------------------
def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="mid360_service", description="Livox Mid-360 (+ camera) -> people and arm gestures -> OSC (contract §2a)")
    ap.add_argument("--profile", help="profile folder with mid360.<installation>.json")
    ap.add_argument("--install", help="installation name (overrides active.install), e.g. bureau")
    ap.add_argument("--config", help="a single Mid-360 config file instead of --profile")
    ap.add_argument("--discover", action="store_true", help="list the Mid-360s that answer on the network, and exit")
    ap.add_argument("--simulate", nargs="?", const="", metavar="SCENARIO",
                    help="no lidar: a simulated street (walk, approach, point, browse, zoom, demo, *-seated, a JSON file, or nothing)")
    ap.add_argument("--replay", metavar="FILE", help="play a recording (.cklivox) instead of the lidar, in real time")
    ap.add_argument("--record", nargs="?", const="", metavar="FILE",
                    help="record a session (recordings/mid360_sessie_<time>/); with FILE.cklivox only the raw packets")
    ap.add_argument("--no-configure", action="store_true", help="take the lidar as it is set; send it no configuration")
    ap.add_argument("--no-camera", action="store_true", help="leave the camera off even when the config turns it on")
    ap.add_argument("--osc", help="host:port[,host:port] (overrides the config)")
    ap.add_argument("--view", type=int, help="live view port (overrides the config; 0 = off)")
    ap.add_argument("--telemetry", help="telemetry folder (overrides the config)")
    ap.add_argument("--seconds", type=float, default=0.0, help="stop by itself after N s")
    ap.add_argument("--log", default="info")
    a = ap.parse_args(argv)
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except (AttributeError, ValueError):
        pass
    logging.basicConfig(level=getattr(logging, a.log.upper(), logging.INFO), stream=sys.stdout,
                        format="%(asctime)s %(levelname)-5s %(message)s", datefmt="%Y-%m-%d %H:%M:%S")

    if a.discover:
        found = livox.discover(2.0)
        print(f"{len(found)} Mid-360(s)" + (":" if found else " (cable, power, or this PC not on the lidar's 192.168.1.x?)"))
        for f in found:
            print(f"  {f.ip:15s} serial {f.serial}  type {f.dev_type}  (this PC reaches it as {local_ip_towards(f.ip) or '?'})")
        return 0

    install, path = "", None
    if a.config:
        path = Path(a.config)
    elif a.profile:
        try:
            install, path, why, warning = resolve_install(Path(a.profile), a.install, "mid360")
        except ValueError as e:
            if a.simulate is None:
                log.error("%s", e)
                return 2
            log.warning("%s: simulating with the defaults", e)
            path = None
        else:
            log.info("installation %s (%s): %s", install, why, path)
            if warning:
                log.warning("%s", warning)
    elif a.simulate is None and not a.replay:
        ap.error("--profile or --config (or --simulate, --replay, --discover)")
    try:
        cfg = parse_config(json.loads(path.read_text(encoding="utf-8"))) if path else Mid360Config()
    except (OSError, ValueError) as e:
        log.error("Mid-360 config %s: %s", path, e)
        return 2
    if a.osc:
        cfg.osc = [((h.rpartition(":")[0] or "127.0.0.1"), int(h.rpartition(":")[2])) for h in a.osc.split(",")]
    if a.view is not None:
        cfg.view_port = a.view
    if a.telemetry is not None:
        cfg.telemetry = a.telemetry
    elif cfg.telemetry and path and not Path(cfg.telemetry).is_absolute():
        cfg.telemetry = str(path.parent / cfg.telemetry)
    if a.no_configure:
        cfg.configure = False
    if disable_quick_edit():
        log.info("console: quick edit off (a click in this window no longer freezes the service)")
    if cfg.presence and any(p == 7401 for _, p in cfg.osc):
        log.warning("presence is on and OSC goes to 7401: the radar service must then run with presence off")

    sim, link, imu, camera, s3 = None, None, None, None, None
    telemetry = None
    session_on_start = False
    if a.simulate is not None:
        from .mid360_sim import Scenario, SimMid360, SimSource
        try:
            scenario = Scenario.load(a.simulate) if a.simulate else None
        except ValueError as e:
            log.error("%s", e)
            return 2
        sim = SimMid360(cfg.mount, cfg.screen, scenario)
        source = SimSource(sim, cfg.frame_seconds)
        telemetry = Telemetry("", cfg.instance)                 # a simulation writes no telemetry
        if a.view is None and cfg.view_port == 7413:
            cfg.view_port = 7414                                # leave 7413 to a real service
        log.warning("SIMULATION: no lidar; %s", f"scenario {scenario.name}" if scenario else "an empty street (control panel in the live view)")
    elif a.replay:
        try:
            source = livox.ReplaySource(a.replay, frame_seconds=cfg.frame_seconds, drop_tagged=cfg.drop_tagged)
        except (OSError, ValueError) as e:
            log.error("%s", e)
            return 2
        telemetry = Telemetry("", cfg.instance)
    else:
        recorder = None
        if a.record is not None and a.record.endswith(".cklivox"):
            recorder = livox.Recorder(Path(a.record))
            log.info("recording the raw packets to %s", a.record)
        elif a.record is not None:
            session_on_start = True
        try:
            source = livox.UdpSource("0.0.0.0", cfg.point_port, cfg.frame_seconds, recorder, cfg.drop_tagged)
        except OSError as e:
            log.error("cannot listen on UDP %d: %s (another Mid-360 service, or Livox Viewer, running?)", cfg.point_port, e)
            return 2
        link = LidarLink(cfg)
        if cfg.imu:
            try:
                imu = livox.ImuSource("0.0.0.0")
            except OSError as e:
                log.warning("IMU: cannot listen on UDP %d (%s): the floor fit takes up from the mount", livox.HOST_IMU_PORT, e)
        if cfg.camera.enabled and not a.no_camera:
            from .camera_arms import CameraArms
            camera = CameraArms(cfg.camera)
        if cfg.s3 is not None:
            s3 = S3Poller(cfg.s3["url"], cfg.s3["hz"], cfg.s3["surface"])
            log.info("S3 ground truth from %s (%s, %.0f Hz)", cfg.s3["url"], cfg.s3["surface"], cfg.s3["hz"])
    log.info("mount at (%.2f, %.2f, %.2f) [%s]; screens %.2f..%.2f m wide, %.2f..%.2f m high; zone ±%.2f m, %.2f-%.2f m; OSC %s%s",
             *cfg.mount.t, mount_hash(cfg.mount), cfg.screen.x0, cfg.screen.x1, cfg.screen.z0, cfg.screen.z1, *cfg.zone,
             ", ".join(f"{h}:{p}" for h, p in cfg.osc), "" if cfg.presence else " (hands only: presence from the radars)")
    room_file = None if (a.simulate is not None or a.replay) else RECORDINGS / f"mid360_room_{install or cfg.instance}.npz"
    service = Mid360Service(cfg, source, install, telemetry=telemetry, link=link, sim=sim, config_path=path,
                            camera=camera, imu=imu, s3=s3, room_file=room_file)
    if cfg.view_port:
        if start_view(service, cfg.view_port, cfg.view_host) is None:
            for closable in (camera, imu, s3, source):
                if closable is not None:
                    closable.close()
            return 2
    if session_on_start:
        service.post(lambda now: service.record_start(now, "started with --record"))
    service.run(a.seconds)
    return 0


if __name__ == "__main__":
    sys.exit(main())
