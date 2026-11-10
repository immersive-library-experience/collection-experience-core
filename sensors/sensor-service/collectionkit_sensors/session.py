"""Learning by recording under direction, replaying and measuring
(docs/beeldengeluid-camera-lidar-gebaren.md §2.5, §3.4 and §6).

A session is a folder `recordings/mid360_sessie_<YYYYmmdd_HHMMSS>/` (outside git) with
    lidar.cklivox   the raw lidar packets (livox.Recorder)
    inputs.jsonl    the order in which the loop handled its inputs: {"tProc", "kind": lidar|camera|tick, "t", "seq"}
    camera.jsonl    one row per camera observation (keypoints only, never an image; RTMW adds "hands")
    trace.jsonl     one row per update with every intermediate value
    osc.jsonl       every OSC message that was really sent, after merging
    labels.jsonl    the takes, as events {"action": start|end|redo|skip, "t", "index", "label", ...}
    background.npz  the room the service had learnt when the recording started: occ (float32, the voxel
                    grid of Background), started and last (loop times, NaN = none yet), voxel, lo, shape;
                    a replay starts from it instead of learning the room from the first seconds
    manifest.json   clocks, the full config, mount, projection, camera latency, the Explorer's gains, drops
    report.md       the measurements per take, written at the end of a script and by --report

Labels do not come from keys pressed during the gesture (one person 2 m from the keyboard, 0.3-1 s of
reaction time on a 0.6 s push window) but from scripted takes on the direction page (/regie): spoken
instruction, count-down beeps, a fixed duration. The start of the gesture is found in the data, not at
the take's edge.

A session replays deterministically: the same code, fed in the recorded order with the recorded loop
times, sends the same OSC and writes the same trace, so a recording becomes a regression test:

    python -m collectionkit_sensors.session --replay recordings/mid360_sessie_x [--config override.json] [--report]
"""
from __future__ import annotations

import argparse
import json
import logging
import math
import sys
import time
from dataclasses import asdict, dataclass, field
from datetime import datetime
from pathlib import Path

import numpy as np

from . import livox
from .camera_arms import CamObs, obs_from_row, obs_to_row

log = logging.getLogger("session")

LABELS = ("rust", "ruis", "wijs-stil", "grijp-vast", "pan-links", "pan-rechts", "zoom-in", "zoom-uit",
          "select-stil", "select-duw", "zwaai-langzaam", "raak-midden", "raak-hoek", "sta-op", "anders",
          "ijk-hand", "ijk-hoofd", "loop-weg", "leeg", "terug", "cursor-ijk")
NOT_GESTURES = ("raak-midden", "raak-hoek", "sta-op", "ijk-hand", "ijk-hoofd", "zwaai-langzaam", "loop-weg", "leeg", "terug",
                "cursor-ijk")


def _take(label: str, instruction: str, seconds: float, target=None, **extra) -> dict:
    """extra: 'distance' (m from the screen): the direction page first waits until the person is there
    (within 0.10 m for 1 s; PageDown goes on without); 'hand' (rechts/links): which hand the
    instruction asks for."""
    return {"label": label, "instruction": instruction, "seconds": seconds, "target": target, **extra}


def _hand_for(col: int, row: int) -> str:
    """cursor-ijken: the left column with the left hand, the right column with the right, the middle by turns."""
    return "linker" if col == 0 else "rechter" if col == 2 else ("rechter" if row % 2 == 0 else "linker")


WHERE = (("recht voor het midden", 0.0), ("30 cm naar links", -0.30), ("30 cm naar rechts", 0.30))


SCRIPTS: dict[str, list[dict]] = {
    # 'leeg' learns the room again when it starts (Mid360Service.take_event): at the desk the service
    # starts with someone in the chair, and whatever lies within 0.7 m of a tracked person (monitor,
    # desk, chair) never became room and stuck to them (15-10). replay_session repeats that reset.
    "montage": [
        _take("loop-weg", "Loop de kamer uit, of ver buiten beeld van de lidar", 8),
        _take("leeg", "Blijf weg, de kamer wordt geleerd", 8),
        _take("terug", "Kom terug en ga voor het scherm staan", 8),
        _take("raak-midden", "Vuist op het midden van het scherm, en stil houden", 4),
        _take("raak-hoek", "Vuist op de rechterbovenhoek van het scherm, en stil houden", 4)],
    # Titus 21-10: a take of its own to come back and sit down; wijs-stil began while he was still walking
    # back (154000: no track for its first 2.5 s)
    "pan-zoom-basis": [
        _take("sta-op", "Sta op en stap even uit beeld", 5),
        _take("terug", "Kom terug en ga zitten voor het scherm", 8),
        _take("wijs-stil", "Wijs naar het midden en houd stil", 3, (0.5, 0.5)),
        *[_take("pan-rechts", "Pak vast en schuif naar rechts, dan loslaten", 4, (0.5, 0.5)) for _ in range(3)],
        *[_take("pan-links", "Pak vast en schuif naar links, dan loslaten", 4, (0.5, 0.5)) for _ in range(3)],
        _take("grijp-vast", "Pak vast en houd vast, niet bewegen", 3, (0.5, 0.5)),
        *[_take("zoom-in", "Twee handen vooruit en uit elkaar", 4) for _ in range(2)],
        *[_take("zoom-uit", "Twee handen vooruit en naar elkaar toe", 4) for _ in range(2)],
        _take("select-stil", "Wijs naar het midden en houd stil tot hij kiest", 4, (0.5, 0.5)),
        _take("select-duw", "Wijs naar het midden en duw kort", 4, (0.5, 0.5)),
        _take("ruis", "Praat en gebaar naast het scherm, zoals je gewoon zou doen", 15),
        _take("rust", "Rustig zitten, handen in je schoot", 10)],
    # Titus 19-10: 5 s a point with a count-down, the last 3 s count (CamCal); a failed point is done
    # again (at most 3 times, the direction page); the hand at 0.5 and 1.0 m (twice only 7 cm apart
    # before), and the head, which the lidar sees steadily, at both distances straight, left and right
    # pose (zit/sta) and x (m beside the screen's middle, + = the person's right) with the distance: the
    # direction page asks for the whole set-up before the take, not only the distance (Titus 21-10)
    "ijken-camera": [
        *[_take("ijk-hand", "Wijs met gestrekte arm naar de stip, hand op schouderhoogte, andere arm omlaag, en stil "
                f"(op {str(d).replace('.', ',')} m)", 5, t, distance=d, pose="zit")
          for d in (0.5, 1.0)
          for t in ((0.15, 0.2), (0.85, 0.2), (0.5, 0.5), (0.15, 0.8), (0.85, 0.8))],
        *[_take("ijk-hoofd", f"Zit, kijk naar het scherm, {where}, handen omlaag, en stil (op {str(d).replace('.', ',')} m)", 5, None,
                distance=d, pose="zit", x=x)
          for d in (0.5, 1.0) for where, x in WHERE],
        # standing too (19-10, after the lens calibration): heads at two heights pin the camera's tilt, which
        # seated heads alone at one height leave loose. Under the lidar of 21-10 (2.27 m, 5 cm in front of the
        # glass) a standing head (crown ~1.75 m) stays below the band's +52 degrees only up to ~0.7 m: 0.5/0.6
        *[_take("ijk-hoofd", f"Sta, kijk naar het scherm, {where}, handen omlaag, en stil (op {str(d).replace('.', ',')} m)", 5, None,
                distance=d, pose="sta", x=x)
          for d in (0.5, 0.6) for where, x in WHERE],
        _take("zwaai-langzaam", "Wijs naar het scherm en zwaai langzaam heen en weer", 10)],
    # Titus 19-10: the cursor 1:1 on the screen itself, without clicking: 9 dots, the uncorrected cursor
    # per dot (the median of the take's last 2 s) against the dot, then an affine correction (cursor.affine).
    # Both hands, so the one affine fits both: on 20-10 a right-arm fit made the left arm worse unless the
    # hand was carried on to the fingertip (modellab, run B: body.handExtend 0.165, then 2.6 cm for both).
    # Each hand its own side (Titus 21-10: reaching across the body gave the largest errors, 9.5-13.8 cm
    # against the S3), the middle column by turns, so each hand still spans both directions
    "cursor-ijken": [
        _take("cursor-ijk", f"Wijs met je {_hand_for(i, j)}hand naar de stip en houd stil", 4, (u, v),
              hand="rechts" if _hand_for(i, j) == "rechter" else "links")
        for j, v in enumerate((0.1, 0.5, 0.9)) for i, u in enumerate((0.1, 0.5, 0.9))],
    # Titus 25-10: point with the whole flat hand instead of the finger (to cue in the etalage). The lidar above sees
    # a flat hand, palm down, as a broad lump, a finger as a few points or none, so the arm's end falls short of the
    # fingertip and body.handExtend carries it on 6 cm. The same 9 dots, to compare handExtend 0 / 0.03 / 0.06 on
    # the open hand against the finger takes before the 6 cm can go
    "cursor-ijken-hand": [
        _take("cursor-ijk", f"Wijs met je open {_hand_for(i, j)}hand naar de stip: vingers gestrekt en tegen elkaar, "
              "handpalm omlaag. Houd stil", 4, (u, v), hand="rechts" if _hand_for(i, j) == "rechter" else "links")
        for j, v in enumerate((0.1, 0.5, 0.9)) for i, u in enumerate((0.1, 0.5, 0.9))],
    "select": [
        *[_take("select-stil", "Wijs naar de stip en houd stil tot hij kiest", 4, t)
          for t in ((0.25, 0.3), (0.75, 0.3), (0.25, 0.7), (0.75, 0.7))],
        *[_take("select-duw", "Wijs naar de stip en duw kort", 4, t)
          for t in ((0.25, 0.3), (0.75, 0.3), (0.25, 0.7), (0.75, 0.7))]],
}


# ---- recording --------------------------------------------------------------------------------------
class SessionRecorder:
    """Opens every file at once (on the main loop) and appends rows; the lidar packets go through
    livox.UdpSource.set_recorder. Nothing here reads a clock except the manifest's pair of clocks."""

    FILES = ("inputs", "camera", "trace", "osc", "labels", "s3", "touch")

    def __init__(self, folder: Path, manifest: dict) -> None:
        self.folder = Path(folder)
        self.folder.mkdir(parents=True, exist_ok=False)
        self.manifest = dict(manifest)
        self.manifest.setdefault("wallclock", datetime.now().isoformat(timespec="milliseconds"))
        self.manifest.setdefault("perf", time.perf_counter())
        self.manifest.setdefault("drops", {"lidarFrames": 0, "camObs": 0})
        self.manifest.setdefault("frozen", True)
        self._fh = {name: open(self.folder / f"{name}.jsonl", "w", encoding="utf-8", newline="\n") for name in self.FILES}
        self.rows = {name: 0 for name in self.FILES}
        self._write_manifest()
        self._lidar: livox.Recorder | None = None
        self.since = self.manifest["perf"]

    def _write_manifest(self) -> None:
        (self.folder / "manifest.json").write_text(json.dumps(self.manifest, indent=1, ensure_ascii=False), encoding="utf-8")

    def _row(self, name: str, row: dict) -> None:
        self._fh[name].write(json.dumps(row, ensure_ascii=False, separators=(",", ":")) + "\n")
        self.rows[name] += 1

    def lidar_recorder(self) -> livox.Recorder:
        if self._lidar is None:
            self._lidar = livox.Recorder(self.folder / "lidar.cklivox")
        return self._lidar

    def background(self, state: dict) -> None:
        """The learnt room at the start (pointcloud.Background.state), written once."""
        np.savez_compressed(self.folder / "background.npz", occ=state["occ"].astype(np.float32),
                            started=np.float64(np.nan if state["started"] is None else state["started"]),
                            last=np.float64(np.nan if state["last"] is None else state["last"]),
                            voxel=np.float64(state["voxel"]), lo=np.asarray(state["lo"], dtype=np.float64),
                            shape=np.asarray(state["shape"], dtype=np.int64))

    def input(self, t_proc: float, kind: str, t: float, seq: int) -> None:
        self._row("inputs", {"tProc": round(t_proc, 6), "kind": kind, "t": round(t, 6), "seq": seq})

    def camera(self, obs: CamObs) -> None:
        self._row("camera", obs_to_row(obs))

    def trace(self, row: dict) -> None:
        self._row("trace", row)

    def s3(self, row: dict) -> None:
        """A poll of the S3's touches on the glass (ground truth next to the cursors): tProc + tracks."""
        self._row("s3", row)

    def touch(self, row: dict) -> None:
        """A touch on the direction page itself (the screen is a touchscreen): tProc, u, v, type, label."""
        self._row("touch", row)

    def osc(self, t: float, addr: str, args: list) -> None:
        self._row("osc", {"t": round(t, 6), "addr": addr, "args": [a if isinstance(a, (str, int)) else round(float(a), 6) for a in args]})

    def take(self, t: float, action: str, index: int, label: str, *, script: str = "", instruction: str = "",
             target=None, note: str | None = None) -> None:
        self._row("labels", {"action": action, "t": round(t, 6), "index": index, "label": label, "script": script,
                             "instruction": instruction, "target": list(target) if target else None, "note": note})
        self._fh["labels"].flush()

    def set_drops(self, lidar_frames: int, cam_obs: int) -> None:
        self.manifest["drops"] = {"lidarFrames": int(lidar_frames), "camObs": int(cam_obs)}

    def size_mb(self) -> float:
        total = sum(p.stat().st_size for p in self.folder.iterdir() if p.is_file())
        return round(total / 1e6, 1)

    def flush(self) -> None:
        for f in self._fh.values():
            f.flush()

    def close(self) -> None:
        for f in self._fh.values():
            f.close()
        if self._lidar is not None:
            self._lidar.close()
        self.manifest["closed"] = datetime.now().isoformat(timespec="milliseconds")
        self.manifest["rows"] = dict(self.rows)
        self._write_manifest()


# ---- replaying ----------------------------------------------------------------------------------------
class RecordedSource:
    """A source for replaying: frames rebuilt from lidar.cklivox with livox.FrameAssembler (so with the
    same point times), frame.t = the recorded arrival of the packet that closed it. `advance_to(t)`
    readies the frame the live loop took (frames it skipped are skipped here too); latest() gives it
    once. last_packet, packets and sender as UdpSource."""

    def __init__(self, path: str | Path, frame_seconds: float = 0.1, drop_tagged: bool = False) -> None:
        self.path = Path(path)
        self.assembler = livox.FrameAssembler(frame_seconds, drop_tagged)
        self._rows = livox.read_recording(self.path) if self.path.exists() else iter(())
        self._ready: livox.Frame | None = None
        self._pending: livox.Frame | None = None
        self.packets = 0
        self.dropped = 0
        self.missing = 0                     # frames the live loop took that the recording does not hold
        self.last_packet = 0.0
        self.sender = f"replay {self.path.parent.name}"

    def push(self, frame: livox.Frame) -> None:
        self._ready = frame

    def advance_to(self, t_frame: float, tol: float = 2e-6) -> bool:
        """Readies the frame that closed at `t_frame`. A frame the recording does not hold (the one the
        live loop took just before the recorder started) leaves this step without a frame; a later frame
        that turned up meanwhile waits for its own row."""
        while True:
            frame = self._pending
            self._pending = None
            if frame is None:
                frame = self._next_frame()
                if frame is None:
                    return False
            if abs(frame.t - t_frame) <= tol:
                self._ready = frame
                return True
            if frame.t > t_frame + tol:
                self._pending = frame
                self.missing += 1
                return False
            self.dropped += 1

    def _next_frame(self) -> livox.Frame | None:
        for t, data in self._rows:
            pkt = livox.parse_point_packet(data)
            if pkt is None:
                continue
            self.packets += 1
            self.last_packet = t
            frame = self.assembler.add(pkt, t)
            if frame is not None:
                return frame
        return None

    def latest(self) -> livox.Frame | None:
        f, self._ready = self._ready, None
        return f

    def close(self) -> None:
        close = getattr(self._rows, "close", None)
        if close:
            close()


@dataclass
class ReplayResult:
    osc: list[tuple[float, str, list]]
    trace: list[dict]


def read_background(folder: str | Path) -> dict | None:
    """background.npz as Background.restore takes it, or None (recordings from before 17-10 have none)."""
    path = Path(folder) / "background.npz"
    if not path.exists():
        return None
    with np.load(path) as z:
        def t(name):
            v = float(z[name])
            return None if math.isnan(v) else v
        return {"occ": z["occ"].astype(np.float32), "started": t("started"), "last": t("last"),
                "voxel": float(z["voxel"]), "lo": z["lo"].astype(float), "shape": tuple(int(v) for v in z["shape"])}


def _rows(path: Path) -> list[dict]:
    if not path.exists():
        return []
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]


def _merge(base: dict, over: dict) -> dict:
    out = dict(base)
    for k, v in over.items():
        out[k] = _merge(out[k], v) if isinstance(v, dict) and isinstance(out.get(k), dict) else v
    return out


def replay_session(folder: str | Path, service_factory, *, config_override: dict | None = None) -> ReplayResult:
    """Deterministic: a fresh service from manifest.config (+ override) walks inputs.jsonl in order:
    a lidar row readies the recorded frame and steps at tProc; a camera row steps with that observation;
    a tick steps at tProc. No wall clock, no speed. OSC through the sink, the trace through the hook.
    It starts from the room the live service had learnt (background.npz, when the recording has one and
    the mount and the grid are the same: the room is learnt in the window frame of the recorded mount),
    and repeats the reset of every take 'leeg' before the first input at or after its start, as the live
    loop ran it at the start of that step.

    service_factory(config dict, source, osc_sink, trace_sink, manifest) -> an object with step(now, cam_obs=None)."""
    folder = Path(folder)
    manifest = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
    cfg = _merge(manifest.get("config", {}), config_override or {})
    # an override's camera.latencyS counts (to try another latency on a recording), else the recorded one
    latency = next((float(v) for v in (((config_override or {}).get("camera") or {}).get("latencyS"),
                                       (manifest.get("camera") or {}).get("latencyS")) if v is not None), 0.06)
    lidar_cfg = cfg.get("lidar", {})
    source = RecordedSource(folder / "lidar.cklivox", float(lidar_cfg.get("frameSeconds", 0.1)), bool(lidar_cfg.get("dropTagged", False)))
    osc: list[tuple[float, str, list]] = []
    trace: list[dict] = []
    service = service_factory(cfg, source, lambda t, a, x: osc.append((t, a, list(x))), trace.append, manifest)
    room = read_background(folder)
    if room is not None and cfg.get("mount") != (manifest.get("config") or {}).get("mount"):
        log.warning("%s: replayed on another mount than recorded: background.npz does not fit, the replay learns the room itself", folder)
    elif room is not None and not service.pipeline.background.restore(room):
        log.warning("%s: background.npz was learnt on another grid (roi or voxel changed): the replay learns the room itself", folder)
    resets = sorted(float(r["t"]) for r in _rows(folder / "labels.jsonl") if r.get("action") == "start" and r.get("label") == "leeg")
    cams = {int(r["seq"]): r for r in _rows(folder / "camera.jsonl")}
    for row in _rows(folder / "inputs.jsonl"):
        kind, t_proc = row["kind"], float(row["tProc"])
        while resets and resets[0] <= t_proc:
            service.reset_room(resets.pop(0))
        if kind == "lidar":
            source.advance_to(float(row["t"]))
            service.step(t_proc)
        elif kind == "camera":
            cam = cams.get(int(row["seq"]))
            service.step(t_proc, obs_from_row(cam, latency) if cam else None)
        else:
            service.step(t_proc)
    source.close()
    return ReplayResult(osc, trace)


# ---- measuring ------------------------------------------------------------------------------------------
@dataclass
class Take:
    index: int
    label: str
    t0: float
    t1: float
    script: str = ""
    instruction: str = ""
    target: tuple[float, float] | None = None
    discarded: bool = False
    note: str = ""


def read_takes(path: Path) -> list[Take]:
    """The take events start/end/redo/skip, in time order (or rows with t0/t1)."""
    rows = _rows(path)
    takes: list[Take] = []
    if rows and "t0" in rows[0]:
        for r in rows:
            tgt = r.get("target")
            takes.append(Take(int(r.get("take", len(takes))), str(r["label"]), float(r["t0"]), float(r["t1"]),
                              str(r.get("script", "")), str(r.get("instruction", "")), tuple(tgt) if tgt else None,
                              bool(r.get("discarded", False)), str(r.get("note") or "")))
        return takes
    cur: Take | None = None
    for r in rows:
        action, t = r.get("action"), float(r.get("t", 0.0))
        if action == "start":
            tgt = r.get("target")
            cur = Take(int(r.get("index", len(takes))), str(r.get("label", "")), t, t, str(r.get("script", "")),
                       str(r.get("instruction", "")), tuple(tgt) if tgt else None)
        elif action in ("end", "skip") and cur is not None:
            cur.t1, cur.discarded = t, action == "skip"
            takes.append(cur)
            cur = None
        elif action == "redo" and takes:
            takes[-1].discarded = True
    return takes


@dataclass
class TakeReport:
    take: int
    label: str
    t0: float
    t1: float
    seconds: float
    seen_lidar: float | None = None
    seen_camera: float | None = None
    depth_held: float | None = None
    cursor_hz: float = 0.0
    onset: float | None = None
    first_intent_delay: float | None = None
    grabs: int = 0
    releases: int = 0
    du_net: float = 0.0
    du_screenwidths: float = 0.0
    sign_ok: bool | None = None
    drag_reversals: float = 0.0
    selects: int = 0
    selects_false: int = 0
    select_error: float | None = None
    zoom_cycles: int = 0
    zoom_s_end: float | None = None
    zoom_factor: float | None = None
    zoom_jitter: float | None = None
    drags_during_zoom: int = 0
    jitter_u: float | None = None
    jitter_v: float | None = None
    jitter_cm: float | None = None
    cursor_lag_ms: float | None = None
    present_on: int = 0
    ok: bool | None = None
    reason: str = ""


@dataclass
class Report:
    mode: str
    takes: list[TakeReport]
    totals: dict = field(default_factory=dict)


def _in(t: float, take: Take) -> bool:
    return take.t0 <= t <= take.t1


def evaluate(folder: str | Path, result: ReplayResult) -> Report:
    """Per take the measurements of design §6, and the pass criteria fixed beforehand."""
    folder = Path(folder)
    manifest = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
    cfg = manifest.get("config", {})
    screen = cfg.get("screen", {})
    screen_w = float(screen.get("x1", 1.012)) - float(screen.get("x0", -1.012))
    explorer = manifest.get("explorer", {}) or {}
    zoom_gain = float(explorer.get("zoomGain", 0.55))
    takes = [t for t in read_takes(folder / "labels.jsonl") if not t.discarded]
    modes = {r.get("mode") for r in result.trace if r.get("mode")}
    out: list[TakeReport] = []
    for tk in takes:
        rep = TakeReport(tk.index, tk.label, tk.t0, tk.t1, round(tk.t1 - tk.t0, 2))
        osc = [(t, a, x) for t, a, x in result.osc if _in(t, tk)]
        trace = [r for r in result.trace if _in(r["tProc"], tk)]
        lid = [r for r in trace if r.get("kind") == "lidar"]
        cam = [r for r in trace if r.get("kind") == "camera"]
        if lid:
            rep.seen_lidar = round(sum(1 for r in lid if any(a.get("points", 0) > 0 for a in r.get("arms", []))) / len(lid), 2)
        if cam:
            rep.seen_camera = round(sum(1 for r in cam if r.get("camFound")) / len(cam), 2)
            held = [r for r in cam if any(a.get("depthSource") == "held" for a in r.get("arms", []))]
            rep.depth_held = round(len(held) / len(cam), 2)
        cursor = [(t, x) for t, a, x in osc if a == "/hand/0/cursor"]
        rep.cursor_hz = round(len(cursor) / max(rep.seconds, 1e-3), 1)
        rep.grabs = sum(1 for t, a, x in osc if a == "/intent/grab" and x and x[0] == 1)
        rep.releases = sum(1 for t, a, x in osc if a == "/intent/grab" and x and x[0] == 0)
        rep.present_on = sum(1 for t, a, x in osc if a == "/hand/0/present" and x and x[0] == 1)
        drags = [(t, x) for t, a, x in osc if a == "/intent/drag"]
        rep.du_net = round(sum(float(x[0]) for _, x in drags), 4)
        rep.du_screenwidths = round(abs(rep.du_net), 4)
        signs = [math.copysign(1, float(x[0])) for _, x in drags if abs(float(x[0])) > 0.002]
        rep.drag_reversals = float(sum(1 for a, b in zip(signs, signs[1:]) if a != b))
        sel = [(t, x) for t, a, x in osc if a == "/intent/select"]
        rep.selects = len(sel)
        if tk.label.startswith("select"):
            if sel and tk.target:
                rep.select_error = round(min(math.hypot(float(x[0]) - tk.target[0], float(x[1]) - tk.target[1]) for _, x in sel), 3)
        else:
            rep.selects_false = len(sel)
        zoom_on = [t for t, a, x in osc if a == "/intent/zoom_active" and x and x[0] == 1]
        rep.zoom_cycles = len(zoom_on)
        zooms = [(t, float(x[0])) for t, a, x in osc if a == "/intent/zoom"]
        if zooms:
            rep.zoom_s_end = round(zooms[-1][1], 3)
            rep.zoom_factor = round(rep.zoom_s_end ** zoom_gain, 3) if rep.zoom_s_end > 0 else None
            if len(zooms) >= 3:
                rep.zoom_jitter = round(float(np.std(np.diff([s for _, s in zooms]))), 4)
        zoom_spans = []
        active = None
        for t, a, x in osc:
            if a == "/intent/zoom_active":
                if x and x[0] == 1:
                    active = t
                elif active is not None:
                    zoom_spans.append((active, t))
                    active = None
        if active is not None:
            zoom_spans.append((active, tk.t1))
        rep.drags_during_zoom = sum(1 for t, _ in drags if any(a <= t <= b for a, b in zoom_spans))
        if tk.label in ("wijs-stil", "select-stil") and cursor:
            last = [x for t, x in cursor if t >= tk.t1 - 2.0]
            if len(last) >= 5:
                u = np.array([float(x[0]) for x in last])
                v = np.array([float(x[1]) for x in last])
                rep.jitter_u, rep.jitter_v = round(float(np.std(u)), 4), round(float(np.std(v)), 4)
                rep.jitter_cm = round(float(np.std(u)) * screen_w * 100, 2)
        rep.onset = _onset(trace, tk.label.startswith(("pan", "zoom", "grijp")) or tk.label == "select-duw")
        firsts = [t for t, a, x in osc if (a == "/intent/grab" and x and x[0] == 1) or (a == "/intent/zoom_active" and x and x[0] == 1)
                  or a == "/intent/select"]
        if rep.onset is not None and firsts:
            later = [t for t in firsts if t >= rep.onset - 0.05]
            if later:
                rep.first_intent_delay = round(later[0] - rep.onset, 3)
        rep.ok, rep.reason = _judge(tk, rep)
        out.append(rep)
    report = Report("fused" if "fused" in modes else "lidar-only", out)
    report.totals = _totals(out, takes)
    return report


def _onset(trace: list[dict], push: bool) -> float | None:
    """The start of the gesture from the data, not the take's edge. For a push (pan, zoom, select by
    pushing): the hand-to-eye distance starting to rise (4 cm above its low). Otherwise, or without
    one: the cursor starting to move (0.3 screen widths a second)."""
    if push:
        for r in trace:
            for a in r.get("arms", []):
                if a.get("extension") is not None and a.get("extLow") is not None and a["extension"] - a["extLow"] >= 0.04:
                    return float(r["tProc"])
    prev = None
    for r in trace:
        cur = r.get("cursorRaw")
        if prev is not None and cur is not None and prev[1] is not None:
            dt = r["tProc"] - prev[0]
            if dt > 0 and math.hypot(cur[0] - prev[1][0], cur[1] - prev[1][1]) / dt >= 0.3:
                return float(r["tProc"])
        prev = (r["tProc"], cur)
    return None


def _judge(tk: Take, r: TakeReport) -> tuple[bool | None, str]:
    """The pass criteria of design §6, per take."""
    lab = tk.label
    if lab in ("pan-links", "pan-rechts"):
        want = 1 if lab == "pan-rechts" else -1
        r.sign_ok = r.du_net * want > 0
        fails = []
        if r.grabs != 1:
            fails.append(f"{r.grabs} grabs (1)")
        if not r.sign_ok:
            fails.append("verkeerde kant op")
        if r.du_screenwidths < 0.15:
            fails.append(f"|du| {r.du_screenwidths:.2f} < 0.15")
        if r.selects:
            fails.append(f"{r.selects} selects")
        if r.releases > r.grabs:
            fails.append(f"{r.releases - r.grabs} extra releases")
        if r.first_intent_delay is not None and r.first_intent_delay > 0.5:
            fails.append(f"onset->grab {r.first_intent_delay:.2f} s > 0.5")
        if r.grabs == 0 and r.seen_lidar is not None and r.seen_lidar < 0.5:
            fails.append(f"arm maar {r.seen_lidar:.0%} gezien door de lidar")
        return not fails, "; ".join(fails) or "ok"
    if lab in ("zoom-in", "zoom-uit"):
        fails = []
        if r.zoom_cycles != 1:
            fails.append(f"{r.zoom_cycles} zoomcycli (1)")
        s = r.zoom_s_end
        if s is None or s <= 0:
            fails.append("geen zoom")
        else:
            want = 1 if lab == "zoom-in" else -1
            if want * math.log(s) < math.log(1.3):
                fails.append(f"s_eind {s:.2f}: niet ver genoeg de goede kant op (1.3x)")
        if r.drags_during_zoom:
            fails.append(f"{r.drags_during_zoom} drags tijdens het zoomen")
        return not fails, "; ".join(fails) or "ok"
    if lab in ("rust", "ruis"):
        fails = []
        if r.grabs:
            fails.append(f"{r.grabs} grabs in {lab}")
        minutes = max(r.seconds / 60.0, 1e-6)
        if r.present_on / minutes > 1.0:
            fails.append(f"{r.present_on} keer een hand in {r.seconds:.0f} s")
        if r.selects_false:
            fails.append(f"{r.selects_false} selects")
        return not fails, "; ".join(fails) or "ok"
    if lab == "wijs-stil":
        if r.jitter_u is None:
            return False, "geen cursor in de laatste 2 s"
        ok = max(r.jitter_u, r.jitter_v or 0.0) <= 0.02 and not r.grabs
        return ok, "ok" if ok else f"trilling {max(r.jitter_u, r.jitter_v or 0.0):.3f} > 0.02 of een grab"
    if lab in ("select-stil", "select-duw"):
        if r.selects != 1:
            return False, f"{r.selects} selects (1)"
        if r.select_error is not None and r.select_error > 0.1:
            return False, f"select {r.select_error:.2f} naast de stip"
        return True, "ok"
    if lab == "grijp-vast":
        ok = r.grabs == 1 and r.releases == 0 and r.du_screenwidths < 0.05
        return ok, "ok" if ok else f"{r.grabs} grabs, {r.releases} releases, du {r.du_screenwidths:.2f}"
    return None, ""


def _totals(out: list[TakeReport], takes: list[Take]) -> dict:
    def share(labels) -> tuple[int, int]:
        rs = [r for r in out if r.label in labels and r.ok is not None]
        return sum(1 for r in rs if r.ok), len(rs)
    pan_ok, pan_n = share(("pan-links", "pan-rechts"))
    zoom_ok, zoom_n = share(("zoom-in", "zoom-uit"))
    quiet = [r for r in out if r.label in ("rust", "ruis")]
    quiet_s = sum(r.seconds for r in quiet)
    stil = [r for r in out if r.label == "wijs-stil" and r.jitter_u is not None]
    return {"pan": f"{pan_ok}/{pan_n}", "panPass": pan_n > 0 and pan_ok >= math.ceil(0.8 * pan_n),
            "zoom": f"{zoom_ok}/{zoom_n}", "zoomPass": zoom_n > 0 and zoom_ok >= math.ceil(0.7 * zoom_n),
            "falsePresentPerMin": round(sum(r.present_on for r in quiet) / max(quiet_s / 60.0, 1e-6), 2) if quiet else None,
            "grabsInQuiet": sum(r.grabs for r in quiet),
            "jitterStill": round(max(max(r.jitter_u, r.jitter_v or 0) for r in stil), 4) if stil else None,
            "takes": len(out), "discarded": 0}


def _fmt(v) -> str:
    if v is None:
        return "-"
    if isinstance(v, bool):
        return "ja" if v else "nee"
    if isinstance(v, float):
        return f"{v:.2f}" if abs(v) < 100 else f"{v:.0f}"
    return str(v)


def write_report(folder: str | Path, report: Report, name: str = "report.md") -> Path:
    folder = Path(folder)
    manifest = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
    explorer = manifest.get("explorer", {}) or {}
    px = float(explorer.get("w", 1920)) * float(explorer.get("dragGain", 1.15))
    cols = ("take", "label", "s", "lidar %", "camera %", "diepte vast %", "cursor Hz", "onset→intent s", "grabs/releases",
            "du (schermbr.)", "Explorer px", "selects (vals)", "zoom s_eind → factor", "zoomcycli", "trilling cm",
            "oordeel", "reden")
    lines = [f"# Sessie {folder.name}: {report.mode}", "", f"Gemaakt {datetime.now():%Y-%m-%d %H:%M}. "
             f"Criteria vooraf vastgelegd (ontwerp §6).", "", "| " + " | ".join(cols) + " |", "|" + "---|" * len(cols)]
    for r in report.takes:
        lines.append("| " + " | ".join([
            str(r.take), r.label, _fmt(r.seconds), _fmt(None if r.seen_lidar is None else 100 * r.seen_lidar),
            _fmt(None if r.seen_camera is None else 100 * r.seen_camera), _fmt(None if r.depth_held is None else 100 * r.depth_held),
            _fmt(r.cursor_hz), _fmt(r.first_intent_delay), f"{r.grabs}/{r.releases}", _fmt(r.du_net), f"{r.du_net * px:.0f}",
            f"{r.selects} ({r.selects_false})", f"{_fmt(r.zoom_s_end)} → {_fmt(r.zoom_factor)}", str(r.zoom_cycles),
            _fmt(r.jitter_cm), _fmt(r.ok), r.reason.replace("|", "/")]) + " |")
    t = report.totals
    lines += ["", "## Totalen", "",
              f"- pannen: {t['pan']} ({'gehaald' if t['panPass'] else 'niet gehaald'}: ≥ 80 %)",
              f"- zoomen: {t['zoom']} ({'gehaald' if t['zoomPass'] else 'niet gehaald'}: ≥ 70 %)",
              f"- valse handen in rust en ruis: {_fmt(t['falsePresentPerMin'])} per minuut (≤ 1); grabs: {t['grabsInQuiet']} (0)",
              f"- trilling bij wijs-stil: {_fmt(t['jitterStill'])} schermbreedte (≤ 0.02)", ""]
    path = folder / name
    path.write_text("\n".join(lines), encoding="utf-8")
    return path


def report_to_dict(report: Report) -> dict:
    return {"mode": report.mode, "takes": [asdict(r) for r in report.takes], "totals": report.totals}


# ---- command line -----------------------------------------------------------------------------------------
def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="session", description="replay a recorded Mid-360 session and measure it")
    ap.add_argument("--replay", required=True, help="the session folder")
    ap.add_argument("--config", help="a JSON file merged over the recorded config (to try other settings)")
    ap.add_argument("--report", action="store_true", help="write report.md (or report-<config>.md with --config)")
    ap.add_argument("--log", default="warning")
    a = ap.parse_args(argv)
    logging.basicConfig(level=getattr(logging, a.log.upper(), logging.WARNING), format="%(levelname)-5s %(message)s")
    from .mid360_service import replay_factory
    override = json.loads(Path(a.config).read_text(encoding="utf-8")) if a.config else None
    t0 = time.perf_counter()
    result = replay_session(a.replay, replay_factory, config_override=override)
    report = evaluate(a.replay, result)
    print(f"{len(result.osc)} OSC messages, {len(result.trace)} trace rows, {len(report.takes)} takes "
          f"({time.perf_counter() - t0:.1f} s)")
    for r in report.takes:
        print(f"  {r.take:3d} {r.label:14s} {_fmt(r.ok):4s} {r.reason}")
    if a.report:
        name = f"report-{Path(a.config).stem}.md" if a.config else "report.md"
        print("report:", write_report(a.replay, report, name))
    return 0


if __name__ == "__main__":
    sys.exit(main())
