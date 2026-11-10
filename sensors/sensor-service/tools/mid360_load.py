"""What does the Mid-360 service cost on this machine? (Titus 17-10: measure before choosing between one
Dell 3260 for the screen wall and the sensors, or a second one.)

Runs the service in this process for --seconds, without camera, live view or telemetry, OSC to an
unused port, and reports:
- the pipeline per lidar frame (points -> people -> gestures -> OSC): mean, p95 and max in ms, against
  the 100 ms a frame lasts at 10 Hz;
- processor: CPU seconds of this process per wall second over all its threads (receiving, pipeline,
  OSC); 1.00 = one core fully busy;
- memory: working set at the end and its peak.
The first --warmup seconds (learning the room) do not count.

Sources: a recording (--recording lidar.cklivox, played in real time, looped), or the simulator
(--simulate demo, with the etalage defaults when no config is given: lidar at 3.4 m, a street with
people). With the simulator only the per-frame times count: its own ray casting costs CPU too.

    python tools/mid360_load.py --profile ..\\..\\profiles\\beeldengeluid --install bureau --recording recordings\\<session>\\lidar.cklivox
    python tools/mid360_load.py --simulate demo
    ... --thin 1 (every point)   ... --out load.json (to compare machines)
"""
from __future__ import annotations

import argparse
import ctypes
import json
import logging
import os
import platform
import sys
import threading
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from collectionkit_sensors import livox  # noqa: E402
from collectionkit_sensors.mid360_service import Mid360Config, Mid360Service, parse_config  # noqa: E402
from collectionkit_sensors.osc_out import MID360_COALESCE, OscOut  # noqa: E402
from collectionkit_sensors.radar_service import Telemetry, resolve_install  # noqa: E402


def memory_mb() -> tuple[float | None, float | None]:
    """(working set, peak working set) of this process in MB; Windows only, else (None, None)."""
    if os.name != "nt":
        return None, None

    class Counters(ctypes.Structure):
        _fields_ = [("cb", ctypes.c_ulong), ("PageFaultCount", ctypes.c_ulong),
                    ("PeakWorkingSetSize", ctypes.c_size_t), ("WorkingSetSize", ctypes.c_size_t),
                    ("QuotaPeakPagedPoolUsage", ctypes.c_size_t), ("QuotaPagedPoolUsage", ctypes.c_size_t),
                    ("QuotaPeakNonPagedPoolUsage", ctypes.c_size_t), ("QuotaNonPagedPoolUsage", ctypes.c_size_t),
                    ("PagefileUsage", ctypes.c_size_t), ("PeakPagefileUsage", ctypes.c_size_t)]
    k32 = ctypes.windll.kernel32
    k32.GetCurrentProcess.restype = ctypes.c_void_p
    k32.K32GetProcessMemoryInfo.argtypes = [ctypes.c_void_p, ctypes.POINTER(Counters), ctypes.c_ulong]
    c = Counters()
    c.cb = ctypes.sizeof(Counters)
    if not k32.K32GetProcessMemoryInfo(k32.GetCurrentProcess(), ctypes.byref(c), c.cb):
        return None, None
    return c.WorkingSetSize / 2 ** 20, c.PeakWorkingSetSize / 2 ** 20


def cpu_name() -> str:
    if os.name == "nt":
        try:
            import winreg
            with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r"HARDWARE\DESCRIPTION\System\CentralProcessor\0") as k:
                return str(winreg.QueryValueEx(k, "ProcessorNameString")[0]).strip()
        except OSError:
            pass
    return platform.processor() or "?"


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--profile")
    ap.add_argument("--install")
    ap.add_argument("--config")
    ap.add_argument("--recording", help="a lidar.cklivox (or .cklivox) to play in real time, looped")
    ap.add_argument("--simulate", metavar="SCENARIO", help="the simulator instead of a recording (e.g. demo)")
    ap.add_argument("--seconds", type=float, default=60.0)
    ap.add_argument("--warmup", type=float, default=5.0)
    ap.add_argument("--thin", type=float, help="override thin.keep (1 = every point)")
    ap.add_argument("--out", help="write the numbers as JSON")
    a = ap.parse_args()
    logging.basicConfig(level=logging.WARNING, format="%(levelname)s %(message)s")
    if bool(a.recording) == bool(a.simulate):
        ap.error("give --recording or --simulate")

    path = Path(a.config) if a.config else None
    if path is None and a.profile:
        _, path, _, _ = resolve_install(Path(a.profile), a.install, "mid360")
    cfg = parse_config(json.loads(path.read_text(encoding="utf-8"))) if path else Mid360Config()
    if a.thin is not None:
        cfg.thin_keep = min(1.0, max(0.05, a.thin))

    sim = None
    if a.simulate:
        from collectionkit_sensors.mid360_sim import Scenario, SimMid360, SimSource
        sim = SimMid360(cfg.mount, cfg.screen, Scenario.load(a.simulate))
        source = SimSource(sim, cfg.frame_seconds)
        what = f"simulator '{a.simulate}'"
    else:
        source = livox.ReplaySource(a.recording, speed=1.0, loop=True, frame_seconds=cfg.frame_seconds,
                                    drop_tagged=cfg.drop_tagged)
        what = f"recording {Path(a.recording).parent.name or a.recording}"
    osc = OscOut("127.0.0.1", [7499], cfg.osc_rate, coalesce=MID360_COALESCE)
    svc = Mid360Service(cfg, source, "load", osc=osc, telemetry=Telemetry("", "load"), sim=sim)

    ms: list[float] = []
    points: list[int] = []
    t_start = time.perf_counter()
    inner = svc._on_lidar

    def timed(frame, now):
        t0 = time.perf_counter()
        out = inner(frame, now)
        if t0 - t_start >= a.warmup:
            ms.append(1000.0 * (time.perf_counter() - t0))
            points.append(len(frame.xyz))
        return out
    svc._on_lidar = timed
    mark: dict = {}

    def at_warmup():
        mark["cpu"], mark["wall"] = sum(os.times()[:2]), time.perf_counter()
    timer = threading.Timer(a.warmup, at_warmup)
    timer.start()
    svc.run(a.warmup + a.seconds)
    cpu_end, wall_end = sum(os.times()[:2]), time.perf_counter()
    timer.cancel()
    if not ms or "cpu" not in mark:
        print("no lidar frames measured")
        return 1
    cores = (cpu_end - mark["cpu"]) / max(wall_end - mark["wall"], 1e-6)
    ws, peak = memory_mb()
    t = np.array(ms)
    res = {"machine": {"cpu": cpu_name(), "logicalCpus": os.cpu_count(), "python": platform.python_version()},
           "source": what, "config": str(path) if path else "defaults (etalage)", "thin": cfg.thin_keep,
           "seconds": round(wall_end - mark["wall"], 1), "frames": len(ms), "fps": round(len(ms) / max(wall_end - mark["wall"], 1e-6), 1),
           "pointsPerFrame": int(np.median(points)),
           "pipelineMs": {"mean": round(float(t.mean()), 2), "p95": round(float(np.percentile(t, 95)), 2), "max": round(float(t.max()), 2)},
           "cores": round(cores, 3), "workingSetMb": None if ws is None else round(ws), "peakWorkingSetMb": None if peak is None else round(peak)}
    print(f"{res['machine']['cpu']} ({res['machine']['logicalCpus']} logical), Python {res['machine']['python']}")
    print(f"{what}, thin {cfg.thin_keep:g}: {res['frames']} frames in {res['seconds']:.0f} s ({res['fps']}/s), "
          f"{res['pointsPerFrame']} points per frame")
    p = res["pipelineMs"]
    print(f"pipeline per frame: mean {p['mean']:.1f} ms, p95 {p['p95']:.1f}, max {p['max']:.1f} (a frame lasts 100 ms)")
    note = " (includes the simulator's own ray casting)" if sim is not None else ""
    print(f"processor: {cores:.2f} core{note}, {100 * cores / (os.cpu_count() or 1):.1f} % of this machine")
    if ws is not None:
        print(f"memory: {ws:.0f} MB, peak {peak:.0f} MB")
    if a.out:
        Path(a.out).write_text(json.dumps(res, indent=2) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
