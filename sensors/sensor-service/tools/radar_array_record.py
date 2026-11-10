"""Record two or more HLK-LD2450 radars at once, each with its place and heading on a taped floor plan.
    python tools/radar_array_record.py --radars "COM8:0,0,0;COM10:1,0,0;COM11:2,0,0" --note "3 op een rij, 1 m"
    python tools/radar_array_record.py --radars "COM8:0,0,0;COM10:2,0,0;COM11:3,1.5,90" --note "kruis"
--radars lists port:x,y,yaw per radar (metres, degrees): x to the right and y forward as seen from
behind the first radar, yaw 0 = looking along +y, +90 = turned to its left (looking along -x). The
radars are named A, B, C ... in that order. Every frame of every radar goes into one CSV on one
clock, with the target in the radar's own frame and in the floor plan; the live line shows where
each radar sees you, the plain average and the spread of x over the last 5 s.
Keys (they label the rows, so the analysis knows what you were doing):
    1-9  standing still on floor marker 1-9        w  walking        s  standing, no marker
    space  no label (moving to the next spot)      q  stop
Analyse with tools/radar_array_analyse.py. Protocol: docs/proef-radars-opstelling-2026-09.md.
"""
from __future__ import annotations

import argparse
import csv
import queue
import sys
import time
from collections import deque
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from collectionkit_sensors.ld2450 import LD2450Reader  # noqa: E402
from collectionkit_sensors.radar_array import parse_poses, to_world  # noqa: E402

try:
    import msvcrt
except ImportError:                      # not on Windows: no labels, Ctrl+C stops
    msvcrt = None


def primary(slots, last):
    """The target to follow: the one nearest to where this radar saw you last, else the nearest of all."""
    found = [(i, t) for i, t in enumerate(slots) if t is not None]
    if not found:
        return None
    if last is None:
        return min(found, key=lambda it: it[1].distance)
    return min(found, key=lambda it: (it[1].x - last[0]) ** 2 + (it[1].y - last[1]) ** 2)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--radars", required=True, help='"PORT:x,y,yaw;PORT:x,y,yaw;..." (metres, degrees)')
    ap.add_argument("--single", action="store_true", help="single-target mode for the run (restored afterwards)")
    ap.add_argument("--out", default=None)
    ap.add_argument("--note", default="", help="free text stored in the file header, e.g. '3 parallel 1 m'")
    a = ap.parse_args()

    poses = parse_poses(a.radars)
    names = [q.name for q in poses]
    rows: queue.Queue = queue.Queue()
    readers, previous_mode = {}, {}
    for q in poses:
        def on_frame(slots, ts, name=q.name):
            rows.put((name, ts, slots))
        readers[q.name] = LD2450Reader(q.port, on_frame=on_frame)
    time.sleep(0.6)
    for q in poses:
        r = readers[q.name]
        print(f"radar {q.name} on {q.port} at ({q.x:.2f}, {q.y:.2f}) yaw {q.yaw_deg:+.0f}: firmware {r.firmware_version()}, mode {r.query_target_mode()}")
        if a.single:
            previous_mode[q.name] = r.query_target_mode()
            r.set_single_target(True)

    out = Path(a.out) if a.out else Path(__file__).resolve().parent.parent / "recordings" / time.strftime("array_%Y%m%d_%H%M%S.csv")
    out.parent.mkdir(parents=True, exist_ok=True)
    label, frames = "", {n: 0 for n in names}
    last = {n: None for n in names}
    recent = {n: deque(maxlen=60) for n in names}           # (t, world x, world y) of the primary target, ~5 s
    t0, shown = time.perf_counter(), 0.0
    print(f"recording to {out}\nkeys: 1-9 marker · w walking · s standing · space none · q stop\n")
    with out.open("w", newline="", encoding="utf-8") as fh:
        fh.write(f"# radars={a.radars.replace(' ', '')} single={a.single} note={a.note}\n")
        w = csv.writer(fh)
        w.writerow(["t", "radar", "frame", "slot", "x", "y", "speed", "res", "wx", "wy", "primary", "label"])
        try:
            while True:
                if msvcrt is not None and msvcrt.kbhit():
                    key = msvcrt.getwch()
                    if key in "qQ":
                        break
                    label = {"w": "walk", "s": "stand", " ": ""}.get(key.lower(), f"p{key}" if key.isdigit() and key != "0" else label)
                try:
                    name, ts, slots = rows.get(timeout=0.05)
                except queue.Empty:
                    continue
                pose = poses[names.index(name)]
                frames[name] += 1
                t = ts - t0
                pick = primary(slots, last[name])
                if pick is None:
                    w.writerow([f"{t:.3f}", name, frames[name], -1, "", "", "", "", "", "", 0, label])
                    last[name] = None if frames[name] % 30 == 0 else last[name]
                else:
                    last[name] = (pick[1].x, pick[1].y)
                for i, tg in enumerate(slots):
                    if tg is None:
                        continue
                    wx, wy = to_world(tg.x, tg.y, pose)
                    is_primary = int(pick is not None and i == pick[0])
                    w.writerow([f"{t:.3f}", name, frames[name], i, f"{tg.x:.3f}", f"{tg.y:.3f}", f"{tg.speed:.2f}",
                                tg.resolution, f"{float(wx):.3f}", f"{float(wy):.3f}", is_primary, label])
                    if is_primary:
                        recent[name].append((t, float(wx), float(wy)))
                if t - shown >= 0.5:
                    shown = t
                    fh.flush()                      # a closed terminal must not cost the recording
                    parts, xs, spread = [], [], []
                    cut = t - 5.0
                    for n in names:
                        if recent[n] and t - recent[n][-1][0] < 0.5:
                            parts.append(f"{n} {recent[n][-1][1]:+.2f},{recent[n][-1][2]:.2f}")
                            xs.append(recent[n][-1][1])
                        else:
                            parts.append(f"{n}   --   ")
                        series = np.array([p[1] for p in recent[n] if p[0] >= cut])
                        spread.append(f"{n} {series.std() * 100:4.1f}" if len(series) >= 10 else f"{n}   - ")
                    mean = f"gem {np.mean(xs):+.2f}" if xs else "gem  -- "
                    sys.stdout.write(f"\r{t:6.1f}s  {' | '.join(parts)} | {mean} | spreiding x 5 s (cm): {' '.join(spread)}  [{label or '-'}]   ")
                    sys.stdout.flush()
        except KeyboardInterrupt:
            pass
    print(f"\nsaved {out}  ({', '.join(f'{n}: {frames[n]} frames' for n in names)})")
    for q in poses:
        r = readers[q.name]
        if a.single and previous_mode.get(q.name) == "multi":
            r.set_single_target(False)
        r.close()


if __name__ == "__main__":
    main()
