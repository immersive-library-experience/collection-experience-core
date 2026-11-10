"""Record two HLK-LD2450 radars at once, for the question: does a second radar reduce the sideways drift?

    python tools/radar_pair_record.py --ports COM9,COM8 --baseline 0.35

--ports is LEFT,RIGHT as seen from behind the radars, both looking the same way. Every frame of both
radars goes into one CSV on one clock; the live line shows each radar's position of you in the common
frame, their difference, and the spread of x over the last 5 s for A, B and their average.

Keys while it runs (they label the rows, so the analysis knows what you were doing):
    1-9  standing still on floor marker 1-9        w  walking sideways        s  standing, no marker
    space  no label (moving to the next spot)      q  stop

One radar only (`--ports COM9`) records the same file with radar A alone: run that once with the other
radar unplugged and once with it powered, to see whether the two disturb each other (same 24 GHz band).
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
from collectionkit_sensors.radar_pair import to_world  # noqa: E402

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
    ap.add_argument("--ports", required=True, help="LEFT,RIGHT serial ports (or a single port)")
    ap.add_argument("--baseline", type=float, default=0.35, help="distance between the radars in metres")
    ap.add_argument("--yaw", default="0,0", help="yaw of each radar in degrees (+ = turned to its left)")
    ap.add_argument("--single", action="store_true", help="put the radars in single-target mode for the run (restored afterwards)")
    ap.add_argument("--out", default=None)
    ap.add_argument("--note", default="", help="free text stored in the file header, e.g. 'B unplugged'")
    a = ap.parse_args()

    ports = [p.strip() for p in a.ports.split(",") if p.strip()]
    yaws = [float(v) for v in a.yaw.split(",")] + [0.0]
    names = ["A", "B"][: len(ports)]
    offsets = {"A": -a.baseline / 2 if len(ports) == 2 else 0.0, "B": a.baseline / 2}
    rows: queue.Queue = queue.Queue()
    readers, previous_mode = {}, {}
    for name, port in zip(names, ports):
        def on_frame(slots, ts, name=name):
            rows.put((name, ts, slots))
        readers[name] = LD2450Reader(port, on_frame=on_frame)
    time.sleep(0.6)
    for name, r in readers.items():
        print(f"radar {name} on {ports[names.index(name)]}: firmware {r.firmware_version()}, mode {r.query_target_mode()}")
        if a.single:
            previous_mode[name] = r.query_target_mode()
            r.set_single_target(True)

    out = Path(a.out) if a.out else Path(__file__).resolve().parent.parent / "recordings" / time.strftime("pair_%Y%m%d_%H%M%S.csv")
    out.parent.mkdir(parents=True, exist_ok=True)
    label, frames = "", {n: 0 for n in names}
    last = {n: None for n in names}
    recent = {n: deque(maxlen=60) for n in names}           # (t, world x) of the primary target, ~5 s
    t0, shown = time.perf_counter(), 0.0
    print(f"recording to {out}\nkeys: 1-9 marker · w walking · s standing · space none · q stop\n")
    with out.open("w", newline="", encoding="utf-8") as fh:
        fh.write(f"# ports={a.ports} baseline={a.baseline} yaw={a.yaw} single={a.single} note={a.note}\n")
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
                    wx, wy = to_world(tg.x, tg.y, offsets[name], yaws[names.index(name)])
                    is_primary = int(pick is not None and i == pick[0])
                    w.writerow([f"{t:.3f}", name, frames[name], i, f"{tg.x:.3f}", f"{tg.y:.3f}", f"{tg.speed:.2f}",
                                tg.resolution, f"{float(wx):.3f}", f"{float(wy):.3f}", is_primary, label])
                    if is_primary:
                        recent[name].append((t, float(wx), float(wy)))
                if t - shown >= 0.5:
                    shown = t
                    fh.flush()                      # a closed terminal must not cost the recording
                    parts = []
                    for n in names:
                        if recent[n] and t - recent[n][-1][0] < 0.5:
                            parts.append(f"{n} x{recent[n][-1][1]:+.2f} y{recent[n][-1][2]:.2f}")
                        else:
                            parts.append(f"{n}  --  no target")
                    spread = []
                    cut = t - 5.0
                    series = {n: np.array([p[1] for p in recent[n] if p[0] >= cut]) for n in names}
                    for n in names:
                        spread.append(f"{n} {series[n].std() * 100:4.1f}" if len(series[n]) >= 10 else f"{n}   - ")
                    if len(names) == 2 and min(len(series["A"]), len(series["B"])) >= 10:
                        k = min(len(series["A"]), len(series["B"]))
                        spread.append(f"avg {((series['A'][-k:] + series['B'][-k:]) / 2).std() * 100:4.1f}")
                        parts.append(f"A-B {recent['A'][-1][1] - recent['B'][-1][1]:+.2f}")
                    sys.stdout.write(f"\r{t:6.1f}s  {' | '.join(parts)}  | spread x, 5 s (cm): {' '.join(spread)}  [{label or '-'}]   ")
                    sys.stdout.flush()
        except KeyboardInterrupt:
            pass
    print(f"\nsaved {out}  ({', '.join(f'{n}: {frames[n]} frames' for n in names)})")
    for name, r in readers.items():
        if a.single and previous_mode.get(name) == "multi":
            r.set_single_target(False)
        r.close()


if __name__ == "__main__":
    main()
