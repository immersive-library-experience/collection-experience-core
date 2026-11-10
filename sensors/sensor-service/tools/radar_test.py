"""Live top-view of HLK-LD2450 targets in the terminal — the quickest "does it see through the
glass?" test. Usage:  python tools/radar_test.py --port COM4   (list ports: --list)

Sensor at the bottom centre; each column ≈ 0.2 m lateral, each row ≈ 0.25 m distance.
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from collectionkit_sensors.ld2450 import LD2450Reader  # noqa: E402

W, H = 41, 24            # columns (x: -4 … +4 m), rows (y: 0 … 6 m)
X_M, Y_M = 4.0, 6.0


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=None)
    ap.add_argument("--baud", type=int, default=256000)
    ap.add_argument("--list", action="store_true")
    a = ap.parse_args()
    if a.list or not a.port:
        from serial.tools import list_ports
        for p in list_ports.comports():
            print(f"{p.device:6s} {p.description}")
        if not a.port:
            return
    r = LD2450Reader(a.port, a.baud)
    try:
        while True:
            slots, ts, n = r.latest()
            targets = [(i, t) for i, t in enumerate(slots) if t is not None]   # positional slots
            age = time.perf_counter() - ts if ts else 999
            grid = [[" "] * W for _ in range(H)]
            for i, t in targets:
                col = int((t.x + X_M) / (2 * X_M) * (W - 1))
                row = H - 1 - int(t.y / Y_M * (H - 1))
                if 0 <= col < W and 0 <= row < H:
                    grid[row][col] = str(i)
            lines = ["+" + "-" * W + "+"] + ["|" + "".join(g) + "|" for g in grid] + ["+" + "-" * (W // 2) + "S" + "-" * (W - W // 2 - 1) + "+"]
            info = [f"frames {n}  age {age*1000:4.0f} ms  targets {len(targets)}"] + [
                f"  #{i}: x {t.x:+.2f} m  y {t.y:.2f} m  v {t.speed:+.2f} m/s  res {t.resolution} mm" for i, t in targets]
            sys.stdout.write("\x1b[2J\x1b[H" + "\n".join(lines + info) + "\n")
            sys.stdout.flush()
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        r.close()


if __name__ == "__main__":
    main()
