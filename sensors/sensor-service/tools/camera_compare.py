"""Side-by-side live comparison of two cameras (e.g. Logitech C920 vs SVPRO IMX678).

    python tools/camera_compare.py --a 1 --b 2 [--width 1920 --height 1080 --fps 30]

Shows both streams scaled into one window with measured fps, mean brightness and a centre crop
toggle for sharpness judgement. Keys: q quit · s save snapshots (full res) · z toggle 1:1 centre
crop · e cycle exposure -2/-1/auto (UVC) on both.
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from collectionkit_sensors.capture import Capture  # noqa: E402


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--a", type=int, default=1)
    ap.add_argument("--b", type=int, default=2)
    ap.add_argument("--width", type=int, default=1920)
    ap.add_argument("--height", type=int, default=1080)
    ap.add_argument("--fps", type=int, default=30)
    a = ap.parse_args()

    cams = {}
    for key, idx in (("A", a.a), ("B", a.b)):
        cams[key] = {"cap": Capture(idx, a.width, a.height, a.fps), "idx": idx,
                     "seq": -1, "n": 0, "fps": 0.0, "t": time.perf_counter(), "frame": None}

    crop = False
    exposure_step = 0          # 0 = auto, 1 = -1, 2 = -2 (probeersel; niet elke driver luistert)
    out_dir = Path(__file__).resolve().parent.parent / "recordings"
    out_dir.mkdir(exist_ok=True)
    try:
        while True:
            now = time.perf_counter()
            tiles = []
            for key, c in cams.items():
                frame, ts, seq = c["cap"].latest()
                if frame is not None and seq != c["seq"]:
                    c["seq"] = seq
                    c["n"] += 1
                    c["frame"] = frame
                if now - c["t"] >= 1.0:
                    c["fps"] = c["n"] / (now - c["t"])
                    c["n"], c["t"] = 0, now
                f = c["frame"]
                if f is None:
                    tile = np.zeros((540, 960, 3), np.uint8)
                else:
                    if crop:
                        h, w = f.shape[:2]
                        tile = f[h // 2 - 270:h // 2 + 270, w // 2 - 480:w // 2 + 480].copy()
                    else:
                        tile = cv2.resize(f, (960, 540))
                    lum = f.mean()
                    cv2.putText(tile, f"{key}: cam {c['idx']}  {f.shape[1]}x{f.shape[0]}  {c['fps']:4.1f} fps  mean {lum:5.1f}"
                                      f"{'  [1:1 crop]' if crop else ''}",
                                (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (52, 217, 255), 2, cv2.LINE_AA)
                tiles.append(tile)
            grid = np.vstack(tiles)
            cv2.putText(grid, "q quit  s snapshots  z 1:1 centre crop  (A boven, B onder)",
                        (10, grid.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (239, 163, 255), 1, cv2.LINE_AA)
            cv2.imshow("camera compare", grid)
            k = cv2.waitKey(15) & 0xFF
            if k == ord("q"):
                break
            elif k == ord("z"):
                crop = not crop
            elif k == ord("s"):
                stamp = time.strftime("%H%M%S")
                for key, c in cams.items():
                    if c["frame"] is not None:
                        p = out_dir / f"compare_{stamp}_{key}_cam{c['idx']}.jpg"
                        cv2.imwrite(str(p), c["frame"])
                        print("saved", p)
    except KeyboardInterrupt:
        pass
    finally:
        for c in cams.values():
            c["cap"].close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
