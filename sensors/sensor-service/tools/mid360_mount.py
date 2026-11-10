"""The floor fit and the zone coverage of a Mid-360 mount, offline: on a .cklivox recording or a session
folder (docs/beeldengeluid-camera-lidar-gebaren.md §2.1, §3.6).

    python tools/mid360_mount.py recordings/mid360_sessie_x                 # mount and zone from its manifest
    python tools/mid360_mount.py recordings/mid360_x.cklivox --preset domeDown --config mid360.bureau.json
    python tools/mid360_mount.py <...> --up 0,0,-1 --frames 20

Prints the floor (sensor height, tilt against the expected up direction, inliers), the mount that
follows from it (only height and tilt: the position and yaw need the two touches of the 'montage'
script in the live view), and whether the lidar sees the zone: every corner on head and hand height in
-7..52 degrees, the zone's middle outside the blind cone around the rotation axis.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from collectionkit_sensors import livox  # noqa: E402
from collectionkit_sensors.calibration import UP_HINTS, fit_floor, fov_coverage, mount_from_floor, mount_hash  # noqa: E402
from collectionkit_sensors.mid360_service import Mid360Config, parse_config  # noqa: E402


def frames_of(path: Path, frame_seconds: float, last: int) -> list[np.ndarray]:
    asm = livox.FrameAssembler(frame_seconds)
    out: list[np.ndarray] = []
    for t, data in livox.read_recording(path):
        pkt = livox.parse_point_packet(data)
        if pkt is None:
            continue
        f = asm.add(pkt, t)
        if f is not None:
            out.append(f.xyz)
            out = out[-last:]
    return out


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("source", help="a .cklivox file or a session folder")
    ap.add_argument("--config", help="Mid-360 config (zone, frame length); a session uses its manifest")
    ap.add_argument("--preset", choices=sorted(UP_HINTS), help="expected up direction from a mount preset")
    ap.add_argument("--up", help="expected up direction in sensor coordinates, x,y,z")
    ap.add_argument("--frames", type=int, default=10, help="the last N frames (default 10 = 1 s)")
    ap.add_argument("--max-tilt", type=float, default=35.0)
    ap.add_argument("--height", default="1.5,4.0", help="the sensor's height above the floor lies in min,max m (default 1.5,4.0)")
    a = ap.parse_args(argv)
    src = Path(a.source)
    cfg = Mid360Config()
    if src.is_dir():
        manifest = json.loads((src / "manifest.json").read_text(encoding="utf-8"))
        cfg = parse_config(manifest.get("config", {}))
        src = src / "lidar.cklivox"
    if a.config:
        cfg = parse_config(json.loads(Path(a.config).read_text(encoding="utf-8")))
    if a.up:
        up = np.array([float(v) for v in a.up.split(",")])
    elif a.preset:
        up = np.array(UP_HINTS[a.preset])
    else:
        up = np.asarray(cfg.mount.rows[2], dtype=float)
    frames = frames_of(src, cfg.frame_seconds, a.frames)
    if not frames:
        print(f"{src}: no frames")
        return 1
    pts = np.concatenate(frames).astype(np.float64)
    lo, hi = (float(v) for v in a.height.split(","))
    fit = fit_floor(pts, up_hint_sensor=up, max_tilt_deg=a.max_tilt, height_range=(lo, hi))
    if fit is None:
        print(f"no floor within {a.max_tilt:.0f} degrees of up {np.round(up, 3).tolist()} in {len(pts)} points "
              f"(another --preset or --up? is the floor in view?)")
        return 1
    prop = mount_from_floor(fit, forward_sensor=cfg.mount.rows[1])
    cov = fov_coverage(prop.mount, cfg.zone)
    print(f"floor: sensor {fit.height:.3f} m above it, tilt {fit.tilt_deg:.1f} deg, {fit.inliers}/{fit.total} points, rms {fit.rms * 1000:.0f} mm")
    print(f"mount (height and tilt; position and yaw need the touches): {json.dumps(prop.mount.to_dict())} [{mount_hash(prop.mount)}]")
    print(f"zone ±{cfg.zone[0]:.2f} m, {cfg.zone[1]:.2f}-{cfg.zone[2]:.2f} m: {'covered' if cov['ok'] else 'NOT covered'}; "
          f"middle {cov['centreFromAxisDeg']:.0f} deg from the axis")
    for r in cov["reasons"]:
        print("  -", r)
    return 0 if cov["ok"] else 2


if __name__ == "__main__":
    sys.exit(main())
