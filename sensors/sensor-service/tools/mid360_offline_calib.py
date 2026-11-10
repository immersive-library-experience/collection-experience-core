"""Montage and camera calibration afterwards, from a recorded session. On 18-10 Titus recorded the
scripts 'montage' and 'ijken-camera' in one session and nothing was saved, so the whole recording ran
on the old mount; everything needed is in the recording all the same.

1. Montage: a replay with the take events of labels.jsonl, a wide region and every point. The service
   collects the touches (raak-midden, raak-hoek) itself, in sensor coordinates, so the old mount does not
   matter. The floor comes from the frames of the take 'leeg' (the empty room); the IMU is not in a
   recording, so every preset's up direction is tried and the fullest floor with nothing under it wins.
   The origin is the middle touch (the median over the runs), laid onto the screen; the screen's
   direction and size come from the screen itself: the upright plane in the empty room's points around
   that touch. The corner touch is only a check (18-10: one run put it 0.47 m right of the middle, the
   other 3 cm). -> mount rows/t and the screen.
2. Camera: a second replay on the new mount, with the camera calibration on during the 'ijken-camera'
   takes -> the projection (fit_pose) and the latency (zwaai-langzaam).

--save CONFIG writes mount, screen, projection and camera.latencyS into that config, as the live view's
'opslaan' buttons do. Without it only the numbers are printed.

    python tools/mid360_offline_calib.py recordings/mid360_sessie_<time>
    python tools/mid360_offline_calib.py recordings/mid360_sessie_<time> --save ..\\..\\profiles\\beeldengeluid\\mid360.bureau.json
"""
from __future__ import annotations

import argparse
import json
import logging
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from collectionkit_sensors.calibration import (UP_HINTS, camera_matrix, fit_floor, fit_pose, fit_pose_search,  # noqa: E402
                                               fov_coverage, mount_from_floor, mount_hash)
from collectionkit_sensors.mid360_service import replay_factory, save_config_blocks  # noqa: E402
from collectionkit_sensors.pointcloud import Mount, Screen  # noqa: E402
from collectionkit_sensors.session import replay_session  # noqa: E402

WIDE = {"roi": {"x": [-5.0, 5.0], "y": [-5.0, 5.0], "z": [0.05, 2.8]}, "thin": {"keep": 1.0}}
MONTAGE = ("raak-midden", "raak-hoek")
CAMERA = ("ijk-hand", "ijk-hoofd", "zwaai-langzaam")


def label_rows(folder: Path) -> list[dict]:
    path = folder / "labels.jsonl"
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()] if path.exists() else []


def windows(rows: list[dict], label: str) -> list[tuple[float, float]]:
    """(start, end) of every take with this label; a take still running at the end has end = inf."""
    out, start = [], None
    for r in rows:
        if r["label"] != label:
            continue
        if r["action"] == "start":
            start = float(r["t"])
        elif start is not None:
            out.append((start, float(r["t"])))
            start = None
    if start is not None:
        out.append((start, float("inf")))
    return out


def replay(folder: Path, override: dict, events: list[dict], on_event=None, on_step=None):
    """replay_session with the given label rows handed to take_event at their time, before the step."""
    box: dict = {}
    pending = sorted(events, key=lambda e: e["t"])

    def factory(cfg, source, osc_sink, trace_sink, manifest):
        svc = replay_factory(cfg, source, osc_sink, trace_sink, manifest)
        box["svc"] = svc
        inner = svc.step

        def step(now, cam_obs=None):
            while pending and pending[0]["t"] <= now:
                e = pending.pop(0)
                if on_event is not None:
                    on_event(svc, e, "before")
                svc.take_event(float(e["t"]), e["action"], e)
                if on_event is not None:
                    on_event(svc, e, "after")
            out = inner(now, cam_obs)
            if on_step is not None:
                on_step(svc, now)
            return out
        svc.step = step
        return svc
    replay_session(folder, factory, config_override=override)
    return box["svc"]


def montage(folder: Path, rows: list[dict], zone: tuple[float, float, float], middle_old=None, size=None,
            origin_from_plane: bool = False, max_tilt: float = 15.0) -> dict:
    empty = windows(rows, "leeg")
    floor_frames: list[np.ndarray] = []
    touches: list[dict] = []

    def on_step(svc, now):
        if any(a + 2.0 <= now <= b for a, b in empty) and svc.raw_frames and len(floor_frames) < 60:
            frame = svc.raw_frames[-1]
            if not floor_frames or frame is not floor_frames[-1]:
                floor_frames.append(frame)

    def on_event(svc, e, when):
        if when == "after" and e["action"] == "end" and e["label"] in MONTAGE and e["label"] in svc.touches:
            touches.append({e["label"]: svc.touches[e["label"]].copy()})

    cache = folder / "offline-calib-cache.npz"
    if cache.exists():                               # the replay's yield, kept: a re-analysis takes seconds
        with np.load(cache) as z:
            pts = z["pts"]
            touches = [{str(lab): z["touch"][i]} for i, lab in enumerate(z["touchLabel"])]
            old_rows, old_t = z["oldRows"], z["oldT"]
            n_frames = int(z["frames"]) if "frames" in z.files else -1
    else:
        svc = replay(folder, WIDE, [r for r in rows if r["label"] in MONTAGE], on_event, on_step)
        if len(floor_frames) < 3:
            raise SystemExit(f"too few frames of an empty room ({len(floor_frames)}): the recording needs the take 'leeg'")
        pts = np.concatenate(floor_frames).astype(np.float64)
        old_rows, old_t = svc.cfg.mount.rows, svc.cfg.mount.t
        n_frames = len(floor_frames)
        np.savez_compressed(cache, pts=pts.astype(np.float32), touch=np.array([list(t.values())[0] for t in touches]),
                            touchLabel=np.array([list(t)[0] for t in touches]), oldRows=old_rows, oldT=old_t, frames=n_frames)
    pts = pts.astype(np.float64)
    hints = dict(UP_HINTS)
    hints["recorded mount"] = tuple(old_rows[2])
    fits = []
    for name, up in hints.items():
        f = fit_floor(pts, up_hint_sensor=up)
        if f is not None:
            fits.append((f.below <= 0.02 * f.inliers, f.inliers, name, f))
    if not fits:
        raise SystemExit("no floor found from any up direction")
    clean, _, hint, fit = max(fits, key=lambda x: (x[0], x[1]))
    middles = [t["raak-midden"] for t in touches if "raak-midden" in t]
    if middle_old is not None:                      # a middle given in the recorded mount's frame (e.g. from the trace)
        middles = [np.asarray(old_rows).T @ (np.asarray(middle_old, dtype=float) - np.asarray(old_t))]
    if not middles:
        raise SystemExit("no middle touch in the recording")
    centre = np.median(np.array(middles), axis=0)
    plane = screen_plane(pts, centre, fit.normal_sensor, max_tilt=max_tilt)
    if plane is None:
        raise SystemExit("no upright screen plane around the middle touch in the empty room")
    normal, offset, inliers = plane
    if normal @ (-centre) < 0:                       # towards the lidar's side, where the person stands
        normal, offset = -normal, -offset
    origin = centre - (centre @ normal + offset) * normal
    if origin_from_plane:                            # the middle of the screen's own points: when the touches are
        prop0 = mount_from_floor(fit, forward_sensor=normal, origin_sensor=origin)   # biased (the fist out of view)
        w0 = prop0.mount.to_world(inliers)
        mid_w = np.array([np.median(w0[:, 0]), 0.0, np.median(w0[:, 2])])
        origin = prop0.mount.to_sensor(mid_w)
        origin = origin - (origin @ normal + offset) * normal
    prop = mount_from_floor(fit, forward_sensor=normal, origin_sensor=origin)
    w = prop.mount.to_world(inliers)
    x0, x1 = np.percentile(w[:, 0], [1, 99])
    z0, z1 = np.percentile(w[:, 2], [1, 99])
    plane_box = (float(x0), float(x1), float(z0), float(z1))
    if size is not None:                             # the screen's known size around the middle touch (the plane
        hw, hh = size[0] / 2, size[1] / 2            # around a small screen can be the wall behind it)
        screen = Screen(-hw, hw, prop.touch_z - hh, prop.touch_z + hh)
    else:
        screen = Screen(*plane_box)
    corners = [prop.mount.to_world(t["raak-hoek"]) for t in touches if "raak-hoek" in t]
    fov = fov_coverage(prop.mount, zone)
    return {"fit": fit, "hint": hint, "clean": clean, "floorFrames": n_frames, "mount": prop.mount,
            "screen": screen, "fov": fov, "touchZ": prop.touch_z, "runs": len(middles),
            "middles": [np.round(prop.mount.to_world(m), 3).tolist() for m in middles],
            "corners": [np.round(c, 3).tolist() for c in corners], "planePoints": len(inliers), "planeBox": plane_box,
            "touchToPlane": round(float(centre @ normal + offset), 3)}


def screen_plane(pts: np.ndarray, centre: np.ndarray, up: np.ndarray, radius: float = 0.8, tol: float = 0.02,
                 max_tilt: float = 15.0, iters: int = 2000, seed: int = 1):
    """The upright plane with the most points within `tol`, among the points within `radius` of the middle
    touch and passing within 0.2 m of it: the screen. (normal, offset, its points) with normal . p + offset = 0."""
    near = pts[np.linalg.norm(pts - centre, axis=1) <= radius]
    if len(near) < 50:
        return None
    rng = np.random.default_rng(seed)
    up = up / np.linalg.norm(up)
    best = None
    for _ in range(iters):
        a, b, c = near[rng.choice(len(near), 3, replace=False)]
        n = np.cross(b - a, c - a)
        nn = float(np.linalg.norm(n))
        if nn < 1e-9:
            continue
        n /= nn
        if abs(float(n @ up)) > np.sin(np.radians(max_tilt)):
            continue
        off = -float(n @ a)
        if abs(float(centre @ n) + off) > 0.2:
            continue
        cnt = int((np.abs(near @ n + off) <= tol).sum())
        if best is None or cnt > best[0]:
            best = (cnt, n, off)
    if best is None:
        return None
    _, n, off = best
    for _ in range(3):                              # least squares on its points
        q = near[np.abs(near @ n + off) <= tol]
        c = q.mean(axis=0)
        n = np.linalg.svd(q - c, full_matrices=False)[2][2]
        off = -float(n @ c)
    return n, off, near[np.abs(near @ n + off) <= tol]


def camera(folder: Path, rows: list[dict], m: dict, hfovs=None) -> dict:
    override = {"mount": m["mount"].to_dict(), "screen": dict(m["screen"].__dict__), "projection": None, "thin": {"keep": 1.0}}

    notes: list[str] = []

    def on_event(svc, e, when):
        if when == "before" and e["action"] == "start" and e.get("script") == "ijken-camera":
            svc.camcal.on = True
        if when == "after" and e["action"] == "end" and svc.camcal.last_note:
            notes.append(f"{e['label']}: {svc.camcal.last_note}")

    svc = replay(folder, override, [r for r in rows if r["label"] in CAMERA], on_event)
    svc.camcal.on = False
    out = {"samples": len(svc.camcal.samples), "notes": notes}
    cc = svc.camcal
    (folder / "camcal-correspondences.json").write_text(json.dumps(
        {"mount": m["mount"].to_dict(), "mountHash": mount_hash(m["mount"]), "size": list(cc.size) if cc.size else None,
         "rotation": svc.cfg.camera.rotation, "hfovDegConfig": svc.cfg.camera.hfov_deg,
         "correspondences": [{"t": round(c.t, 4), "kind": c.kind, "world": [round(float(v), 4) for v in c.world],
                              "pixel": [round(float(v), 1) for v in c.pixel], "speed": round(float(c.speed), 4)} for c in cc.samples]},
        indent=1), encoding="utf-8")
    if cc.samples and cc.size:
        z = svc.cfg.zone
        kw = dict(mount_hash=mount_hash(m["mount"]), near=m["mount"].t, target=(0.0, (z[1] + z[2]) / 2, 1.1),
                  lidar_position=m["mount"].t)
        for h in hfovs or ():
            try:
                p = fit_pose(cc.samples, camera_matrix(cc.size[0], cc.size[1], h, svc.cfg.camera.rotation), size=cc.size, **kw)
                out.setdefault("byHfov", []).append((h, p.inliers, round(p.rms_px, 1), p.checks.get("camera"), p.checks.get("toLidarM")))
            except ValueError as e:
                out.setdefault("byHfov", []).append((h, 0, None, str(e)[:60], None))
        try:
            best = fit_pose_search(cc.samples, cc.size, rotation=svc.cfg.camera.rotation, **kw)
            out["search"] = best
        except ValueError as e:
            out["searchError"] = str(e)
    try:
        out["fit"] = svc.camcal_fit(0.0)
    except (RuntimeError, ValueError) as e:
        out["error"] = str(e)
        return out
    try:
        out["lag"] = svc.camcal_lag(0.0)
    except (RuntimeError, ValueError) as e:
        out["lagError"] = str(e)
    out["projection"] = svc.camcal.result
    out["latency"] = svc.camcal.latency
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("session")
    ap.add_argument("--save", help="a mid360 config to write mount, screen, projection and latency into")
    ap.add_argument("--montage-only", action="store_true")
    ap.add_argument("--middle-old", help="x,y,z of the middle touch in the recorded mount's frame, instead of the touches")
    ap.add_argument("--screen-size", help="w,h of the image in m (e.g. 0.345,0.194): the screen around the middle touch")
    ap.add_argument("--max-tilt", type=float, default=15.0, help="how far the screen may lean from upright, degrees")
    ap.add_argument("--hfov", type=float, nargs="*", help="also fit the camera at these horizontal fields of view (degrees)")
    ap.add_argument("--origin", choices=("touch", "plane"), default="touch",
                    help="the screen middle from the middle touch (default) or from the middle of the screen plane's points")
    ap.add_argument("--mount", help="a JSON with 'mount' (rows, t) and 'screen' to use instead of the montage (e.g. a live /mount/fit)")
    a = ap.parse_args()
    logging.basicConfig(level=logging.WARNING, format="%(levelname)s %(message)s")
    folder = Path(a.session)
    rows = label_rows(folder)
    manifest = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
    z = manifest["config"].get("zone", {})
    if a.mount:
        given = json.loads(Path(a.mount).read_text(encoding="utf-8"))
        mt = Mount.from_dict(given["mount"])
        s = Screen.from_dict(given["screen"])
        print(f"mount {mount_hash(mt)} and screen {s.x1 - s.x0:.3f} x {s.z1 - s.z0:.3f} m from {a.mount}")
        cam = camera(folder, rows, {"mount": mt, "screen": s}, a.hfov)
        report_camera(cam)
        if a.save:
            save(Path(a.save), mt, s, cam)
        return 0
    mid = [float(v) for v in a.middle_old.split(",")] if a.middle_old else None
    size = [float(v) for v in a.screen_size.split(",")] if a.screen_size else None
    m = montage(folder, rows, (float(z.get("halfWidth", 1.2)), float(z.get("yMin", 0.3)), float(z.get("yMax", 2.5))), mid, size,
                a.origin == "plane", a.max_tilt)
    f, mt, s = m["fit"], m["mount"], m["screen"]
    print(f"floor: {m['floorFrames']} frames of the empty room, up from '{m['hint']}': lidar {f.height:.3f} m above the floor, "
          f"{f.tilt_deg:.1f} deg from that up, {f.inliers} points, {f.below} under it{'' if m['clean'] else ' (NOT clean)'}")
    print(f"middle touch: {m['runs']} run(s), in the new frame {m['middles']}; {m['touchToPlane']:+.3f} m in front of the screen plane"
          f" ({m['planePoints']} points on it); the middle at {m['touchZ']:.3f} m")
    print(f"corner touches (check, new frame): {m['corners']}")
    print(f"mount {mount_hash(mt)}: rows {np.round(mt.rows, 4).tolist()}, t {np.round(mt.t, 4).tolist()}")
    pb = m["planeBox"]
    print(f"screen: {s.x1 - s.x0:.3f} x {s.z1 - s.z0:.3f} m, z {s.z0:.3f}-{s.z1:.3f}"
          f" (the plane's points span {pb[1] - pb[0]:.3f} x {pb[3] - pb[2]:.3f} m, z {pb[2]:.3f}-{pb[3]:.3f})")
    print(f"zone covered: {m['fov']['ok']} (middle {m['fov']['centreFromAxisDeg']} deg from the axis) {'; '.join(m['fov']['reasons'])}")
    cam = None
    if not a.montage_only:
        cam = camera(folder, rows, m, a.hfov)
        report_camera(cam)
    if a.save:
        save(Path(a.save), mt, s, cam)
    return 0


def report_camera(cam: dict) -> None:
    if cam.get("notes"):
        print("per take:", "; ".join(cam["notes"]))
    for h, inl, rms, cam_xyz, to_lidar in cam.get("byHfov", []):
        print(f"  hfov {h:5.1f}: {inl} inliers, rms {rms} px, camera {cam_xyz}, {to_lidar} m from the lidar")
    if cam.get("search") is not None:
        s = cam["search"]
        print(f"field-of-view search: best {s.checks['hfovSearch']['best']} deg, {s.inliers}/{s.samples} inliers, rms {s.rms_px:.1f} px "
              f"{s.rms_by_kind}, camera {s.checks.get('camera')}, {s.checks.get('toLidarM')} m from the lidar")
    elif cam.get("searchError"):
        print("field-of-view search:", cam["searchError"])
    if "error" in cam:
        print(f"camera: {cam['samples']} correspondences; no fit: {cam['error']}")
        return
    p = cam["projection"]
    print(f"camera: {p.samples} correspondences, {p.inliers} inliers, rms {p.rms_px:.1f} px {cam['fit'].get('rmsByKind')}; "
          f"checks {cam['fit'].get('checks')}")
    print(f"camera latency: {cam['latency'] if cam['latency'] is not None else cam.get('lagError')}")


def save(path: Path, mt, s, cam) -> None:
    blocks = {"mount": mt.to_dict(), "screen": dict(s.__dict__), "projection": None}
    if cam is not None and cam.get("projection") is not None:
        blocks["projection"] = cam["projection"].to_dict()
        if cam.get("latency") is not None:
            blocks["camera"] = {"latencyS": cam["latency"]}
    save_config_blocks(path, blocks)
    print(f"saved into {path}: {', '.join(blocks)}")


if __name__ == "__main__":
    sys.exit(main())
