"""LD2450 analysis view: raw targets straight from the UART (no Bluetooth, no app), drawn as blobs
in a top view with trails and jitter statistics, so the sensor can be judged on its own data.

    python tools/radar_view.py --port COM4 [--record out.csv] [--mirror]
    python tools/radar_view.py --replay out.csv            # play a recording back (no radar needed)

Keys: q quit · s toggle polar smoothing overlay · c clear trails · r start/stop CSV recording
      1 single-target mode · 2 multi-target mode (asks the radar) · m mirror · +/- zoom

What to look at: the *raw* blob (filled) jitters mainly along the bearing (arc around the sensor),
much less in range — that is the LD2450's antenna geometry (1 TX / 3 RX). The stats panel shows the
standard deviation over the last 2 s of range and bearing separately, so glass/position effects can
be compared objectively (record → move → compare).
"""
from __future__ import annotations

import argparse
import collections
import csv
import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from collectionkit_sensors.ld2450 import LD2450Reader, Target  # noqa: E402
from collectionkit_sensors.radar_filter import PolarSmoother  # noqa: E402

GREEN = (80, 220, 80)

W, H = 1000, 760
COLORS = [(122, 46, 255), (255, 217, 52), (255, 163, 239)]   # magenta, cyan, lila (BGR)
WHITE, GREY, DARK = (245, 243, 240), (110, 100, 105), (18, 8, 12)


class Replay:
    """Feeds a CSV recording as if it were the radar (10 Hz)."""

    def __init__(self, path: str, on_frame) -> None:
        self.rows = list(csv.DictReader(open(path, newline="")))
        self.on_frame = on_frame
        self.i = 0
        self.t_last = 0.0
        self._ts = 0.0
        self._n = 0
        self._slots: list = [None, None, None]

    def tick(self, now: float) -> None:
        if now - self.t_last < 0.1 or self.i >= len(self.rows):
            return
        self.t_last = now
        frame_id = self.rows[self.i]["frame"]
        slots: list = [None, None, None]
        while self.i < len(self.rows) and self.rows[self.i]["frame"] == frame_id:
            r = self.rows[self.i]
            if r["slot"] != "":
                slots[int(r["slot"])] = Target(float(r["x"]), float(r["y"]), float(r["speed"]), int(r["res"]))
            self.i += 1
        self._slots, self._ts, self._n = slots, now, self._n + 1
        self.on_frame(slots, now)

    def latest(self):
        return list(self._slots), self._ts, self._n

    def close(self) -> None:
        pass


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=None)
    ap.add_argument("--baud", type=int, default=256000)
    ap.add_argument("--replay", default=None, help="CSV recorded earlier with --record / key r")
    ap.add_argument("--record", default=None, help="CSV file to record every frame into")
    ap.add_argument("--mirror", action="store_true", help="visitor view (sensor-right shown on the left)")
    ap.add_argument("--range", type=float, default=6.0, help="metres shown forward")
    ap.add_argument("--camera", default=None, help="camera index: fuse camera bearing (green) with radar range")
    ap.add_argument("--camera-hfov", type=float, default=70.0)
    ap.add_argument("--fusion-offset", type=float, default=0.0)
    a = ap.parse_args()
    if not a.port and not a.replay:
        ap.error("--port COMx or --replay file.csv")

    trails: dict[int, collections.deque] = {i: collections.deque(maxlen=60) for i in range(3)}   # ~6 s
    hist: dict[int, collections.deque] = {i: collections.deque(maxlen=20) for i in range(3)}     # 2 s stats
    smoother = PolarSmoother()
    smoothed: list = [None, None, None]
    state = {"mirror": a.mirror, "smooth": True, "range": a.range, "frames": 0, "rate": 0.0,
             "rec": None, "rec_path": a.record, "mode": "?", "t_rate": time.perf_counter(), "n_rate": 0,
             "flip": False, "msg": "", "msg_until": 0.0}

    def osd(text):
        state["msg"], state["msg_until"] = text, time.perf_counter() + 3.0
        print(text)
    offs_buf: collections.deque = collections.deque(maxlen=40)   # radar-vs-camera bearing diffs (deg)

    def on_frame(slots, ts):
        state["frames"] += 1
        for i, t in enumerate(slots):
            if t is not None:
                trails[i].append((t.x, t.y))
                hist[i].append((math.hypot(t.x, t.y), math.degrees(math.atan2(t.x, t.y)), t.speed, t.resolution))
        smoothed[:] = smoother.apply(slots, ts)
        if state["rec"] is not None:
            any_row = False
            for i, t in enumerate(slots):
                if t is not None:
                    state["rec"].writerow([state["frames"], f"{ts:.3f}", i, f"{t.x:.3f}", f"{t.y:.3f}", f"{t.speed:.2f}", t.resolution])
                    any_row = True
            if not any_row:
                state["rec"].writerow([state["frames"], f"{ts:.3f}", "", "", "", "", ""])
            state["rec_file"].flush()                      # survive a hard kill

    def start_rec(path: str | None):
        if state["rec"] is not None:
            state["rec_file"].close()
            state["rec"] = None
            print("recording stopped")
            return
        path = path or time.strftime("radar_%Y%m%d_%H%M%S.csv")
        f = open(path, "w", newline="")
        w = csv.writer(f)
        w.writerow(["frame", "t", "slot", "x", "y", "speed", "res"])
        state["rec"], state["rec_file"], state["rec_path"] = w, f, path
        print("recording to", path)

    cam = pose = fusion = None
    persons = []
    fused_hist: collections.deque = collections.deque(maxlen=20)
    if a.camera is not None and not a.replay:
        from collectionkit_sensors.capture import Capture
        from collectionkit_sensors.fusion import PersonFusion
        from collectionkit_sensors.pose import PoseTracker
        pose = PoseTracker(num_poses=2, hfov_deg=a.camera_hfov)
        cam = Capture(int(a.camera), 1280, 720, 30)
        fusion = PersonFusion(bearing_offset_deg=a.fusion_offset)

    src = Replay(a.replay, on_frame) if a.replay else LD2450Reader(a.port, a.baud, on_frame=on_frame)
    if a.record and not a.replay:
        start_rec(a.record)
    if not a.replay:
        try:
            state["mode"] = src.query_target_mode() or "?"
        except Exception:  # noqa: BLE001
            pass

    cv2.namedWindow("LD2450 raw view", cv2.WINDOW_AUTOSIZE)
    try:
        while True:
            now = time.perf_counter()
            if a.replay:
                src.tick(now)
            slots, ts, n = src.latest()
            if state["flip"]:
                slots = [None if t is None else Target(-t.x, t.y, t.speed, t.resolution) for t in slots]
            fused = None
            if fusion is not None:
                frame, fts, _seq = cam.latest()
                if frame is not None:
                    persons = pose.process(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB), int(now * 1000))
                    view = cv2.resize(frame, (640, 360))
                    for pn in persons:
                        cx = int(pn.x_norm * 640)
                        cv2.line(view, (cx, 0), (cx, 360), (80, 220, 80), 2, cv2.LINE_AA)
                        cv2.putText(view, f"{math.degrees(pn.bearing):+.1f} deg", (cx + 6, 24),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (80, 220, 80), 2, cv2.LINE_AA)
                    cv2.putText(view, "camera (unmirrored) - green line = torso bearing", (8, 350),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (239, 163, 255), 1, cv2.LINE_AA)
                    cv2.imshow("camera", view)
                live = [t for t in slots if t is not None]
                if len(persons) == 1 and len(live) == 1:
                    offs_buf.append(math.degrees(math.atan2(live[0].x, live[0].y)) - math.degrees(persons[0].bearing))
                fused = fusion.fuse(slots, persons, now)
                for tg in fused:
                    if tg is not None:
                        fused_hist.append((math.hypot(tg.x, tg.y), math.degrees(math.atan2(tg.x, tg.y))))
            if now - state["t_rate"] >= 1.0:
                state["rate"] = (state["frames"] - state["n_rate"]) / (now - state["t_rate"])
                state["t_rate"], state["n_rate"] = now, state["frames"]

            # ---- draw ----
            img = np.full((H, W, 3), DARK, np.uint8)
            ppm = (H - 120) / state["range"]                       # pixels per metre
            ox, oy = W // 2, H - 60                                # sensor position (bottom centre)

            def px(x: float, y: float) -> tuple[int, int]:
                if state["mirror"]:
                    x = -x
                return int(ox + x * ppm), int(oy - y * ppm)

            for m in range(1, int(state["range"]) + 1):           # range rings + labels
                cv2.circle(img, (ox, oy), int(m * ppm), GREY, 1, cv2.LINE_AA)
                cv2.putText(img, f"{m} m", (ox + 4, oy - int(m * ppm) - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.4, GREY, 1, cv2.LINE_AA)
            if fusion is not None:                                # camera bearing rays (green)
                for p in persons:
                    ex, ey = px(state["range"] * math.sin(p.bearing), state["range"] * math.cos(p.bearing))
                    cv2.line(img, (ox, oy), (ex, ey), GREEN, 1, cv2.LINE_AA)
            for ang in (-60, -30, 0, 30, 60):                      # bearing lines (FOV ±60°)
                ex, ey = px(state["range"] * math.sin(math.radians(ang)), state["range"] * math.cos(math.radians(ang)))
                cv2.line(img, (ox, oy), (ex, ey), GREY, 1, cv2.LINE_AA)
            cv2.circle(img, (ox, oy), 6, WHITE, -1, cv2.LINE_AA)
            cv2.putText(img, "sensor" + ("  (mirrored: visitor view)" if state["mirror"] else "  (sensor view: + = sensor's right)"),
                        (ox + 10, oy + 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45, WHITE, 1, cv2.LINE_AA)

            for i in range(3):
                col = COLORS[i]
                pts = [px(x, y) for x, y in trails[i]]
                for k in range(1, len(pts)):                     # trail, fading
                    alpha = k / len(pts)
                    c = tuple(int(v * (0.25 + 0.75 * alpha)) for v in col)
                    cv2.line(img, pts[k - 1], pts[k], c, 1, cv2.LINE_AA)
                t = slots[i] if i < len(slots) else None
                if t is not None:
                    p = px(t.x, t.y)
                    r_px = max(4, int(t.resolution / 1000.0 * ppm / 2))   # blob radius from the module's resolution field
                    cv2.circle(img, p, r_px, col, 1, cv2.LINE_AA)
                    cv2.circle(img, p, 5, col, -1, cv2.LINE_AA)
                    cv2.putText(img, f"#{i}", (p[0] + 8, p[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1, cv2.LINE_AA)
                if state["smooth"] and i < len(smoothed) and smoothed[i] is not None:
                    q = px(smoothed[i].x, smoothed[i].y)
                    cv2.circle(img, q, 9, WHITE, 2, cv2.LINE_AA)   # smoothed = white ring
                if fused is not None and fused[i] is not None:
                    q = px(fused[i].x, fused[i].y)
                    cv2.circle(img, q, 12, GREEN, 2, cv2.LINE_AA)  # fused = green ring
                    cv2.line(img, (q[0] - 16, q[1]), (q[0] + 16, q[1]), GREEN, 1, cv2.LINE_AA)

            # ---- stats panel ----
            y0 = 24
            age_ms = (now - ts) * 1000 if ts else 9999
            cv2.putText(img, f"{'replay' if a.replay else a.port}  {state['rate']:4.1f} fps  age {age_ms:4.0f} ms  mode {state['mode']}"
                        f"  {'REC ' + str(state['rec_path']) if state['rec'] else ''}", (10, y0), cv2.FONT_HERSHEY_SIMPLEX, 0.55, WHITE, 1, cv2.LINE_AA)
            y0 += 22
            cv2.putText(img, f"filled = raw target   ring = module resolution   white ring = polar-smoothed"
                             f" (bearing cutoff {smoother.bearing_cutoff:.2f} Hz  beta {smoother.beta:.2f})", (10, y0), cv2.FONT_HERSHEY_SIMPLEX, 0.45, GREY, 1, cv2.LINE_AA)
            y0 += 30
            for i in range(3):
                h = hist[i]
                t = slots[i] if i < len(slots) else None
                if t is None or len(h) < 3:
                    continue
                arr = np.array(h)
                rng_sd, brg_sd = arr[:, 0].std(), arr[:, 1].std()
                lat_sd = math.radians(brg_sd) * arr[:, 0].mean()          # bearing jitter as metres at that range
                cv2.putText(img, f"#{i}  x {t.x:+.2f}  y {t.y:.2f} m   range {arr[:, 0].mean():.2f} m sd {rng_sd * 100:4.1f} cm"
                                 f"   bearing {arr[:, 1].mean():+5.1f} deg sd {brg_sd:4.1f} deg (= {lat_sd * 100:4.1f} cm)"
                                 f"   v {t.speed:+.2f}   res {t.resolution}",
                            (10, y0), cv2.FONT_HERSHEY_SIMPLEX, 0.5, COLORS[i], 1, cv2.LINE_AA)
                y0 += 22
            if fusion is not None and len(fused_hist) >= 3:
                arr = np.array(fused_hist)
                lat = math.radians(arr[:, 1].std()) * arr[:, 0].mean()
                diff_txt = f"   radar-cam diff {np.median(offs_buf):+.1f} deg" if len(offs_buf) >= 5 else ""
                cv2.putText(img, f"FUSED  bearing sd {arr[:, 1].std():4.2f} deg (= {lat * 100:4.1f} cm)   persons {len(persons)}"
                                 f"   offset {math.degrees(fusion.offset):+.1f}{diff_txt}{'   FLIP' if state['flip'] else ''}",
                            (10, y0), cv2.FONT_HERSHEY_SIMPLEX, 0.5, GREEN, 1, cv2.LINE_AA)
                y0 += 22
            cv2.putText(img, "q quit  s smooth  c clear  r rec  1/2 single/multi  m mirror  +/- range  [ ] cutoff  , . beta  f flip radar  o auto-offset",
                        (10, H - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.45, GREY, 1, cv2.LINE_AA)

            if state["msg"] and now < state["msg_until"]:
                cv2.putText(img, state["msg"], (14, H // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (80, 220, 80), 3, cv2.LINE_AA)
            cv2.imshow("LD2450 raw view", img)
            k = cv2.waitKey(30) & 0xFF
            if k == ord("q"):
                break
            elif k == ord("s"):
                state["smooth"] = not state["smooth"]
            elif k == ord("c"):
                for d in trails.values():
                    d.clear()
            elif k == ord("m"):
                state["mirror"] = not state["mirror"]
            elif k == ord("r"):
                start_rec(None if state["rec"] is not None else a.record)
            elif k in (ord("+"), ord("=")):
                state["range"] = max(2.0, state["range"] - 1)
            elif k == ord("-"):
                state["range"] = min(8.0, state["range"] + 1)
            elif k == ord("f"):
                state["flip"] = not state["flip"]
                offs_buf.clear()
                osd(f"RADAR FLIP {'ON' if state['flip'] else 'OFF'}")
            elif k == ord("o") and fusion is not None:
                if len(offs_buf) >= 5:
                    fusion.offset = math.radians(float(np.median(offs_buf)))
                    osd(f"OFFSET SET: --fusion-offset {math.degrees(fusion.offset):.1f}"
                        f"{' --radar-flip' if state['flip'] else ''}")
                else:
                    osd("NO SAMPLES - stand alone in view of camera AND radar for ~1 s")
            elif k == ord("["):
                smoother.set_params(bearing_cutoff=smoother.bearing_cutoff / 1.25)
            elif k == ord("]"):
                smoother.set_params(bearing_cutoff=smoother.bearing_cutoff * 1.25)
            elif k == ord(","):
                smoother.set_params(beta=max(0.0, smoother.beta - 0.05))
            elif k == ord("."):
                smoother.set_params(beta=smoother.beta + 0.05)
            elif k in (ord("1"), ord("2")) and not a.replay:
                ok = src.set_single_target(k == ord("1"))
                state["mode"] = src.query_target_mode() or "?"
                print("set", "single" if k == ord("1") else "multi", "->", ok, "now:", state["mode"])
    except KeyboardInterrupt:
        pass
    finally:
        if state["rec"] is not None:
            state["rec_file"].close()
        src.close()
        if cam is not None:
            cam.close()
        if pose is not None:
            pose.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
