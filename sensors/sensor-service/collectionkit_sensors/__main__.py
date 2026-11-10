"""Entry point: python -m collectionkit_sensors [--camera 0] [--radar COM4] [--osc-port 7401] ..."""
from __future__ import annotations

import logging
import sys
import time

import cv2

from .config import Box, Config, parse_args
from .engagement import Engagement
from .intents import IntentEngine
from .osc_out import OscOut

log = logging.getLogger("sensors")


def main(argv: list[str] | None = None) -> int:
    cfg: Config = parse_args(argv)
    logging.basicConfig(level=getattr(logging, cfg.log_level.upper(), logging.INFO),
                        format="%(asctime)s %(levelname)-7s %(name)s: %(message)s", datefmt="%H:%M:%S")

    osc = OscOut(cfg.osc_host, cfg.osc_ports, cfg.rate)
    engine = IntentEngine(cfg)
    engage = Engagement(cfg)

    radar = None
    if cfg.radar_array:                          # same interface as one reader: latest() / close()
        from .range_array import ArrayRadar
        radar = ArrayRadar(cfg.radar_array, cfg.radar_baud)
    elif cfg.radar_port:
        from .ld2450 import LD2450Reader
        radar = LD2450Reader(cfg.radar_port, cfg.radar_baud)

    cap = tracker = None
    if cfg.engine != "off":
        from .capture import Capture
        from .hands import HandTracker
        tracker = HandTracker(cfg.engine, cfg.num_hands)      # model first: a download failure must not hold the camera
        cap = Capture(cfg.camera, cfg.width, cfg.height, cfg.fps, cfg.backend)

    pose = fusion = None
    persons = []
    if cfg.fusion and radar is not None and cap is not None:
        from .fusion import PersonFusion
        from .pose import PoseTracker
        pose = PoseTracker(num_poses=2, hfov_deg=cfg.camera_hfov)
        fusion = PersonFusion(gate_deg=cfg.fusion_gate_deg, bearing_offset_deg=cfg.fusion_offset_deg)
        log.info("camera+radar fusion on (gate %.0f deg, offset %.1f deg)", cfg.fusion_gate_deg, cfg.fusion_offset_deg)

    if cfg.preview and cap is not None:
        from .preview import draw
    else:
        draw = None  # type: ignore

    t0 = time.perf_counter()
    last_seq = -1
    frames = 0
    fps = 0.0
    fps_t = t0
    hb_t = t0
    snap_t = t0
    hands_seen_t = -1e9
    preview_placed = False
    obs = []
    n_hands_last = -1
    radar_txt = ""
    log.info("running — Ctrl+C to stop")
    osc.send([("/engage/state", [engage.state]), ("/engage/user", [-1])])   # initial state for TD
    try:
        while True:
            now = time.perf_counter()
            msgs = []

            # radar → (fusion) → engagement (radar 10 Hz; fused bearing updates at camera rate)
            if radar is not None:
                targets, rts, nfr = radar.latest()
                if cfg.radar_flip:
                    from .ld2450 import Target as _T
                    targets = [None if t is None else _T(-t.x, t.y, t.speed, t.resolution) for t in targets]
                if now - rts > 1.0:
                    targets = []           # stale → nobody
                n_raw = sum(1 for x in targets if x is not None)
                if fusion is not None and targets:
                    targets = fusion.fuse(targets, persons, now)
                    radar_txt = (f"radar {n_raw} tgt  fused {fusion.stats.matched}"
                                 f"{' cam-only ' + str(fusion.stats.camera_only) if fusion.stats.camera_only else ''}")
                else:
                    radar_txt = f"radar {n_raw} tgt"
                msgs += engage.update(targets, now, hands_present=any(h.present for h in engine.hands))

            # camera → hands → intents
            if cap is not None:
                frame, ts, seq = cap.latest()
                if frame is not None and seq != last_seq:
                    last_seq = seq
                    rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                    if pose is not None:
                        persons = pose.process(rgb, int((now - t0) * 1000))
                    obs = tracker.process(rgb, int((now - t0) * 1000))
                    if len(obs) != n_hands_last:
                        n_hands_last = len(obs)
                        log.debug("hands in view: %d", n_hands_last)
                    new = engine.update(obs, now)
                    for addr, args in new:              # events also go to the log (no monitor needed)
                        if addr in ("/intent/select", "/intent/grab", "/intent/swipe", "/intent/zoom_active")                                 or addr.endswith("/present") or (addr.endswith("/gesture") and args[0] != "None"):
                            log.info("event %s %s", addr, [round(a, 3) if isinstance(a, float) else a for a in args])
                    msgs += new
                    frames += 1
                    if draw is not None:
                        img = draw(frame, cfg, obs, engine, engage.state, fps, radar_txt, now)
                        cv2.imshow("collectionkit sensors", img)
                        if cfg.preview_pos and not preview_placed:
                            cv2.moveWindow("collectionkit sensors", cfg.preview_pos[0], cfg.preview_pos[1])
                            preview_placed = True
                        if cfg.snapshot and now - snap_t >= cfg.snapshot_every:
                            snap_t = now
                            try:
                                import os
                                cv2.imwrite(cfg.snapshot + ".tmp.jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])
                                os.replace(cfg.snapshot + ".tmp.jpg", cfg.snapshot)
                            except Exception as ex:
                                log.debug("snapshot failed: %s", ex)
                        k = cv2.waitKey(1) & 0xFF
                        if k == ord("q"):
                            break
                        elif k == ord("m"):
                            cfg.mirror = not cfg.mirror
                        elif k == ord("r"):
                            cfg.box = Box()
                        elif k == ord("b") and len(obs) >= 1:
                            xs = [float(o.index_tip[0]) for o in obs]
                            ys = [float(o.index_tip[1]) for o in obs]
                            if len(obs) == 1:   # one hand = the *visual* top-left corner
                                x, y = xs[0], ys[0]
                                if cfg.mirror:  # visual left = image right
                                    cfg.box = Box(cfg.box.x0, min(y, cfg.box.y1 - 0.1), max(x, cfg.box.x0 + 0.1), cfg.box.y1)
                                else:
                                    cfg.box = Box(min(x, cfg.box.x1 - 0.1), min(y, cfg.box.y1 - 0.1), cfg.box.x1, cfg.box.y1)
                            else:
                                cfg.box = Box(min(xs), min(ys), max(xs), max(ys))
                            log.info("box = %.2f,%.2f,%.2f,%.2f", cfg.box.x0, cfg.box.y0, cfg.box.x1, cfg.box.y1)
                else:
                    time.sleep(0.001)
            else:
                time.sleep(0.02)

            # without radar the gate is hand presence (documented in README)
            if radar is None:
                # Hysteresis: a hand that drops out for a moment (edge of the frame, a turn of the
                # wrist) must not flip the wall to idle and back — idle only after idle_after_s
                if any(h.present for h in engine.hands):
                    hands_seen_t = now
                st = "active" if now - hands_seen_t < cfg.idle_after_s else "idle"
                if st != engage.state:
                    engage.state, engage.since = st, now
                    msgs += [("/engage/state", [st]), ("/engage/user", [-1])]

            if now - fps_t >= 1.0:              # every loop, so a stalled camera shows fps 0
                fps = frames / (now - fps_t)
                frames, fps_t = 0, now
                if cap is not None and fps == 0:
                    log.warning("camera delivers no frames")
            if now - hb_t >= 1.0:
                radar_alive = 1 if (radar is not None and now - radar.latest()[1] < 1.0) else 0
                msgs.append(("/sensors/heartbeat", [fps, radar_alive, engage.state]))
                hb_t = now
            if msgs:
                osc.send(msgs, now)
    except KeyboardInterrupt:
        pass
    finally:
        if cap is not None:
            cap.close()
        if tracker is not None:
            tracker.close()
        if pose is not None:
            pose.close()
        if radar is not None:
            radar.close()
        cv2.destroyAllWindows()
        log.info("stopped; %d OSC messages sent", osc.sent)
    return 0


if __name__ == "__main__":
    sys.exit(main())
