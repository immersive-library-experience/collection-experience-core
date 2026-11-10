"""Runtime configuration for the sensor-service (CLI flags → dataclass)."""
from __future__ import annotations

import argparse
from dataclasses import dataclass, field


@dataclass
class Box:
    """Interaction box inside the camera frame (normalised 0-1). Hand positions inside the box
    map to cursor 0-1; outside is clamped. Calibrate on site so a comfortable arm sweep spans
    the whole screen (gorilla-arm rule: hip-to-shoulder plane, elbow bent)."""
    x0: float = 0.15
    y0: float = 0.15
    x1: float = 0.85
    y1: float = 0.85


@dataclass
class Config:
    # camera
    camera: int | str = 0                 # index, or path to a video file
    width: int = 1280
    height: int = 720
    fps: int = 60
    backend: str = "auto"                 # auto | dshow | msmf | any
    mirror: bool = True                   # mirror so the cursor feels like a mirror
    engine: str = "gestures"              # gestures (GestureRecognizer) | hands (HandLandmarker) | off
    num_hands: int = 2
    box: Box = field(default_factory=Box)
    # radar
    radar_port: str | None = None         # e.g. COM4; None = disabled
    radar_baud: int = 256000
    radar_array: str | None = None        # "COM21:0,0;COM22:1.56,0": two+ radars, position from ranges only
    camera_hfov: float = 70.0             # horizontal FOV of the camera (C920 = 70.4)
    fusion: bool = True                   # fuse camera bearing + radar range when both present
    fusion_gate_deg: float = 20.0
    fusion_offset_deg: float = 0.0        # camera-vs-radar mounting misalignment
    radar_flip: bool = False              # radar mounted upside down (negates x)
    zone_x: float = 1.2                   # engagement zone half-width (m)
    zone_y_min: float = 0.3               # engagement zone depth range (m)
    zone_y_max: float = 2.0
    engage_within: float = 0.0            # closer than this to the glass = engaged at once, no standing still needed (0 = off; the radar service sets 1.0)
    # intents
    pinch_on: float = 0.35                # thumb-index distance / hand size → grab
    pinch_off: float = 0.50               # release threshold (hysteresis)
    grab_hold_s: float = 0.12             # a pinch must hold this long before it becomes a grab
    idle_after_s: float = 4.0             # without radar: seconds without hands before engagement drops to idle
    dwell_seconds: float = 0.8
    dwell_radius: float = 0.03            # cursor stability radius (normalised)
    push_gain: float = 1.35               # hand-scale ratio within push_window → select
    push_window: float = 0.30
    smoothing_min_cutoff: float = 1.2     # One Euro filter
    smoothing_beta: float = 0.02
    # output
    osc_host: str = "127.0.0.1"
    osc_ports: list[int] = field(default_factory=lambda: [7401])
    rate: float = 60.0                    # max emit rate (Hz) for continuous streams
    preview: bool = True
    preview_pos: tuple[int, int] | None = None   # put the preview window here (a second monitor)
    snapshot: str = ""                           # write the preview image here every snapshot_every s
    snapshot_every: float = 2.0
    log_level: str = "info"


def parse_args(argv: list[str] | None = None) -> Config:
    p = argparse.ArgumentParser(prog="collectionkit-sensors",
                                description="Camera + radar → intents → OSC (contract v0.2)")
    p.add_argument("--camera", default="0", help="camera index or video file path (default 0)")
    p.add_argument("--width", type=int, default=1280)
    p.add_argument("--height", type=int, default=720)
    p.add_argument("--fps", type=int, default=60)
    p.add_argument("--backend", choices=["auto", "dshow", "msmf", "any"], default="auto")
    p.add_argument("--no-mirror", action="store_true")
    p.add_argument("--engine", choices=["gestures", "hands", "off"], default="gestures")
    p.add_argument("--hands", type=int, default=2, dest="num_hands")
    p.add_argument("--box", default="0.15,0.15,0.85,0.85", help="interaction box x0,y0,x1,y1 (0-1)")
    p.add_argument("--radar", default=None, help="serial port of the HLK-LD2450, e.g. COM4")
    p.add_argument("--radar-baud", type=int, default=256000)
    p.add_argument("--radar-array", default=None,
                   help='two or more LD2450s a metre or more apart, "PORT:x,y;PORT:x,y" (m, on a line, looking +y): '
                        "position from their ranges only, origin between them (instead of --radar)")
    p.add_argument("--zone", default="1.2,0.3,2.0", help="engagement zone half-width,y-min,y-max (m)")
    p.add_argument("--camera-hfov", type=float, default=70.0, help="horizontal FOV in degrees (C920 = 70.4)")
    p.add_argument("--no-fusion", action="store_true", help="disable camera+radar fusion")
    p.add_argument("--fusion-gate", type=float, default=20.0, help="association gate in degrees")
    p.add_argument("--fusion-offset", type=float, default=0.0, help="camera-vs-radar bearing offset (deg)")
    p.add_argument("--radar-flip", action="store_true", help="radar mounted upside down (negate x)")
    p.add_argument("--osc-host", default="127.0.0.1")
    p.add_argument("--osc-port", default="7401", help="destination port(s), comma-separated (e.g. 7401,7405)")
    p.add_argument("--rate", type=float, default=60.0)
    p.add_argument("--no-preview", action="store_true")
    p.add_argument("--preview-pos", default=None, help="screen position x,y for the preview window (e.g. a second monitor)")
    p.add_argument("--snapshot", default="", help="write the preview image to this path every --snapshot-every seconds (remote tuning)")
    p.add_argument("--snapshot-every", type=float, default=2.0)
    p.add_argument("--dwell", type=float, default=0.8)
    p.add_argument("--grab-hold", type=float, default=0.12, help="seconds a pinch must hold before it counts as a grab")
    p.add_argument("--idle-after", type=float, default=4.0, help="without radar: seconds without hands before idle")
    p.add_argument("--cursor-smooth", type=float, default=1.2, help="One Euro min cutoff (Hz): lower = calmer cursor at rest")
    p.add_argument("--cursor-beta", type=float, default=0.02, help="One Euro beta: higher = less lag on fast moves")
    p.add_argument("--log", default="info")
    a = p.parse_args(argv)

    cam: int | str = int(a.camera) if a.camera.isdigit() else a.camera
    bx = [float(v) for v in a.box.split(",")]
    zx, zy0, zy1 = [float(v) for v in a.zone.split(",")]
    return Config(camera=cam, width=a.width, height=a.height, fps=a.fps, backend=a.backend,
                  mirror=not a.no_mirror, engine=a.engine, num_hands=a.num_hands,
                  box=Box(*bx), radar_port=a.radar, radar_baud=a.radar_baud, radar_array=a.radar_array,
                  zone_x=zx, zone_y_min=zy0, zone_y_max=zy1,
                  camera_hfov=a.camera_hfov, fusion=not a.no_fusion, radar_flip=a.radar_flip,
                  fusion_gate_deg=a.fusion_gate, fusion_offset_deg=a.fusion_offset,
                  osc_host=a.osc_host, osc_ports=[int(v) for v in str(a.osc_port).split(",")], rate=a.rate,
                  preview=not a.no_preview, dwell_seconds=a.dwell, log_level=a.log,
                  preview_pos=(tuple(int(v) for v in a.preview_pos.split(",")) if a.preview_pos else None),
                  snapshot=a.snapshot, snapshot_every=a.snapshot_every, grab_hold_s=a.grab_hold,
                  idle_after_s=a.idle_after, smoothing_min_cutoff=a.cursor_smooth, smoothing_beta=a.cursor_beta)
