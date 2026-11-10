"""Sends a scripted contract-v0.2 sequence to an OSC listener (Explorer --osc-port, TouchDesigner,
osc_monitor) so the intent → scene mapping can be verified without a camera or radar.

    python tools/osc_demo_sequence.py [--port 7401] [--host 127.0.0.1] [--fast]

The sequence mirrors a visitor: radar sees someone (engage active) → a hand appears and
sweeps across the view with a dwell ring filling up → dwell-select → grab and drag → two-hand
zoom in and back → swipe → hand leaves → radar idle.
"""
from __future__ import annotations

import argparse
import time

from pythonosc.udp_client import SimpleUDPClient


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=7401)
    ap.add_argument("--fast", action="store_true", help="no pauses between steps")
    a = ap.parse_args()
    c = SimpleUDPClient(a.host, a.port)
    pause = (lambda s: None) if a.fast else time.sleep
    frame = 0.0 if a.fast else 1 / 60

    def step(label: str) -> None:
        print(f"→ {label}")

    step("radar: someone walks in from the left and comes closer (present, 3 s of lateral/proximity)")
    c.send_message("/person/0/present", [1])
    c.send_message("/engage/state", ["present"])
    c.send_message("/engage/user", [0])
    for i in range(91):
        t = i / 90
        c.send_message("/person/0/pos", [-1.2 + 1.6 * t, 2.8 - 1.6 * t])
        c.send_message("/engage/lateral", [0.2 + 0.6 * t])
        c.send_message("/engage/proximity", [0.9 * t])
        time.sleep(0.0 if a.fast else 1 / 30)
    step("radar: standing still -> engaged, then hands -> active")
    c.send_message("/engage/state", ["engaged"])
    pause(0.6)
    c.send_message("/engage/state", ["active"])
    pause(0.5)

    step("hand 0 appears, sweeps 0.20→0.60 with dwell ramp")
    c.send_message("/hand/0/present", [1])
    for i in range(61):
        t = i / 60
        c.send_message("/hand/0/cursor", [0.20 + 0.40 * t, 0.50])
        c.send_message("/hand/0/pinch", [1.0])
        c.send_message("/intent/dwell", [t])
        time.sleep(frame)
    step("dwell select at (0.60, 0.50)")
    c.send_message("/intent/select", [0.60, 0.50, "dwell"])
    c.send_message("/intent/dwell", [0.0])
    pause(1.5)

    step("grab + 30 drag frames (du = +0.01)")
    c.send_message("/intent/grab", [1, 0])
    for i in range(30):
        c.send_message("/hand/0/cursor", [0.60 + 0.01 * i, 0.50])
        c.send_message("/intent/drag", [0.01, 0.0, 0.01 * (i + 1), 0.0, 0])
        time.sleep(frame)
    c.send_message("/intent/grab", [0, 0])
    pause(1.0)

    step("two-hand zoom 1.0 → 1.8 → 1.0 around the centre")
    c.send_message("/hand/1/present", [1])
    c.send_message("/intent/zoom_active", [1])
    for i in range(1, 25):
        s = 1.0 + 0.8 * (i / 24)
        c.send_message("/intent/zoom", [s, 0.5, 0.5])
        time.sleep(frame)
    for i in range(24, 0, -1):
        s = 1.0 + 0.8 * (i / 24)
        c.send_message("/intent/zoom", [s, 0.5, 0.5])
        time.sleep(frame)
    c.send_message("/intent/zoom_active", [0])
    c.send_message("/hand/1/present", [0])
    pause(1.0)

    step("swipe left")
    c.send_message("/intent/swipe", [-1, 0])
    pause(1.0)

    step("hand leaves, radar idle")
    c.send_message("/hand/0/present", [0])
    c.send_message("/engage/state", ["idle"])
    c.send_message("/engage/user", [-1])
    c.send_message("/sensors/heartbeat", [30.0, 0, "idle"])
    print("klaar")


if __name__ == "__main__":
    main()
