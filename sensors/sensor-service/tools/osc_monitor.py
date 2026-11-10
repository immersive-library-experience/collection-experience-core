"""Print everything the sensor-service sends (what TouchDesigner would receive).

    python tools/osc_monitor.py [--port 7401] [--filter /intent]

Continuous streams are summarised once per second; events are printed immediately.
"""
from __future__ import annotations

import argparse
import threading
import time

from pythonosc.dispatcher import Dispatcher
from pythonosc.osc_server import ThreadingOSCUDPServer

EVENTS = ("/intent/select", "/intent/grab", "/intent/swipe", "/intent/zoom_active", "/engage/state",
          "/engage/user", "/sensors/heartbeat")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=7401)
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--filter", default="", help="only show addresses starting with this")
    a = ap.parse_args()

    counts: dict[str, int] = {}
    latest: dict[str, tuple] = {}
    lock = threading.Lock()

    def handler(addr, *args):
        if a.filter and not addr.startswith(a.filter):
            return
        with lock:
            counts[addr] = counts.get(addr, 0) + 1
            latest[addr] = args
        if addr in EVENTS or addr.endswith("/present"):
            print(f"{time.strftime('%H:%M:%S')}  {addr:24s} {args}")

    disp = Dispatcher()
    disp.set_default_handler(handler)
    srv = ThreadingOSCUDPServer((a.host, a.port), disp)
    print(f"listening on {a.host}:{a.port} — Ctrl+C to stop")
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    try:
        while True:
            time.sleep(1.0)
            with lock:
                cont = {k: v for k, v in counts.items() if k not in EVENTS and not k.endswith("/present")}
                if cont:
                    line = "  ".join(f"{k}×{v} {tuple(round(x, 3) if isinstance(x, float) else x for x in latest[k])}"
                                     for k, v in sorted(cont.items()))
                    print(f"{time.strftime('%H:%M:%S')}  {line}")
                counts.clear()
    except KeyboardInterrupt:
        srv.shutdown()


if __name__ == "__main__":
    main()
