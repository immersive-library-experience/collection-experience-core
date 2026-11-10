"""Configure the HLK-LD2450 over serial (no app needed).

    python tools/radar_config.py --port COM4 --query          # firmware + tracking mode
    python tools/radar_config.py --port COM4 --single         # single-target tracking (steadier)
    python tools/radar_config.py --port COM4 --multi          # multi-target tracking (default, 3 targets)
    python tools/radar_config.py --port COM4 --bluetooth off  # BLE off for the installation (privacy/energy)
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from collectionkit_sensors.ld2450 import LD2450Reader  # noqa: E402


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True)
    ap.add_argument("--baud", type=int, default=256000)
    ap.add_argument("--query", action="store_true")
    ap.add_argument("--single", action="store_true")
    ap.add_argument("--multi", action="store_true")
    ap.add_argument("--bluetooth", choices=["on", "off"])
    a = ap.parse_args()
    r = LD2450Reader(a.port, a.baud)
    time.sleep(0.3)
    try:
        if a.single:
            print("single-target mode:", "ok" if r.set_single_target(True) else "FAILED")
        if a.multi:
            print("multi-target mode:", "ok" if r.set_single_target(False) else "FAILED")
        if a.bluetooth:
            print("bluetooth", a.bluetooth + ":", "ok" if r.set_bluetooth(a.bluetooth == "on") else "FAILED")
        print("firmware:", r.firmware_version())
        print("tracking mode:", r.query_target_mode())
    finally:
        r.close()


if __name__ == "__main__":
    main()
