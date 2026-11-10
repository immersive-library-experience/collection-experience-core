"""HLK-LD2450 24 GHz radar: serial frame parser + reader thread.

Frame (30 bytes, ~10 Hz): AA FF 03 00 | 3 × (x int16, y int16, speed int16, resolution uint16)
| 55 CC. Little-endian; x/y/speed use a sign-magnitude style: bit 15 set → positive, clear →
negative (per Hi-Link manual / ESPHome ld2450). x, y in mm (y = distance in front of the sensor,
x = lateral, positive to the sensor's right when looking along +y), speed in cm/s. An all-zero
target slot means "no target". Default UART 256000 8N1, 3.3 V TTL, 5 V supply.
"""
from __future__ import annotations

import logging
import threading
import time
from dataclasses import dataclass

log = logging.getLogger(__name__)

HEADER = b"\xaa\xff\x03\x00"
TAIL = b"\x55\xcc"
FRAME_LEN = 30


@dataclass(frozen=True)
class Target:
    x: float          # metres, lateral (+ = right as seen from the sensor)
    y: float          # metres, distance from the sensor
    speed: float      # m/s (+ = moving away)
    resolution: int   # mm

    @property
    def distance(self) -> float:
        return (self.x ** 2 + self.y ** 2) ** 0.5


def _signed(raw: int) -> int:
    return (raw & 0x7FFF) if raw & 0x8000 else -raw


def parse_frame(frame: bytes) -> list:
    """Parse one 30-byte frame into three *positional* slots (None = empty slot, so /person/{i}
    and the engagement lock keep referring to the same radar track). Raises ValueError on a
    malformed frame."""
    if len(frame) != FRAME_LEN or frame[:4] != HEADER or frame[-2:] != TAIL:
        raise ValueError("not an LD2450 frame")
    out: list[Target | None] = []
    for i in range(3):
        o = 4 + i * 8
        x = _signed(frame[o] | frame[o + 1] << 8)
        y = _signed(frame[o + 2] | frame[o + 3] << 8)
        s = _signed(frame[o + 4] | frame[o + 5] << 8)
        r = frame[o + 6] | frame[o + 7] << 8
        if x == 0 and y == 0 and s == 0 and r == 0:
            out.append(None)
        else:
            out.append(Target(x / 1000.0, y / 1000.0, s / 100.0, r))
    return out


class FrameSplitter:
    """Feed arbitrary byte chunks; yields complete frames."""

    def __init__(self) -> None:
        self.buf = bytearray()

    def feed(self, data: bytes) -> list[bytes]:
        self.buf += data
        frames: list[bytes] = []
        while True:
            i = self.buf.find(HEADER)
            if i < 0:
                if len(self.buf) > 3:
                    del self.buf[:-3]
                break
            if i > 0:
                del self.buf[:i]
            if len(self.buf) < FRAME_LEN:
                break
            cand = bytes(self.buf[:FRAME_LEN])
            if cand[-2:] == TAIL:
                frames.append(cand)
                del self.buf[:FRAME_LEN]
            else:
                del self.buf[:1]   # false header; resync
        return frames


# ---- configuration protocol (Hi-Link serial protocol; same bytes as the ESPHome component) ----
CMD_HEADER = b"\xfd\xfc\xfb\xfa"
CMD_FOOTER = b"\x04\x03\x02\x01"
CMD_ENABLE_CONF, CMD_END_CONF = 0xFF, 0xFE
CMD_SINGLE_TARGET, CMD_MULTI_TARGET, CMD_QUERY_TARGET_MODE = 0x80, 0x90, 0x91
CMD_QUERY_VERSION, CMD_RESTART, CMD_BLUETOOTH, CMD_QUERY_MAC = 0xA0, 0xA3, 0xA4, 0xA5


def build_command(cmd: int, value: bytes = b"") -> bytes:
    body = bytes([cmd, 0x00]) + value
    return CMD_HEADER + len(body).to_bytes(2, "little") + body + CMD_FOOTER


def format_mac(payload: bytes | None) -> str | None:
    """ACK payload of the MAC query -> 'ec:e6:89:71:5b:c1' (None when there was no answer)."""
    if not payload or len(payload) < 6:
        return None
    return ":".join(f"{b:02x}" for b in payload[:6])


def parse_ack(buf: bytes, cmd: int) -> bytes | None:
    """Return the ACK payload (after the status word) for `cmd`, or None if not found/failed."""
    i = buf.find(CMD_HEADER)
    while i >= 0:
        if len(buf) < i + 10:
            return None
        n = int.from_bytes(buf[i + 4:i + 6], "little")
        fr = buf[i + 6:i + 6 + n]
        if len(fr) == n and buf[i + 6 + n:i + 10 + n] == CMD_FOOTER and fr[0] == cmd and fr[1] == 0x01:
            status = int.from_bytes(fr[2:4], "little")
            return fr[4:] if status == 0 else None
        i = buf.find(CMD_HEADER, i + 1)
    return None


class LD2450Reader:
    """Background serial reader; `latest()` returns (slots, timestamp, frame_count).
    `on_frame` (optional callback) receives (slots, timestamp) for every frame — used by the
    analysis tools for trails / recording."""

    def __init__(self, port: str, baud: int = 256000, on_frame=None) -> None:
        import serial  # pyserial

        # short timeout + read-what's-there: a blocking read(64) would wait for two 30-byte frames
        # and add 100-200 ms of latency to every position
        self._port, self._baud = port, baud
        self._ser = serial.Serial(port, baud, timeout=0.02)
        self._lock = threading.Lock()
        self._targets: list[Target | None] = [None, None, None]
        self._ts = 0.0
        self._frames = 0
        self._on_frame = on_frame
        self._ack = bytearray()
        self._want_ack = False
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._loop, name="ld2450", daemon=True)
        self._thread.start()
        log.info("LD2450 on %s @ %d", port, baud)

    def _loop(self) -> None:
        sp = FrameSplitter()
        while not self._stop.is_set():
            try:
                data = self._ser.read(max(1, self._ser.in_waiting))
            except Exception as e:  # noqa: BLE001
                log.warning("radar read error: %s", e)
                time.sleep(0.5)
                self._reopen()          # a USB hiccup leaves the old handle dead ("Access is denied") for good
                continue
            if not data:
                continue
            if self._want_ack:
                self._ack += data
            for fr in sp.feed(data):
                try:
                    tg = parse_frame(fr)
                except ValueError:
                    continue
                ts = time.perf_counter()
                with self._lock:
                    self._targets = tg
                    self._ts = ts
                    self._frames += 1
                if self._on_frame is not None:
                    try:
                        self._on_frame(tg, ts)
                    except Exception as e:  # noqa: BLE001
                        log.warning("on_frame callback failed: %s", e)

    def _reopen(self) -> None:
        import serial  # pyserial

        try:
            self._ser.close()
        except Exception:  # noqa: BLE001
            pass
        try:
            self._ser = serial.Serial(self._port, self._baud, timeout=0.02)
            log.warning("radar %s reopened", self._port)
        except Exception:  # noqa: BLE001
            pass                        # still gone; the next read fails again and we retry

    # ---- commands ---------------------------------------------------------------------------
    def command(self, cmd: int, value: bytes = b"", timeout: float = 0.5) -> bytes | None:
        """Send one command inside an enable/end-configuration bracket and return its ACK payload."""
        results = None
        for c, v in ((CMD_ENABLE_CONF, b"\x01\x00"), (cmd, value), (CMD_END_CONF, b"")):
            self._ack = bytearray()
            self._want_ack = True
            self._ser.write(build_command(c, v))
            t0 = time.perf_counter()
            payload = None
            while time.perf_counter() - t0 < timeout:
                payload = parse_ack(bytes(self._ack), c)
                if payload is not None:
                    break
                time.sleep(0.02)
            self._want_ack = False
            if payload is None:
                log.warning("no ACK for command 0x%02X", c)
                if c == CMD_ENABLE_CONF:
                    return None
            if c == cmd:
                results = payload
        return results

    def set_single_target(self, single: bool) -> bool:
        return self.command(CMD_SINGLE_TARGET if single else CMD_MULTI_TARGET) is not None

    def query_target_mode(self) -> str | None:
        p = self.command(CMD_QUERY_TARGET_MODE)
        if p is None or len(p) < 2:
            return None
        return {1: "single", 2: "multi"}.get(int.from_bytes(p[:2], "little"), f"unknown({p.hex()})")

    def firmware_version(self) -> str | None:
        p = self.command(CMD_QUERY_VERSION)
        if p is None or len(p) < 6:
            return None
        major = int.from_bytes(p[2:4], "little")
        minor = int.from_bytes(p[4:8], "little") if len(p) >= 8 else 0
        return f"V{major >> 8}.{major & 0xFF:02d}.{minor:08X}"

    def mac_address(self) -> str | None:
        """The module's own ID: its Bluetooth MAC, 'ec:e6:89:71:5b:c1'. Unlike the COM number, which
        Windows hands out anew per USB port, it says which radar this is."""
        return format_mac(self.command(CMD_QUERY_MAC, b"\x01\x00"))

    def set_bluetooth(self, on: bool) -> bool:
        return self.command(CMD_BLUETOOTH, b"\x01\x00" if on else b"\x00\x00") is not None

    def latest(self) -> tuple[list, float, int]:
        with self._lock:
            return list(self._targets), self._ts, self._frames

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=1.0)
        try:
            self._ser.close()
        except Exception:  # noqa: BLE001
            pass
