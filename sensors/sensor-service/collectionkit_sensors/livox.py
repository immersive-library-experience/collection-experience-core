"""Livox Mid-360 over Ethernet, without the SDK: point packets, control frames, frames, receiver.

Written from the published protocol (Livox LiDAR Communication Protocol - Mid360, and the SDK2
header livox_lidar_def.h, MIT) before the device was on the desk, so everything that touches the
wire is small, pure and unit-tested with packets built here; what still has to be confirmed on the
real unit is listed in docs/beeldengeluid-mid360-bediening.md.

    lidar 192.168.1.1XX  --UDP 56300-->  host :56301   point cloud, 96 points per packet
                         <-UDP 56100--   host :56101   control (discovery on 56000, broadcast)
                         --UDP 56400-->  host :56401   IMU, 200 Hz (when asked for: configure_imu)

All protocol data is little-endian.
"""
from __future__ import annotations

import logging
import select
import socket
import struct
import threading
import time
import zlib
from collections import deque
from dataclasses import dataclass
from pathlib import Path

import numpy as np

log = logging.getLogger("livox")

# ---- ports (lidar side fixed, host side configurable) -------------------------------------------
DISCOVERY_PORT = 56000
LIDAR_CMD_PORT = 56100
LIDAR_POINT_PORT = 56300
HOST_CMD_PORT = 56101
HOST_POINT_PORT = 56301
LIDAR_IMU_PORT = 56400
HOST_IMU_PORT = 56401

# ---- point cloud packets -------------------------------------------------------------------------
POINT_HEADER = struct.Struct("<BHHHHBBB12sIQ")       # version .. timestamp, 36 bytes
assert POINT_HEADER.size == 36

CARTESIAN_HIGH, CARTESIAN_LOW, SPHERICAL = 0x01, 0x02, 0x03
POINT_DTYPES = {
    CARTESIAN_HIGH: np.dtype([("x", "<i4"), ("y", "<i4"), ("z", "<i4"), ("r", "u1"), ("tag", "u1")]),   # mm
    CARTESIAN_LOW: np.dtype([("x", "<i2"), ("y", "<i2"), ("z", "<i2"), ("r", "u1"), ("tag", "u1")]),    # cm
    SPHERICAL: np.dtype([("depth", "<u4"), ("theta", "<u2"), ("phi", "<u2"), ("r", "u1"), ("tag", "u1")]),
}


@dataclass
class PointPacket:
    timestamp_ns: int          # time of the first point
    interval_ns: float         # last point minus first point
    udp_cnt: int
    data_type: int
    xyz: np.ndarray            # (n, 3) float32, metres, sensor frame
    reflectivity: np.ndarray   # (n,) uint8
    tag: np.ndarray            # (n,) uint8: bits 0-1 glue, 2-3 rain/fog/dust, 4-5 other (0 = confident)
    crc_ok: bool


def parse_point_packet(data: bytes, check_crc: bool = True) -> PointPacket | None:
    """One UDP datagram from port 56300; None when it is not a point packet we understand."""
    if len(data) < POINT_HEADER.size:
        return None
    (version, length, interval, dot_num, udp_cnt, _frame, data_type, _time_type, _rsvd, crc,
     timestamp) = POINT_HEADER.unpack_from(data)
    dt = POINT_DTYPES.get(data_type)
    if dt is None or dot_num == 0:
        return None
    end = POINT_HEADER.size + dot_num * dt.itemsize
    if len(data) < end:
        return None
    crc_ok = True
    if check_crc and crc != 0:
        # CRC-32 over timestamp + data (header offset 28 onwards). The real Mid-360 (14-10-2026, firmware
        # as delivered) leaves the field at 0 in every point packet: 0 means "not filled in", not "wrong"
        crc_ok = (zlib.crc32(data[28:end]) & 0xFFFFFFFF) == crc
    pts = np.frombuffer(data, dtype=dt, count=dot_num, offset=POINT_HEADER.size)
    if data_type == SPHERICAL:
        depth = pts["depth"].astype(np.float32) / 1000.0
        theta = np.radians(pts["theta"].astype(np.float32) / 100.0)     # zenith, 0.01 degree
        phi = np.radians(pts["phi"].astype(np.float32) / 100.0)         # azimuth, 0.01 degree
        xyz = np.stack([depth * np.sin(theta) * np.cos(phi), depth * np.sin(theta) * np.sin(phi),
                        depth * np.cos(theta)], axis=1)
    else:
        scale = 1000.0 if data_type == CARTESIAN_HIGH else 100.0
        xyz = np.stack([pts["x"], pts["y"], pts["z"]], axis=1).astype(np.float32) / scale
    return PointPacket(int(timestamp), interval * 100.0, udp_cnt, data_type, xyz,
                       pts["r"].copy(), pts["tag"].copy(), crc_ok)


def build_point_packet(xyz_m: np.ndarray, timestamp_ns: int, udp_cnt: int = 0, data_type: int = CARTESIAN_HIGH,
                       reflectivity: int = 60, interval_ns: float = 4800.0) -> bytes:
    """The other direction, for tests and the UDP simulator: up to 96 points in one datagram."""
    dt = POINT_DTYPES[data_type]
    n = len(xyz_m)
    pts = np.zeros(n, dtype=dt)
    scale = 1000.0 if data_type == CARTESIAN_HIGH else 100.0
    q = np.round(np.asarray(xyz_m, dtype=np.float64) * scale)
    pts["x"], pts["y"], pts["z"] = q[:, 0], q[:, 1], q[:, 2]
    pts["r"] = reflectivity
    body = struct.pack("<Q", int(timestamp_ns)) + pts.tobytes()
    crc = zlib.crc32(body) & 0xFFFFFFFF
    length = POINT_HEADER.size + n * dt.itemsize
    head = struct.pack("<BHHHHBBB12sI", 0, length, int(interval_ns / 100.0), n, udp_cnt & 0xFFFF, 0, data_type, 0,
                       b"\0" * 12, crc)
    return head + body


def packets_for(xyz_m: np.ndarray, t0_ns: int, frame_ns: int = 100_000_000, per_packet: int = 96) -> list[bytes]:
    """A whole frame cut into datagrams of 96 points, timestamps spread over the frame."""
    n = len(xyz_m)
    k = max(1, (n + per_packet - 1) // per_packet)
    out = []
    for i in range(k):
        chunk = xyz_m[i * per_packet:(i + 1) * per_packet]
        if len(chunk):
            out.append(build_point_packet(chunk, t0_ns + int(frame_ns * i / k), udp_cnt=i))
    return out


# ---- control frames -----------------------------------------------------------------------------
CMD_HEADER = struct.Struct("<BBHIHBB6sHI")            # sof .. crc32, 24 bytes
assert CMD_HEADER.size == 24
CMD_DISCOVERY = 0x0000
CMD_PARAM_CONFIG = 0x0100
KEY_PCL_DATA_TYPE = 0x0000
KEY_POINT_HOST_IPCFG = 0x0006
KEY_IMU_HOST_IPCFG = 0x0007
KEY_WORK_MODE = 0x001A
KEY_IMU_DATA_EN = 0x001C
WORK_SAMPLING, WORK_IDLE, WORK_READY = 0x01, 0x02, 0x09


def crc16_ccitt_false(data: bytes) -> int:
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, xorout 0."""
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def build_command(seq: int, cmd_id: int, payload: bytes = b"", ack: bool = False, from_lidar: bool = False) -> bytes:
    length = CMD_HEADER.size + len(payload)
    head18 = struct.pack("<BBHIHBB6s", 0xAA, 0, length, seq & 0xFFFFFFFF, cmd_id, 1 if ack else 0,
                         1 if from_lidar else 0, b"\0" * 6)
    crc16 = crc16_ccitt_false(head18)
    crc32 = (zlib.crc32(payload) & 0xFFFFFFFF) if payload else 0
    return head18 + struct.pack("<HI", crc16, crc32) + payload


@dataclass
class Command:
    seq: int
    cmd_id: int
    ack: bool
    from_lidar: bool
    payload: bytes
    crc_ok: bool


def parse_command(data: bytes) -> Command | None:
    if len(data) < CMD_HEADER.size or data[0] != 0xAA:
        return None
    sof, _ver, length, seq, cmd_id, cmd_type, sender, _rsvd, crc16, crc32 = CMD_HEADER.unpack_from(data)
    if length < CMD_HEADER.size or length > len(data):
        return None
    payload = bytes(data[CMD_HEADER.size:length])
    ok = crc16 == crc16_ccitt_false(data[:18]) and (crc32 == ((zlib.crc32(payload) & 0xFFFFFFFF) if payload else 0))
    return Command(seq, cmd_id, cmd_type == 1, sender == 1, payload, ok)


def param_payload(items: list[tuple[int, bytes]]) -> bytes:
    """Parameter configuration (0x0100): key_num, rsvd, then key, length, value per item."""
    out = struct.pack("<HH", len(items), 0)
    for key, value in items:
        out += struct.pack("<HH", key, len(value)) + value
    return out


def ip_bytes(ip: str) -> bytes:
    return bytes(int(p) for p in ip.split("."))


def host_ipcfg(host_ip: str, host_port: int = HOST_POINT_PORT, lidar_port: int = LIDAR_POINT_PORT) -> bytes:
    """Value of key 0x0006: where the lidar sends its points (dest ip, dest port, source port)."""
    return ip_bytes(host_ip) + struct.pack("<HH", host_port, lidar_port)


@dataclass
class Found:
    ip: str
    serial: str
    dev_type: int
    cmd_port: int


def parse_discovery(cmd: Command) -> Found | None:
    p = cmd.payload
    if cmd.cmd_id != CMD_DISCOVERY or not cmd.ack or len(p) < 24:
        return None
    serial = p[2:18].split(b"\0", 1)[0].decode("ascii", "replace")
    return Found(".".join(str(b) for b in p[18:22]), serial, p[1], struct.unpack_from("<H", p, 22)[0])


def local_ipv4() -> list[str]:
    """The IPv4 addresses of this PC (without loopback)."""
    try:
        infos = socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET)
    except OSError:
        return []
    return sorted({i[4][0] for i in infos} - {"127.0.0.1"})


def discover(timeout: float = 2.0, bind_ip: str = "0.0.0.0") -> list[Found]:
    """Broadcast a discovery request on 56000 and collect the answers.

    With bind_ip 0.0.0.0 the request goes out from every IPv4 address of this PC. Windows sends a
    broadcast from its primary address only, and the Mid-360 does not answer a request from another
    subnet: on a PC with 192.168.178.12 (router) and 192.168.1.50 (lidar) on one network card it only
    answered from .50 (14-10-2026)."""
    sources = [bind_ip] if bind_ip != "0.0.0.0" else (local_ipv4() or ["0.0.0.0"])
    socks = []
    for ip in sources:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            try:
                s.bind((ip, DISCOVERY_PORT))
            except OSError:
                s.bind((ip, 0))
            s.sendto(build_command(1, CMD_DISCOVERY), ("255.255.255.255", DISCOVERY_PORT))
        except OSError as e:
            log.debug("discovery from %s: %s", ip, e)
            s.close()
            continue
        socks.append(s)
    found: dict[str, Found] = {}
    try:
        end = time.monotonic() + timeout
        while socks and time.monotonic() < end:
            ready, _, _ = select.select(socks, [], [], 0.2)
            for s in ready:
                try:
                    data, _ = s.recvfrom(2048)
                except OSError:
                    continue
                cmd = parse_command(data)
                f = parse_discovery(cmd) if cmd else None
                if f:
                    found[f.ip] = f
    finally:
        for s in socks:
            s.close()
    return list(found.values())


def configure(lidar_ip: str, host_ip: str, host_point_port: int = HOST_POINT_PORT, timeout: float = 1.0) -> bool:
    """Tell the lidar to send its points to us (key 0x0006) in 32-bit Cartesian and to sample.
    True when the lidar acknowledged with ret_code 0; the reason is logged otherwise."""
    return _set_params(lidar_ip, host_ip, [(KEY_POINT_HOST_IPCFG, host_ipcfg(host_ip, host_point_port)),
                                           (KEY_PCL_DATA_TYPE, bytes([CARTESIAN_HIGH])),
                                           (KEY_WORK_MODE, bytes([WORK_SAMPLING]))],
                       f"sends to {host_ip}:{host_point_port}, sampling", timeout)


def configure_imu(lidar_ip: str, host_ip: str, host_imu_port: int = HOST_IMU_PORT, timeout: float = 1.0) -> bool:
    """Ask for the IMU (key 0x0007 where to, 0x001C on), apart from the points: a lidar that refuses
    this still sends its points."""
    return _set_params(lidar_ip, host_ip, [(KEY_IMU_HOST_IPCFG, host_ipcfg(host_ip, host_imu_port, LIDAR_IMU_PORT)),
                                           (KEY_IMU_DATA_EN, bytes([1]))],
                       f"sends its IMU to {host_ip}:{host_imu_port}", timeout)


def _set_params(lidar_ip: str, host_ip: str, items: list[tuple[int, bytes]], what: str, timeout: float) -> bool:
    payload = param_payload(items)
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        try:
            s.bind((host_ip, HOST_CMD_PORT))
        except OSError:
            s.bind(("0.0.0.0", 0))
        s.settimeout(timeout)
        seq = int(time.time()) & 0xFFFF
        s.sendto(build_command(seq, CMD_PARAM_CONFIG, payload), (lidar_ip, LIDAR_CMD_PORT))
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                data, _ = s.recvfrom(2048)
            except socket.timeout:
                break
            cmd = parse_command(data)
            if cmd and cmd.ack and cmd.cmd_id == CMD_PARAM_CONFIG and cmd.seq == seq:
                ret = cmd.payload[0] if cmd.payload else 0xFF
                if ret == 0:
                    log.info("lidar %s: %s", lidar_ip, what)
                    return True
                key = struct.unpack_from("<H", cmd.payload, 1)[0] if len(cmd.payload) >= 3 else -1
                log.warning("lidar %s refused the configuration: ret %d, key 0x%04x", lidar_ip, ret, key)
                return False
        log.warning("lidar %s: no answer to the configuration (is the PC on its subnet?)", lidar_ip)
        return False
    finally:
        s.close()


# ---- frames ---------------------------------------------------------------------------------------
@dataclass
class Frame:
    t: float                   # arrival time of the last packet (perf_counter seconds)
    timestamp_ns: int          # lidar time of the first point
    xyz: np.ndarray            # (n, 3) float32, sensor frame
    tag: np.ndarray
    packets: int
    bad_crc: int
    ns: np.ndarray | None = None      # (n,) lidar time of every point, ns (its packet's stamp + its place in it)
    times: np.ndarray | None = None   # (n,) the same on this PC's perf_counter clock (LidarClock)


class LidarClock:
    """The Mid-360 stamps every packet on its own clock (time since boot when it is not synchronised).
    That clock is put on this PC's perf_counter from when the packets arrive: a packet can arrive late
    (the network, a busy PC), never early. So per frame the smallest (arrival - lidar time) is a sample
    of the offset from below, and a straight line through the last half minute of them, shifted down to
    the lowest, follows the offset and the two clocks' drift. A jump of more than a second (the lidar
    restarted) starts the line again. Deterministic: only arrivals and stamps go in."""

    def __init__(self, window: int = 300) -> None:
        self.samples: deque = deque(maxlen=window)     # (arrival, offset) per frame
        self._frame_min: float | None = None
        self.a, self.b, self.t0 = 0.0, 0.0, 0.0
        self.ready = False

    def observe(self, arrival: float, lidar_ns: float) -> None:
        o = arrival - lidar_ns / 1e9
        self._frame_min = o if self._frame_min is None else min(self._frame_min, o)

    def close_frame(self, arrival: float) -> None:
        if self._frame_min is None:
            return
        o, self._frame_min = self._frame_min, None
        if self.ready and abs(o - self.offset(arrival)) > 1.0:
            self.samples.clear()
        self.samples.append((arrival, o))
        t = np.array([s[0] for s in self.samples])
        y = np.array([s[1] for s in self.samples])
        self.t0 = float(t[0])
        if len(t) >= 3 and t[-1] - t[0] > 1e-3:
            A = np.stack([np.ones_like(t), t - self.t0], axis=1)
            coef, *_ = np.linalg.lstsq(A, y, rcond=None)
            self.a = float(coef[0] + np.min(y - A @ coef))
            self.b = float(coef[1])
        else:
            self.a, self.b = float(np.min(y)), 0.0
        self.ready = True

    def offset(self, t: float) -> float:
        return self.a + self.b * (t - self.t0)


class FrameAssembler:
    """Packets in, frames out: the Mid-360 scans without repeating, so a 'frame' is a time slice
    (100 ms = 10 Hz, about 200 packets of 96 points) cut on the lidar's own clock. Every point keeps
    its time (Frame.ns, Frame.times): a frame spans 100 ms and a hand moves in that time."""

    def __init__(self, frame_seconds: float = 0.1, drop_tagged: bool = False) -> None:
        # drop_tagged stays off until the tag statistics of the real unit are known: the published
        # tables disagree on whether 1 means "probably noise" or "medium confidence normal point"
        self.frame_ns = int(frame_seconds * 1e9)
        self.drop_tagged = drop_tagged
        self._parts: list[PointPacket] = []
        self._start: int | None = None
        self._bad = 0
        self.clock = LidarClock()

    def add(self, pkt: PointPacket, arrival: float) -> Frame | None:
        # frames are cut on a fixed grid of the lidar's clock (every whole frame_ns), not from whichever
        # packet came first: a recording started halfway then replays into the very frames the live
        # service saw (only its first, partial frame differs)
        slot = pkt.timestamp_ns // self.frame_ns
        if self._start is None:
            self._start = slot
        out = None
        if slot != self._start:
            out = self._flush(arrival)
            self._start = slot
        if not pkt.crc_ok:
            self._bad += 1
        self._parts.append(pkt)
        self.clock.observe(arrival, pkt.timestamp_ns + pkt.interval_ns)
        return out

    def _flush(self, arrival: float) -> Frame | None:
        if not self._parts:
            return None
        self.clock.close_frame(arrival)
        xyz = np.concatenate([p.xyz for p in self._parts])
        tag = np.concatenate([p.tag for p in self._parts])
        ns = np.concatenate([p.timestamp_ns + np.linspace(0.0, p.interval_ns, len(p.xyz)) for p in self._parts])
        if self.drop_tagged:
            # rain, fog and dust (bits 2-3) and glued points (bits 0-1) at low confidence: out
            keep = ((tag & 0x03) < 2) & (((tag >> 2) & 0x03) < 2)
            xyz, tag, ns = xyz[keep], tag[keep], ns[keep]
        # the origin: no-return points arrive as zeros
        keep = np.any(xyz != 0.0, axis=1)
        ns = ns[keep]
        f = Frame(arrival, self._parts[0].timestamp_ns, xyz[keep], tag[keep], len(self._parts), self._bad,
                  ns, ns / 1e9 + self.clock.offset(arrival))
        self._parts, self._bad = [], 0
        return f


# ---- recording ------------------------------------------------------------------------------------
REC_MAGIC = b"CKLIVOX1\n"
REC_ROW = struct.Struct("<dI")


class Recorder:
    """Raw datagrams with their arrival time, for replaying a real session offline."""

    def __init__(self, path: str | Path) -> None:
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._fh = open(self.path, "wb")
        self._fh.write(REC_MAGIC)
        self._lock = threading.Lock()
        self.count = 0

    def write(self, t: float, data: bytes) -> None:
        with self._lock:
            self._fh.write(REC_ROW.pack(t, len(data)) + data)
            self.count += 1

    def close(self) -> None:
        with self._lock:
            self._fh.close()


def read_recording(path: str | Path):
    """Yields (t, datagram) from a Recorder file."""
    with open(path, "rb") as fh:
        if fh.read(len(REC_MAGIC)) != REC_MAGIC:
            raise ValueError(f"{path}: not a Livox recording")
        while True:
            head = fh.read(REC_ROW.size)
            if len(head) < REC_ROW.size:
                return
            t, n = REC_ROW.unpack(head)
            data = fh.read(n)
            if len(data) < n:
                return
            yield t, data


# ---- sources ----------------------------------------------------------------------------------------
class PreRoll:
    """The last `seconds` of raw datagrams. A recording started mid-stream gets them first, so that it
    also holds the packets of the frames the loop processes right after the start (17-10: without them
    a replay missed its first two frames: the frame being assembled had begun before the recording)."""

    def __init__(self, seconds: float = 0.5) -> None:
        self.seconds = seconds
        self._buf: deque = deque()

    def add(self, t: float, data: bytes) -> None:
        self._buf.append((t, data))
        while self._buf and t - self._buf[0][0] > self.seconds:
            self._buf.popleft()

    def write_into(self, rec: "Recorder") -> None:
        for t, data in self._buf:
            rec.write(t, data)


class UdpSource:
    """Listens on the host point port and assembles frames on its own thread."""

    simulated = False                    # what a session manifest says about its source (session.py)

    def __init__(self, bind_ip: str = "0.0.0.0", port: int = HOST_POINT_PORT, frame_seconds: float = 0.1,
                 recorder: Recorder | None = None, drop_tagged: bool = False) -> None:
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
        self.sock.bind((bind_ip, port))
        self.sock.settimeout(0.5)
        self.assembler = FrameAssembler(frame_seconds, drop_tagged)
        self.recorder = recorder
        self.preroll = PreRoll()
        self._latest: Frame | None = None
        self._lock = threading.Lock()
        self._stop = False
        self.packets = 0
        self.dropped = 0                 # frames replaced before latest() took them
        self.last_packet = 0.0
        self.sender: str | None = None
        self._write_failed = False
        self._thread = threading.Thread(target=self._run, daemon=True, name="livox-udp")
        self._thread.start()
        log.info("listening for Mid-360 points on %s:%d", bind_ip, port)

    def set_recorder(self, rec: Recorder | None) -> Recorder | None:
        """Start or stop writing the raw packets while the source runs; a new recorder first gets the
        pre-roll. Returns the recorder that was writing (the caller closes it, after this returns: the
        UDP thread no longer touches it)."""
        with self._lock:
            old, self.recorder = self.recorder, rec
            self._write_failed = False
            if rec is not None:
                self.preroll.write_into(rec)
        return old

    def _run(self) -> None:
        while not self._stop:
            try:
                data, addr = self.sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                break
            now = time.perf_counter()
            with self._lock:
                self.preroll.add(now, data)
                rec = self.recorder
                if rec is not None:
                    try:
                        rec.write(now, data)
                    except (OSError, ValueError) as e:   # a full disk, or a file closed under us: drop it
                        if not self._write_failed:
                            self._write_failed = True
                            log.warning("recording %s: %s (packets are no longer written)", rec.path, e)
            pkt = parse_point_packet(data)
            if pkt is None:
                continue
            self.packets += 1
            self.last_packet = now
            self.sender = addr[0]
            frame = self.assembler.add(pkt, now)
            if frame is not None:
                with self._lock:
                    if self._latest is not None:
                        self.dropped += 1
                    self._latest = frame

    def latest(self) -> Frame | None:
        with self._lock:
            f, self._latest = self._latest, None
            return f

    def close(self) -> None:
        self._stop = True
        try:
            self.sock.close()
        except OSError:
            pass
        rec = self.set_recorder(None)
        if rec:
            rec.close()


# ---- the IMU ----------------------------------------------------------------------------------------
IMU_DATA = 0x00
IMU_SAMPLE = struct.Struct("<6f")       # gyro x, y, z (rad/s), acc x, y, z (g)


def parse_imu_packet(data: bytes) -> tuple[int, np.ndarray, np.ndarray] | None:
    """One IMU datagram (port 56401): the point header with data_type 0 and one sample.
    (lidar time ns, gyro (3,), acc (3,)) or None."""
    if len(data) < POINT_HEADER.size + IMU_SAMPLE.size:
        return None
    head = POINT_HEADER.unpack_from(data)
    if head[6] != IMU_DATA:
        return None
    v = np.array(IMU_SAMPLE.unpack_from(data, POINT_HEADER.size), dtype=np.float64)
    return int(head[10]), v[:3], v[3:]


class Gravity:
    """Low-pass of the accelerometer: at rest it measures the reaction to gravity, which points up.
    `up()` is that direction in sensor coordinates, as a unit vector; None until enough samples came
    in or while the sensor shakes (the magnitude is then far from 1 g)."""

    def __init__(self, tau_samples: float = 200.0, min_samples: int = 50) -> None:
        self.alpha = 1.0 / tau_samples
        self.min_samples = min_samples
        self.acc: np.ndarray | None = None
        self.samples = 0

    def add(self, acc: np.ndarray) -> None:
        self.acc = acc.copy() if self.acc is None else self.acc + self.alpha * (acc - self.acc)
        self.samples += 1

    def up(self) -> np.ndarray | None:
        if self.acc is None or self.samples < self.min_samples:
            return None
        n = float(np.linalg.norm(self.acc))
        if not 0.8 <= n <= 1.2:
            return None
        return self.acc / n


class ImuSource:
    """Listens for the Mid-360's IMU (200 Hz on UDP 56401, when configure_imu asked for it) on its own
    thread. Optional: without IMU packets `gravity_sensor()` stays None and the floor fit takes its
    up direction from the mount preset."""

    def __init__(self, bind_ip: str = "0.0.0.0", port: int = HOST_IMU_PORT) -> None:
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((bind_ip, port))
        self.sock.settimeout(0.5)
        self.gravity = Gravity()
        self.samples = 0
        self.last_packet = 0.0
        self._lock = threading.Lock()
        self._stop = False
        self._thread = threading.Thread(target=self._run, daemon=True, name="livox-imu")
        self._thread.start()

    def _run(self) -> None:
        while not self._stop:
            try:
                data, _ = self.sock.recvfrom(512)
            except socket.timeout:
                continue
            except OSError:
                break
            imu = parse_imu_packet(data)
            if imu is None:
                continue
            with self._lock:
                self.gravity.add(imu[2])
                self.samples += 1
                self.last_packet = time.perf_counter()

    def gravity_sensor(self) -> np.ndarray | None:
        """Up (away from the floor) in sensor coordinates, or None."""
        with self._lock:
            return self.gravity.up()

    def alive(self, now: float | None = None) -> bool:
        now = time.perf_counter() if now is None else now
        return self.last_packet > 0 and now - self.last_packet <= 1.0

    def close(self) -> None:
        self._stop = True
        try:
            self.sock.close()
        except OSError:
            pass


class ReplaySource:
    """A Recorder file played back in real time (or `speed` times as fast), read as it plays: a
    minute of Mid-360 is some 170 MB."""

    simulated = False                    # real packets, played again

    def __init__(self, path: str | Path, speed: float = 1.0, loop: bool = True, frame_seconds: float = 0.1,
                 drop_tagged: bool = False) -> None:
        self.path, self.speed, self.loop = Path(path), speed, loop
        self.frame_seconds, self.drop_tagged = frame_seconds, drop_tagged
        self.packets = 0
        self.last_packet = 0.0
        self.sender = f"replay {self.path.name}"
        self._restart()
        if self._next is None:
            raise ValueError(f"{path}: no packets")
        log.info("replaying %s (%.0f MB)", self.path.name, self.path.stat().st_size / 1e6)

    def _restart(self) -> None:
        if getattr(self, "_rows", None) is not None:
            self._rows.close()
        self.assembler = FrameAssembler(self.frame_seconds, self.drop_tagged)
        self._rows = read_recording(self.path)
        self._next = next(self._rows, None)
        self._t0_rec = self._next[0] if self._next else 0.0
        self._t0 = time.perf_counter()

    def latest(self) -> Frame | None:
        now = time.perf_counter()
        horizon = self._t0_rec + (now - self._t0) * self.speed
        frame = None
        while self._next is not None and self._next[0] <= horizon:
            pkt = parse_point_packet(self._next[1])
            self._next = next(self._rows, None)
            if pkt is None:
                continue
            self.packets += 1
            self.last_packet = now
            f = self.assembler.add(pkt, now)
            if f is not None:
                frame = f
        if self._next is None and self.loop:
            self._restart()
        return frame

    def close(self) -> None:
        self._rows.close()
