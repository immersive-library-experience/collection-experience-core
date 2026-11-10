import socket
import struct
import threading
import time
import zlib

import numpy as np
import pytest

from collectionkit_sensors import livox
from collectionkit_sensors.livox import (CARTESIAN_HIGH, CARTESIAN_LOW, CMD_DISCOVERY, CMD_PARAM_CONFIG, SPHERICAL,
                                         FrameAssembler, Recorder, ReplaySource, UdpSource, build_command,
                                         build_point_packet, crc16_ccitt_false, host_ipcfg, packets_for,
                                         param_payload, parse_command, parse_discovery, parse_point_packet)


def test_the_two_checksums_are_the_standard_ones():
    # check values of the catalogue: CRC-16/CCITT-FALSE and CRC-32 (ISO-HDLC, what zlib computes)
    assert crc16_ccitt_false(b"123456789") == 0x29B1
    assert zlib.crc32(b"123456789") & 0xFFFFFFFF == 0xCBF43926


def test_point_packet_round_trip_in_millimetres():
    xyz = np.array([[1.234, -0.5, 2.0], [0.001, 0.0, -3.25]])
    data = build_point_packet(xyz, 123_456_789, udp_cnt=7)
    assert len(data) == 36 + 2 * 14
    p = parse_point_packet(data)
    assert p is not None and p.crc_ok and p.udp_cnt == 7 and p.timestamp_ns == 123_456_789
    assert np.allclose(p.xyz, xyz, atol=1e-6)
    assert p.data_type == CARTESIAN_HIGH and list(p.reflectivity) == [60, 60] and list(p.tag) == [0, 0]


def test_low_precision_packets_are_centimetres():
    xyz = np.array([[1.23, -0.5, 2.0]])
    p = parse_point_packet(build_point_packet(xyz, 0, data_type=CARTESIAN_LOW))
    assert p.data_type == CARTESIAN_LOW and np.allclose(p.xyz, xyz, atol=1e-6)


def test_spherical_points_become_cartesian():
    pts = np.zeros(2, dtype=livox.POINT_DTYPES[SPHERICAL])
    pts["depth"] = [2000, 1000]
    pts["theta"] = [9000, 0]          # zenith 90 degrees (level), 0 (straight up)
    pts["phi"] = [9000, 0]            # azimuth 90 degrees: along +y
    body = struct.pack("<Q", 5) + pts.tobytes()
    head = struct.pack("<BHHHHBBB12sI", 0, 36 + len(pts.tobytes()), 0, 2, 0, 0, SPHERICAL, 0, b"\0" * 12,
                       zlib.crc32(body) & 0xFFFFFFFF)
    p = parse_point_packet(head + body)
    assert p.crc_ok and np.allclose(p.xyz, [[0.0, 2.0, 0.0], [0.0, 0.0, 1.0]], atol=1e-5)


def test_a_damaged_packet_is_marked_and_a_short_one_refused():
    data = bytearray(build_point_packet(np.array([[1.0, 2.0, 3.0]]), 42))
    data[40] ^= 0x01
    assert parse_point_packet(bytes(data)).crc_ok is False
    assert parse_point_packet(bytes(data[:40])) is None
    assert parse_point_packet(b"\x00" * 10) is None
    bad_type = bytearray(build_point_packet(np.array([[1.0, 2.0, 3.0]]), 42))
    bad_type[10] = 0x7F
    assert parse_point_packet(bytes(bad_type)) is None


def test_a_crc_field_of_zero_is_not_filled_in_not_wrong():
    # the real Mid-360 (14-10-2026) leaves crc32 at 0 in every point packet
    data = bytearray(build_point_packet(np.array([[1.0, 2.0, 3.0]]), 42))
    data[24:28] = b"\0\0\0\0"
    p = parse_point_packet(bytes(data))
    assert p.crc_ok and np.allclose(p.xyz, [[1.0, 2.0, 3.0]], atol=1e-3)


def test_command_round_trip_and_crc():
    payload = param_payload([(livox.KEY_POINT_HOST_IPCFG, host_ipcfg("192.168.1.50")),
                             (livox.KEY_WORK_MODE, bytes([livox.WORK_SAMPLING]))])
    data = build_command(513, CMD_PARAM_CONFIG, payload)
    assert data[0] == 0xAA and struct.unpack_from("<H", data, 2)[0] == len(data) == 24 + len(payload)
    c = parse_command(data)
    assert c.crc_ok and c.seq == 513 and c.cmd_id == CMD_PARAM_CONFIG and not c.ack and not c.from_lidar
    assert c.payload == payload
    damaged = bytearray(data)
    damaged[30] ^= 0x10
    assert parse_command(bytes(damaged)).crc_ok is False
    assert parse_command(b"\x55" + data[1:]) is None


def test_the_host_address_value_and_the_parameter_layout():
    assert host_ipcfg("192.168.1.50", 56301, 56300) == bytes([192, 168, 1, 50]) + struct.pack("<HH", 56301, 56300)
    p = param_payload([(0x0006, b"\x01\x02"), (0x001A, b"\x01")])
    assert p == struct.pack("<HH", 2, 0) + struct.pack("<HH", 6, 2) + b"\x01\x02" + struct.pack("<HH", 0x1A, 1) + b"\x01"


def test_a_discovery_answer_names_the_lidar():
    serial = b"47MDL9K0010022".ljust(16, b"\0")
    payload = bytes([0, 9]) + serial + bytes([192, 168, 1, 112]) + struct.pack("<H", 56100)
    found = parse_discovery(parse_command(build_command(1, CMD_DISCOVERY, payload, ack=True, from_lidar=True)))
    assert found.ip == "192.168.1.112" and found.serial == "47MDL9K0010022" and found.dev_type == 9
    assert parse_discovery(parse_command(build_command(1, CMD_DISCOVERY, payload))) is None   # a request, no answer


def frame_points(n: int, seed: int = 0) -> np.ndarray:
    rng = np.random.default_rng(seed)
    return np.round(rng.uniform(-5, 5, (n, 3)), 3)


def test_frames_are_time_slices_on_the_lidar_clock():
    asm = FrameAssembler(0.1)
    a, b = frame_points(300, 1), frame_points(200, 2)
    a[5] = 0.0                                     # a point without a return: zeros, dropped
    out = [asm.add(parse_point_packet(d), 1.0) for d in packets_for(a, 0)]
    assert all(f is None for f in out)
    out = [asm.add(parse_point_packet(d), 1.1) for d in packets_for(b, 100_000_000)]
    frames = [f for f in out if f is not None]
    assert len(frames) == 1 and len(frames[0].xyz) == 299 and frames[0].packets == 4 and frames[0].bad_crc == 0
    assert frames[0].t == 1.1 and frames[0].timestamp_ns == 0


def test_tagged_points_stay_unless_asked():
    data = bytearray(build_point_packet(np.array([[1.0, 0, 0], [2.0, 0, 0]]), 0))
    data[36 + 14 + 13] = 0x0A                      # second point's tag: rain/fog/dust 2, glue 2
    body = bytes(data[28:])
    data[24:28] = struct.pack("<I", zlib.crc32(body) & 0xFFFFFFFF)
    for drop, n in ((False, 2), (True, 1)):
        asm = FrameAssembler(0.1, drop_tagged=drop)
        asm.add(parse_point_packet(bytes(data)), 0.0)
        f = asm.add(parse_point_packet(build_point_packet(np.array([[3.0, 0, 0]]), 200_000_000)), 0.2)
        assert len(f.xyz) == n


def test_a_recording_plays_back(tmp_path):
    rec = Recorder(tmp_path / "mid360_test.cklivox")
    t = 100.0
    for k in range(4):
        for d in packets_for(frame_points(192, k), k * 100_000_000):
            rec.write(t, d)
            t += 0.0005
        t += 0.1
    rec.close()
    src = ReplaySource(rec.path, speed=1000.0, loop=False)
    frames, end = [], time.perf_counter() + 2.0
    while len(frames) < 3 and time.perf_counter() < end:
        f = src.latest()
        if f is not None:
            frames.append(f)
        time.sleep(0.001)
    src.close()
    assert len(frames) >= 1 and all(len(f.xyz) == 192 for f in frames) and src.packets >= 6
    with pytest.raises(ValueError):
        (tmp_path / "x.cklivox").write_bytes(b"something else")
        ReplaySource(tmp_path / "x.cklivox")


def test_the_receiver_assembles_frames_from_udp():
    src = UdpSource("127.0.0.1", 0, 0.1)
    port = src.sock.getsockname()[1]
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        for k in range(3):
            for d in packets_for(frame_points(96 * 3, k), k * 100_000_000):
                tx.sendto(d, ("127.0.0.1", port))
        f, end = None, time.perf_counter() + 2.0
        while f is None and time.perf_counter() < end:
            f = src.latest()
            time.sleep(0.01)
        assert f is not None and len(f.xyz) == 288 and src.sender == "127.0.0.1" and src.packets >= 7
    finally:
        tx.close()
        src.close()


def test_configure_talks_to_a_lidar():
    lidar = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        lidar.bind(("127.0.0.1", livox.LIDAR_CMD_PORT))
    except OSError:
        lidar.close()
        pytest.skip("port 56100 is in use here")
    got = {}

    def serve():
        lidar.settimeout(2.0)
        try:
            data, addr = lidar.recvfrom(2048)
        except socket.timeout:
            return
        c = parse_command(data)
        got["cmd"] = c
        lidar.sendto(build_command(c.seq, CMD_PARAM_CONFIG, bytes([0, 0, 0]), ack=True, from_lidar=True), addr)
    th = threading.Thread(target=serve)
    th.start()
    try:
        assert livox.configure("127.0.0.1", "127.0.0.1", 56301, timeout=2.0)
    finally:
        th.join()
        lidar.close()
    c = got["cmd"]
    assert c.crc_ok and c.cmd_id == CMD_PARAM_CONFIG
    n = struct.unpack_from("<H", c.payload, 0)[0]
    items, off = {}, 4
    for _ in range(n):
        key, ln = struct.unpack_from("<HH", c.payload, off)
        items[key] = c.payload[off + 4:off + 4 + ln]
        off += 4 + ln
    assert items[livox.KEY_POINT_HOST_IPCFG] == host_ipcfg("127.0.0.1", 56301)
    assert items[livox.KEY_PCL_DATA_TYPE] == bytes([CARTESIAN_HIGH]) and items[livox.KEY_WORK_MODE] == bytes([livox.WORK_SAMPLING])


# ---- times per point, the recorder switch, the IMU (design camera + lidar §3.5, handover §3.1) -------
def _stream(n_frames: int, offset: float, rng: np.random.Generator, start_ns: int = 5_000_000_000):
    """Packets of a still scene with their arrival times: lidar time + offset + a late-only delay."""
    out = []
    for f in range(n_frames):
        t_ns = start_ns + f * 100_000_000
        for i, pkt in enumerate(packets_for(np.full((960, 3), 2.0), t_ns, 100_000_000, 96)):
            ts = struct.unpack_from("<Q", pkt, 28)[0]
            late = rng.exponential(0.0015) if rng.random() < 0.9 else rng.uniform(0.0, 0.02)
            out.append((ts / 1e9 + offset + 0.0001 + late, pkt))
    return out


def test_every_point_gets_its_time_on_the_pc_clock():
    rng = np.random.default_rng(3)
    asm = FrameAssembler()
    frames = []
    for arrival, data in _stream(40, 123.0, rng):
        f = asm.add(parse_point_packet(data), arrival)
        if f is not None:
            frames.append(f)
    last = frames[-1]
    assert last.times is not None and len(last.times) == len(last.xyz) == len(last.ns)
    true = last.ns / 1e9 + 123.0
    assert np.max(np.abs(last.times - true)) < 0.002          # late arrivals do not pull the line late
    assert np.all(np.diff(last.ns) >= 0) and last.times[-1] - last.times[0] > 0.08


def test_the_clock_starts_again_when_the_lidar_restarts():
    rng = np.random.default_rng(4)
    asm = FrameAssembler()
    frames = []
    rows = _stream(20, 50.0, rng) + _stream(20, 50.0 + 30.0, rng, start_ns=1_000_000_000)   # rebooted: time from 1 s
    for arrival, data in sorted(rows, key=lambda r: r[0]):
        f = asm.add(parse_point_packet(data), arrival)
        if f is not None:
            frames.append(f)
    last = frames[-1]
    assert np.max(np.abs(last.times - (last.ns / 1e9 + 80.0))) < 0.002


def test_the_recorder_can_be_switched_while_the_source_runs(tmp_path):
    src = UdpSource("127.0.0.1", 0)
    port = src.sock.getsockname()[1]
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        rec = Recorder(tmp_path / "a.cklivox")
        assert src.set_recorder(rec) is None
        for pkt in packets_for(np.full((300, 3), 1.0), 0):
            tx.sendto(pkt, ("127.0.0.1", port))
        deadline = time.time() + 2.0
        while rec.count < 4 and time.time() < deadline:
            time.sleep(0.01)
        assert src.set_recorder(None) is rec
        rec.close()                                    # closed after the switch: the UDP thread keeps going
        for pkt in packets_for(np.full((300, 3), 1.0), 200_000_000):
            tx.sendto(pkt, ("127.0.0.1", port))
        deadline = time.time() + 2.0
        while src.packets < 8 and time.time() < deadline:
            time.sleep(0.01)
        assert rec.count == 4 and src.packets == 8 and src._thread.is_alive()
    finally:
        tx.close()
        src.close()


def test_imu_packets_and_the_up_direction():
    up_true = np.array([0.0, 0.6, 0.8])
    g = livox.Gravity(tau_samples=20.0, min_samples=10)
    rng = np.random.default_rng(5)
    for i in range(200):
        acc = up_true + rng.normal(0.0, 0.02, 3)
        head = struct.pack("<BHHHHBBB12sIQ", 0, 60, 0, 1, i, 0, livox.IMU_DATA, 0, b"\0" * 12, 0, 1000 + i)
        ts, gyro, a = livox.parse_imu_packet(head + struct.pack("<6f", 0.0, 0.0, 0.01, *acc))
        assert ts == 1000 + i and gyro[2] == pytest.approx(0.01)
        g.add(a)
    assert np.allclose(g.up(), up_true, atol=0.02)
    assert livox.parse_imu_packet(build_point_packet(np.array([[1.0, 2.0, 3.0]]), 1)) is None   # a point packet
    shaking = livox.Gravity(tau_samples=1.0, min_samples=1)
    shaking.add(np.array([0.0, 0.0, 2.5]))
    assert shaking.up() is None
