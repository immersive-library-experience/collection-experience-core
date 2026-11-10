import struct

import pytest

from collectionkit_sensors.ld2450 import FRAME_LEN, HEADER, TAIL, FrameSplitter, parse_frame


def _enc(v: int) -> int:
    """Encode a signed mm/cm value the LD2450 way: bit 15 set = positive."""
    return (0x8000 | v) if v >= 0 else -v


def make_frame(targets):
    body = b""
    for x, y, s, r in targets:
        body += struct.pack("<HHHH", _enc(x), _enc(y), _enc(s), r)
    body += b"\x00" * (8 * (3 - len(targets)))
    return HEADER + body + TAIL


def test_parse_positive_and_negative():
    fr = make_frame([(-500, 1500, 20, 360), (250, 3000, -10, 200)])
    assert len(fr) == FRAME_LEN
    t = parse_frame(fr)
    assert len(t) == 3 and t[2] is None          # positional slots, empty slot = None
    assert t[0].x == pytest.approx(-0.5)
    assert t[0].y == pytest.approx(1.5)
    assert t[0].speed == pytest.approx(0.20)
    assert t[0].resolution == 360
    assert t[1].x == pytest.approx(0.25)
    assert t[1].speed == pytest.approx(-0.10)


def test_empty_slots_are_none():
    assert parse_frame(make_frame([])) == [None, None, None]


def test_bad_frame_raises():
    with pytest.raises(ValueError):
        parse_frame(b"\x00" * FRAME_LEN)


def test_splitter_resyncs_across_chunks_and_garbage():
    fr1 = make_frame([(100, 1000, 0, 100)])
    fr2 = make_frame([(-100, 2000, 5, 100)])
    stream = b"\x11\x22" + fr1 + b"\xaa\xff\x03\x00garbage" + fr2
    sp = FrameSplitter()
    frames = []
    for i in range(0, len(stream), 7):          # feed in odd-sized chunks
        frames += sp.feed(stream[i:i + 7])
    assert frames == [fr1, fr2]
    assert parse_frame(frames[1])[0].x == pytest.approx(-0.1)


def test_command_frames_match_hilink_protocol():
    from collectionkit_sensors.ld2450 import (CMD_ENABLE_CONF, CMD_END_CONF, CMD_QUERY_TARGET_MODE,
                                              CMD_SINGLE_TARGET, build_command, parse_ack)
    assert build_command(CMD_ENABLE_CONF, bytes([1, 0])).hex() == "fdfcfbfa0400ff000100" + "04030201"
    assert build_command(CMD_SINGLE_TARGET).hex() == "fdfcfbfa0200" + "8000" + "04030201"
    assert build_command(CMD_END_CONF).hex() == "fdfcfbfa0200" + "fe00" + "04030201"
    # ACK: header, len, cmd|0x0100, status 0, payload, footer  (query mode → 2 = multi)
    ack = bytes.fromhex("aaff0300" + "00" * 26 + "fdfcfbfa060091010000020004030201")
    assert parse_ack(ack, CMD_QUERY_TARGET_MODE) == bytes([2, 0])
    bad = bytes.fromhex("fdfcfbfa060091010100020004030201")          # status 1 = failure
    assert parse_ack(bad, CMD_QUERY_TARGET_MODE) is None


def test_polar_smoother_damps_bearing_more_than_range():
    import math
    from collectionkit_sensors.ld2450 import Target
    from collectionkit_sensors.radar_filter import PolarSmoother
    sm = PolarSmoother()
    rng, t = 2.0, 0.0
    outs = []
    for k in range(60):                        # bearing jitters ±5°, range constant
        b = math.radians(5.0 if k % 2 else -5.0)
        tg = Target(rng * math.sin(b), rng * math.cos(b), 0.0, 300)
        outs.append(sm.apply([tg, None, None], t)[0])
        t += 0.1
    brg = [math.degrees(math.atan2(o.x, o.y)) for o in outs[20:]]
    rngs = [math.hypot(o.x, o.y) for o in outs[20:]]
    assert max(brg) - min(brg) < 4.0           # raw swing is 10°, smoothed well under half
    assert abs(sum(rngs) / len(rngs) - rng) < 0.02
