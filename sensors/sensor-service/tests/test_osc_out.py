from collectionkit_sensors.osc_out import MID360_COALESCE, OscOut


class Wire:
    def __init__(self):
        self.got = []

    def send_message(self, addr, args):
        self.got.append((addr, list(args)))


def test_without_merging_events_pass_and_streams_are_throttled():
    w = Wire()
    out = OscOut("127.0.0.1", 9, rate=10.0, clients=[w])
    out.send([("/hand/0/cursor", [0.1, 0.2]), ("/intent/grab", [1, 0])], now=1.00)
    out.send([("/hand/0/cursor", [0.2, 0.2]), ("/intent/drag", [0.01, 0, 0.01, 0, 0])], now=1.02)
    out.send([("/hand/0/cursor", [0.3, 0.2])], now=1.10)
    assert [a for a, _ in w.got] == ["/hand/0/cursor", "/intent/grab", "/intent/drag", "/hand/0/cursor"]


def test_a_pan_is_summed_and_nothing_of_it_is_lost():
    w, seen = Wire(), []
    out = OscOut("127.0.0.1", 9, rate=30.0, coalesce=MID360_COALESCE, clients=[w], sink=lambda t, a, x: seen.append((t, a, x)))
    out.send([("/intent/grab", [1, 0])], now=0.0)
    t, total = 0.0, 0.0
    for i in range(30):                                  # camera 30 Hz + lidar 10 Hz, polled every 5 ms
        t = 0.005 * i
        du = 0.004 if i % 3 else 0.002
        total += du
        out.send([("/intent/drag", [du, 0.0, total, 0.0, 0]), ("/hand/0/cursor", [0.5 + total, 0.5])], now=t)
        out.flush(t)
    out.send([("/intent/grab", [0, 0])], now=t + 0.001)  # the release flushes what was pending first
    drags = [x for a, x in w.got if a == "/intent/drag"]
    assert abs(sum(d[0] for d in drags) - total) < 1e-9 and abs(drags[-1][2] - total) < 1e-9
    assert len(drags) <= 6                               # ~30 Hz instead of one per input
    assert w.got[-1] == ("/intent/grab", [0, 0]) and w.got[-2][0] in ("/intent/drag", "/hand/0/cursor")
    assert [(a, x) for _, a, x in seen] == w.got         # the sink saw exactly what went out


def test_merging_is_decided_by_the_time_passed_in():
    def run():
        w = Wire()
        out = OscOut("127.0.0.1", 9, rate=30.0, coalesce=MID360_COALESCE, clients=[w])
        for i in range(50):
            out.send([("/intent/zoom", [1.0 + 0.01 * i, 0.5, 0.5]), ("/intent/dwell", [i / 50])], now=0.007 * i)
            out.flush(0.007 * i)
        return w.got
    a, b = run(), run()
    assert a == b and a[-1][0] in ("/intent/zoom", "/intent/dwell")
