"""Record a simulated session (lidar packets + camera keypoints), replay it twice: the same OSC and the
same trace, byte for byte (design camera + lidar §2.5, §4.2). And the report per take."""
import json
import struct

import numpy as np
import pytest

from collectionkit_sensors import livox
from collectionkit_sensors.calibration import camera_matrix, look_at, mount_hash
from collectionkit_sensors.camera_arms import CamObs, CamPerson, Joint
from collectionkit_sensors.mid360_service import Mid360Service, parse_config, replay_factory
from collectionkit_sensors.mid360_sim import Scenario, SimMid360
from collectionkit_sensors.osc_out import MID360_COALESCE, OscOut
from collectionkit_sensors.radar_service import Telemetry
from collectionkit_sensors.session import SCRIPTS, evaluate, read_takes, replay_session, write_report

from test_fusion3d import joints_of
from test_mid360_service import DESK


class PacketSource:
    """The simulator through real packets: points -> 96-point datagrams on a lidar clock -> arrival
    times on the loop clock -> livox.FrameAssembler, like UdpSource (and recordable like it)."""

    simulated = True

    def __init__(self, sim, offset: float = -100.0):          # lidar clock = loop clock + 100 s
        self.sim, self.offset = sim, offset
        self.asm = livox.FrameAssembler()
        self.rec = None
        self.preroll = livox.PreRoll()
        self.ready = None
        self.packets, self.last_packet, self.sender, self.dropped = 0, 0.0, "sim-packets", 0

    def set_recorder(self, rec):
        old, self.rec = self.rec, rec
        if rec is not None:
            self.preroll.write_into(rec)
        return old

    def produce(self, t: float) -> None:
        xyz = self.sim.frame(t)
        t_ns = int(round((t - self.offset) * 1e9))
        for i, pkt in enumerate(livox.packets_for(xyz, t_ns)):
            ts = struct.unpack_from("<Q", pkt, 28)[0]
            arrival = ts / 1e9 + self.offset + 0.0004 + 0.0001 * (i % 3)
            self.preroll.add(arrival, pkt)
            if self.rec is not None:
                self.rec.write(arrival, pkt)
            f = self.asm.add(livox.parse_point_packet(pkt), arrival)
            self.packets += 1
            self.last_packet = arrival
            if f is not None:
                self.ready = f

    def latest(self):
        f, self.ready = self.ready, None
        return f

    def close(self):
        pass


def desk_config():
    cfg = parse_config(json.loads(json.dumps(DESK)))
    K = camera_matrix(1920, 1080, 70.0)
    proj = look_at(K, (0.35, 0.05, 2.35), (0.0, 2.0, 1.1))
    proj.mount_hash = mount_hash(cfg.mount)
    cfg.projection = proj
    cfg.raw["projection"] = proj.to_dict()
    cfg.camera.latency_s = 0.05
    return cfg, proj


def record(tmp_path):
    """A recorded simulated desk session in tmp_path/mid360_sessie_test, returns (folder, service).
    Keep the name and the signature: the offline labeller's contract test (in the model lab's repository)
    calls it to check that it reads what this service writes."""
    cfg, proj = desk_config()
    sim = SimMid360(cfg.mount, cfg.screen, None, rays=20000, seed=3)
    src = PacketSource(sim)
    osc = OscOut("127.0.0.1", [], 30.0, coalesce=MID360_COALESCE, clients=[])
    svc = Mid360Service(cfg, src, "test", osc=osc, telemetry=Telemetry("", "mid360"))
    folder = tmp_path / "mid360_sessie_test"
    t, k, cam_seq = 0.0, 0, 0
    svc.post(lambda now: svc.record_start(now, "test", folder))
    rng = np.random.default_rng(2)
    takes = [("sta-op", 0.0, 3.5), ("pan-links", 4.5, 7.5), ("pan-rechts", 7.5, 10.5)]   # browse-seated: left, then right
    sim_started = False
    while t < 11.0:
        for label, t0, t1 in takes:
            if abs(t - t0) < 1e-9:
                svc.post(lambda now, l=label: svc.take_event(now, "start", {"label": l, "script": "test", "index": 0}))
            if abs(t - t1) < 1e-9:
                svc.post(lambda now: svc.take_event(now, "end", {}))
        if t >= 3.5 and not sim_started:
            sim.play(Scenario.load("browse-seated"))
            sim_started = True
        if k % 10 == 0:
            src.produce(t)
        svc.step(t)
        if k % 3 == 1 and sim.persons:                       # a camera at ~33 Hz, 50 ms behind
            person = sim.persons[0]
            truth = joints_of(person)
            px, _ = proj.project(np.array(list(truth.values())))
            joints = {n: Joint(float(x + rng.normal(0, 1.0)), float(y + rng.normal(0, 1.0)), 0.9) for n, (x, y) in zip(truth, px)}
            cam_seq += 1
            obs = CamObs(t + 0.004, t + 0.004 - 0.05, cam_seq, 1920, 1080,
                         [CamPerson(joints, 0.9, (px[:, 0].min(), px[:, 1].min(), px[:, 0].max(), px[:, 1].max()))], None, 21.0, "fake")
            svc.step(t + 0.004, obs)
        k += 1
        t = round(k * 0.01, 6)
    svc.post(svc.record_stop)
    svc.step(t)
    return folder, svc


def test_a_recorded_session_replays_the_same_twice(tmp_path):
    folder, live = record(tmp_path)
    for name in ("manifest.json", "lidar.cklivox", "inputs.jsonl", "camera.jsonl", "trace.jsonl", "osc.jsonl", "labels.jsonl"):
        assert (folder / name).exists(), name
    a = replay_session(folder, replay_factory)
    b = replay_session(folder, replay_factory)
    assert a.osc == b.osc and a.trace == b.trace
    assert len(a.trace) > 200 and any(r["kind"] == "camera" for r in a.trace)
    assert any(r["mode"] == "fused" for r in a.trace)                   # the camera drove the cursor
    grabs = [x[0] for _, addr, x in a.osc if addr == "/intent/grab"]
    assert 1 in grabs                                                   # and the push still came from the lidar


def test_the_lidar_can_drive_while_the_camera_runs_alongside(tmp_path):
    """fusion.drive "lidar" (A/B, 19-10): the camera and the fusion keep running and are traced, the lidar drives."""
    folder, live = record(tmp_path)
    m = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
    assert m["config"]["fusion"]["drive"] == "camera"
    a = replay_session(folder, replay_factory, config_override={"fusion": {"drive": "lidar"}})
    assert any(r["kind"] == "camera" for r in a.trace)
    assert not any(r["mode"] == "fused" for r in a.trace) and any(r["mode"] == "lidar" for r in a.trace)
    with pytest.raises(RuntimeError):                                   # not during a recording
        live.post(lambda now: live.record_start(now, "x", tmp_path / "x"))
        live.step(99.0)
        live.set_drive(99.0, "lidar")
    live.post(live.record_stop)
    live.step(99.1)
    assert live.set_drive(99.2, "lidar") == {"drive": "lidar"} and live._current_config()["fusion"]["drive"] == "lidar"
    with pytest.raises(ValueError):
        live.set_drive(99.3, "radar")
    with pytest.raises(ValueError):
        parse_config({"fusion": {"drive": "radar"}})


def test_a_replay_can_try_another_camera_latency(tmp_path):
    folder, _ = record(tmp_path)
    seen = []

    def factory(*a, **kw):
        svc = replay_factory(*a, **kw)
        inner = svc.step

        def step(now, cam_obs=None):
            if cam_obs is not None:
                seen.append(round(cam_obs.t_read - cam_obs.t, 6))
            return inner(now, cam_obs)
        svc.step = step
        return svc

    for lag in (0.0, 0.15):
        seen.clear()
        replay_session(folder, factory, config_override={"camera": {"latencyS": lag}})
        assert seen and set(seen) == {lag}


def test_both_cursors_are_there_to_watch_whoever_drives(tmp_path):
    """Titus 19-10: the lidar's and the camera's cursor live side by side, for any fusion.drive."""
    folder, live = record(tmp_path)
    for drive in ("camera", "lidar"):
        seen = {"lidar": 0, "camera": 0}

        def factory(*a, **kw):
            svc = replay_factory(*a, **kw)
            inner = svc.step

            def step(now, cam_obs=None):
                out = inner(now, cam_obs)
                for src in seen:
                    k = svc.shadows[src].snapshot(now)
                    if k is not None:
                        assert 0.0 <= k["uv"][0] <= 1.0 and 0.0 <= k["uv"][1] <= 1.0
                        seen[src] += 1
                return out
            svc.step = step
            return svc

        res = replay_session(folder, factory, config_override={"fusion": {"drive": drive}})
        assert seen["lidar"] > 50 and seen["camera"] > 50, (drive, seen)
        assert any(r["mode"] == "fused" for r in res.trace) == (drive == "camera")
    st = live.state()["cursors"]
    assert set(st) == {"driver", "lidar", "camera", "s3", "touch", "prev"} and st["s3"] is None and st["prev"] is None


def test_the_report_per_take(tmp_path):
    folder, _ = record(tmp_path)
    takes = read_takes(folder / "labels.jsonl")
    assert [t.label for t in takes] == ["sta-op", "pan-links", "pan-rechts"]
    rep = evaluate(folder, replay_session(folder, replay_factory))
    assert rep.mode == "fused" and len(rep.takes) == 3
    pan = [r for r in rep.takes if r.label.startswith("pan")]
    assert all(r.ok and r.sign_ok and r.grabs == 1 for r in pan), [(r.label, r.reason) for r in pan]
    md = write_report(folder, rep).read_text(encoding="utf-8")
    assert "| take | label |" in md and "pannen:" in md


def test_a_thinned_replay_is_deterministic_too(tmp_path):
    """The recording keeps every point; a replay with thin.keep thins each frame the same way twice."""
    folder, _ = record(tmp_path)
    a = replay_session(folder, replay_factory, config_override={"thin": {"keep": 0.4}})
    b = replay_session(folder, replay_factory, config_override={"thin": {"keep": 0.4}})
    full = replay_session(folder, replay_factory)
    assert a.osc == b.osc and a.trace == b.trace
    assert a.trace != full.trace
    fg = {"thin": {"keep": 0.4, "where": "foreground"}}
    c = replay_session(folder, replay_factory, config_override=fg)
    d = replay_session(folder, replay_factory, config_override=fg)
    assert c.trace == d.trace and c.trace != a.trace


def record_seated(tmp_path):
    """A recording that starts while someone already sits at the desk (the service has run 8 s and learnt
    the room around them), with a take 'leeg' at 12 s that is still running when the recording stops at
    16 s; returns the folder tmp_path/mid360_sessie_zit. Keep the name and the signature: the offline
    labeller's contract test (in the model lab's repository) replays it, as it does record()."""
    cfg, _ = desk_config()
    sim = SimMid360(cfg.mount, cfg.screen, None, rays=20000, seed=4)
    src = PacketSource(sim)
    svc = Mid360Service(cfg, src, "test", osc=OscOut("127.0.0.1", [], 30.0, coalesce=MID360_COALESCE, clients=[]),
                        telemetry=Telemetry("", "mid360"))
    folder = tmp_path / "mid360_sessie_zit"
    sim.play(Scenario.load("browse-seated"))
    t, k = 0.0, 0
    while t < 16.0:
        if abs(t - 8.0) < 1e-9:
            svc.post(lambda now: svc.record_start(now, "test", folder))
        if abs(t - 12.0) < 1e-9:
            svc.post(lambda now: svc.take_event(now, "start", {"label": "leeg", "script": "test", "index": 0}))
        if k % 10 == 0:
            src.produce(t)
        svc.step(t)
        k += 1
        t = round(k * 0.01, 6)
    svc.post(svc.record_stop)
    svc.step(t)
    return folder


def test_a_recording_starts_from_the_room_the_service_had_learnt(tmp_path):
    """The replay of record_seated starts from background.npz, repeats the reset of 'leeg', and writes
    exactly the trace the service wrote live. Without background.npz it learns that person into the
    room and sees nobody until 'leeg'."""
    folder = record_seated(tmp_path)
    assert (folder / "background.npz").exists()
    manifest = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
    assert manifest["source"] == {"sender": "sim-packets", "simulated": True}
    live = [json.loads(line) for line in (folder / "trace.jsonl").read_text(encoding="utf-8").splitlines()]
    a = replay_session(folder, replay_factory)
    assert [json.loads(json.dumps(r)) for r in a.trace] == live
    assert sum(r["height"] is not None for r in live if r["kind"] == "lidar") >= 10
    (folder / "background.npz").unlink()
    b = replay_session(folder, replay_factory)
    before_leeg = [r for r in b.trace if r["kind"] == "lidar" and r["tProc"] < 12.0]
    assert before_leeg and all(r["height"] is None for r in before_leeg)


def test_the_room_rules_switch_off_while_the_room_holds_someone():
    """The room rules (pointcloud.ROOM_SCORE) assume a room learnt empty: on after a warm-up on an empty desk, off while
    the room as it was learnt holds someone at head height in front of the screens (Mid360Service._gate_count), checked
    every GATE_CHECK_S. Something the rules took in since (a board at a pillar, street simulator) does not count: it
    switched them off for good, and its leftovers then kept a phantom alive (v3 review 26-10)."""
    from collectionkit_sensors.mid360_service import ROOM_BOX_Y, ROOM_BOX_Z, ROOM_SUSPECT
    cfg, _ = desk_config()
    sim = SimMid360(cfg.mount, cfg.screen, None, rays=20000, seed=4)
    src = PacketSource(sim)
    svc = Mid360Service(cfg, src, "test", osc=OscOut("127.0.0.1", [], 30.0, coalesce=MID360_COALESCE, clients=[]),
                        telemetry=Telemetry("", "mid360"))
    clock = {"t": 0.0, "k": 0}

    def run(until):
        while clock["t"] < until:
            if clock["k"] % 10 == 0:
                src.produce(clock["t"])
            svc.step(clock["t"])
            clock["k"] += 1
            clock["t"] = round(clock["k"] * 0.01, 6)

    run(5.0)
    assert svc.pipeline.tracker.room_gate
    bg = svc.pipeline.background
    sc = cfg.screen
    lo = bg._index(np.array([[sc.x0, ROOM_BOX_Y[0] + 0.2, ROOM_BOX_Z[0] + 0.1]]))[0]
    bg.occ[lo[0]:lo[0] + 3, lo[1]:lo[1] + 3, lo[2]:lo[2] + 3] = 1.0      # learnt since the warm-up: does not count
    assert svc._room_suspect() >= ROOM_SUSPECT
    run(7.0)
    assert svc.pipeline.tracker.room_gate
    room = bg.state()                                             # someone sat there while it was learnt (a kept room)
    svc.background_reset(clock["t"])
    svc.pipeline.background.restore(room)
    run(9.0)
    assert not svc.pipeline.tracker.room_gate


def test_a_replay_on_another_mount_does_not_take_the_recorded_room(tmp_path, caplog):
    """The room is learnt in the recorded mount's window frame: replayed on another mount (as
    tools/mid360_offline_calib.py does after a montage) the replay learns the room itself."""
    folder = record_seated(tmp_path)
    other = {"mount": {"preset": "domeDown", "position": [0.2, 0.0, 2.3]}}
    with caplog.at_level("WARNING", logger="session"):
        replay_session(folder, replay_factory, config_override=other)
    assert any("another mount" in r.getMessage() for r in caplog.records)


def test_the_scripts_use_known_labels():
    from collectionkit_sensors.session import LABELS
    for name, takes in SCRIPTS.items():
        assert takes and all(t["label"] in LABELS and t["seconds"] > 0 for t in takes), name
    assert sum(t["seconds"] for t in SCRIPTS["pan-zoom-basis"]) == pytest.approx(90, abs=10)


def test_a_recording_that_starts_on_a_free_standing_object_replays_like_it_ran_live(tmp_path):
    """record_start begins like a replay's new service: a fresh tracker and, for _furniture, no camera observation
    until the next one. The camera goes idle (idleHz) right after the start, since the fresh tracker has no confirmed
    track yet: here 0.25 s without an observation. The empty chair stands free (the room rules never see it) and the
    camera sees nobody, so it is hidden before the start and again after it; the replay hides it at the same frame."""
    from collectionkit_sensors.mid360_sim import SimPerson
    from test_mid360_service import DESK_ETALAGE
    cfg = parse_config(json.loads(json.dumps(DESK_ETALAGE)))
    proj = look_at(camera_matrix(1920, 1080, 70.0), (0.35, 0.05, 2.35), (0.0, 1.0, 1.0))
    proj.mount_hash = mount_hash(cfg.mount)
    cfg.projection = proj
    cfg.raw["projection"] = proj.to_dict()
    sim = SimMid360(cfg.mount, cfg.screen, None, rays=20000, seed=9)
    src = PacketSource(sim)
    svc = Mid360Service(cfg, src, "test", osc=OscOut("127.0.0.1", [], 30.0, coalesce=MID360_COALESCE, clients=[]),
                        telemetry=Telemetry("", "mid360"))
    assert svc.fusion is not None and svc.fusion.valid
    folder = tmp_path / "mid360_sessie_stoel"
    t, k, seq = 0.0, 0, 0
    while t < 12.0:
        if abs(t - 3.5) < 1e-9:
            sim.set_manual(SimPerson("chair", 0.1, 0.8, height=1.15))
        if abs(t - 8.0) < 1e-9:
            svc.post(lambda now: svc.record_start(now, "test", folder))
        if k % 10 == 0:
            src.produce(t)
        svc.step(t)
        if k % 3 == 2 and not 8.0 <= t < 8.25:                # a camera at ~33 Hz that sees nobody; idle after the start
            seq += 1
            svc.step(t + 0.004, CamObs(t + 0.004, t + 0.004 - 0.05, seq, 1920, 1080, [], None, 21.0, "fake"))
        k += 1
        t = round(k * 0.01, 6)
    svc.post(svc.record_stop)
    svc.step(t)
    live = [json.loads(line) for line in (folder / "trace.jsonl").read_text(encoding="utf-8").splitlines()]
    lidar = [r for r in live if r["kind"] == "lidar"]
    assert any(r["engage"] == "engaged" for r in lidar) and lidar[-1]["engage"] == "idle"     # engaged, then hidden
    a = replay_session(folder, replay_factory)
    assert [json.loads(json.dumps(r)) for r in a.trace] == live
