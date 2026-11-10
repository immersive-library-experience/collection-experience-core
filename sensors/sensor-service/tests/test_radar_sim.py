import math

from collectionkit_sensors.radar_array import Pose, to_world
from collectionkit_sensors.radar_service import RadarService, Telemetry, parse_config
from collectionkit_sensors.radar_sim import SCENARIOS, Scenario, World, load_scenario, to_local

CFG = {
    "radars": [{"name": "links", "id": "ec:e6:89:71:5b:c1", "x": 0.0, "y": 0.0},
               {"name": "rechts", "id": "fa:1a:b5:3a:a9:c3", "x": 1.56, "y": 0.0}],
    "zone": {"halfWidth": 1.2, "yMin": 0.3, "yMax": 2.5},
    "osc": "127.0.0.1:7401",
}


class Clock:
    def __init__(self, t=100.0):
        self.t = t

    def __call__(self):
        return self.t


class FakeOsc:
    def __init__(self):
        self.sent, self.msgs = 0, []

    def send(self, msgs, now=None):
        self.msgs += msgs; self.sent += len(msgs)


def simulated_service(tmp_path, clock, noise=0.0, seed=1):
    cfg = parse_config(CFG)
    poses = [Pose(r.name, "", r.x, r.y, 0.0) for r in cfg.radars]
    world = World(poses, noise=noise, clock=clock, seed=seed, zone=cfg.zone)
    ports = {r.id: world.port_of(q) for r, q in zip(cfg.radars, poses)}
    osc = FakeOsc()
    svc = RadarService(cfg, "sim", scanner=lambda baud, skip: dict(ports), open_reader=world.reader,
                       osc=osc, telemetry=Telemetry(str(tmp_path), "radar"))
    world.origin = (float(svc.array.origin[0]), float(svc.array.origin[1]))
    svc.sim = world
    return svc, world, osc


def test_local_and_world_are_inverses():
    pose = Pose("b", "", 1.56, 0.2, 15.0)
    for wx, wy in [(0.3, 2.0), (-1.0, 0.9), (2.5, 3.1)]:
        lx, ly = to_local(wx, wy, pose)
        bx, by = to_world(lx, ly, pose)
        assert math.isclose(float(bx), wx, abs_tol=1e-9) and math.isclose(float(by), wy, abs_tol=1e-9)


def test_a_scenario_moves_in_straight_lines_and_loops():
    s = Scenario(True, [{"name": "A", "path": [[0.0, -2.0, 1.0], [4.0, 2.0, 1.0]]}])
    (name, x, y, vx, vy), = s.at(1.0)
    assert name == "A" and math.isclose(x, -1.0) and y == 1.0 and math.isclose(vx, 1.0) and vy == 0.0
    assert s.at(4.5) == []                                   # the pause between rounds
    assert math.isclose(s.at(5.5 + 1.0)[0][1], -1.0)         # the next round
    assert Scenario(False, s.persons).at(9.0) == []
    for name in SCENARIOS:
        assert load_scenario(name).length > 0


def test_each_radar_reports_a_person_in_its_own_frame_without_noise(tmp_path):
    clock = Clock()
    svc, world, osc = simulated_service(tmp_path, clock, noise=0.0)
    world.set_persons([{"name": "p", "x": 0.4, "y": 2.0}], clock.t)       # floor plan: 0.4 m right of radar A
    for _ in range(20):
        clock.t += 0.1
        svc.step(clock.t)
    left = world.readers["sim:links"].latest()[0][0]
    right = world.readers["sim:rechts"].latest()[0][0]
    assert math.isclose(left.x, 0.4, abs_tol=1e-6) and math.isclose(left.y, 2.0, abs_tol=1e-6)
    assert math.isclose(right.x, 0.4 - 1.56, abs_tol=1e-6) and math.isclose(right.y, 2.0, abs_tol=1e-6)
    pos = [a for addr, a in osc.msgs if addr == "/person/0/pos"]
    assert pos and math.isclose(pos[-1][0], 0.4 - 0.78, abs_tol=0.03) and math.isclose(pos[-1][1], 2.0, abs_tol=0.03)
    assert ("/engage/state", ["engaged"]) in osc.msgs        # standing still in the zone


def test_the_stop_scenario_walks_in_stops_and_leaves(tmp_path):
    clock = Clock()
    svc, world, osc = simulated_service(tmp_path, clock, noise=0.5)
    world.play("stop", clock.t)
    states = ["idle"]                                        # the service starts idle; the scenario starts out of view
    for _ in range(int(11.0 / 0.05)):
        clock.t += 0.05
        svc.step(clock.t)
        if svc.engage.state != states[-1]:
            states.append(svc.engage.state)
    assert states[1] == "present" and "engaged" in states and states[-1] == "idle"
    present = [a[0] for addr, a in osc.msgs if addr == "/person/0/present"]
    assert present[0] == 1 and present[-1] == 0
    snap = world.snapshot(clock.t)
    assert snap["scenario"] == "stop" and "stop" in snap["scenarios"]


def test_a_person_behind_or_beside_the_radar_is_not_seen():
    pose = Pose("a", "", 0.0, 0.0, 0.0)
    world = World([pose], noise=0.0, clock=Clock())
    world.set_persons([{"name": "behind", "x": 0.0, "y": -1.0}, {"name": "aside", "x": 3.0, "y": 0.5}, {"name": "front", "x": 0.0, "y": 1.5}])
    slots = world.targets_for(pose, 100.0)
    assert [s is not None for s in slots] == [True, False, False]
    assert math.isclose(slots[0].y, 1.5, abs_tol=1e-9)


def test_a_person_in_the_band_becomes_a_lidar_pointer(tmp_path):
    clock = Clock()
    svc, world, osc = simulated_service(tmp_path, clock, noise=0.0)
    ox = world.origin[0]
    world.set_control(True, ox + 0.6, 1.5, v=0.7, band=0.3, now=clock.t)        # radar zone: presence only
    for _ in range(10):
        clock.t += 0.1; svc.step(clock.t)
    assert not any(a.startswith("/pointer/") for a, _ in osc.msgs)
    world.set_control(True, ox + 0.6, 0.15, now=clock.t)                        # into the band: a touch at u = 0.75
    for _ in range(12):
        clock.t += 0.1; svc.step(clock.t)
    downs = [a for addr, a in osc.msgs if addr == "/pointer/down"]
    moves = [a for addr, a in osc.msgs if addr == "/pointer/move"]
    assert len(downs) == 1 and math.isclose(downs[0][1], 0.75, abs_tol=1e-6) and downs[0][2] == 0.7
    assert len(moves) >= 9 and all(m[0] == downs[0][0] for m in moves)         # ten per second, same id
    world.set_control(True, ox - 0.6, 0.15, now=clock.t)                        # slide along the glass
    clock.t += 0.1; svc.step(clock.t)
    assert math.isclose([a for addr, a in osc.msgs if addr == "/pointer/move"][-1][1], 0.25, abs_tol=1e-6)
    world.set_control(False, 0.0, 0.0, now=clock.t)                             # gone: up, and idle
    for _ in range(25):
        clock.t += 0.1; svc.step(clock.t)
    ups = [a for addr, a in osc.msgs if addr == "/pointer/up"]
    assert len(ups) == 1 and ups[0][0] == downs[0][0]
    assert svc.engage.state == "idle" and world.snapshot(clock.t)["control"] is None


def test_the_noise_button_switches_between_off_and_the_level_given_at_start():
    world = World([Pose("links", "", 0.0, 0.0, 0.0)], noise=0.0, clock=Clock())
    assert world.snapshot()["noise"] == 0.0            # off at start: exact positions for a demo
    world.set_noise(True)
    assert world.noise == 1.0                          # on = the LD2450's noise
    world.set_noise(False)
    assert world.noise == 0.0
    half = World([Pose("links", "", 0.0, 0.0, 0.0)], noise=0.5, clock=Clock())
    half.set_noise(False); half.set_noise(True)
    assert half.noise == 0.5                           # ... or the level asked for at start


def test_radar_and_lidar_sides_switch_between_simulation_real_and_off(tmp_path):
    clock = Clock()
    svc, world, osc = simulated_service(tmp_path, clock, noise=0.0)
    ox = world.origin[0]
    world.set_control(True, ox + 0.2, 1.2, band=0.3, now=clock.t)
    for _ in range(12):
        clock.t += 0.1; svc.step(clock.t)
    assert svc.engage.state == "engaged"                                        # radar sim: within a metre
    # lidar sim: a finger on the screen panel
    world.set_finger(0.3, 0.8)
    for _ in range(5):
        clock.t += 0.1; svc.step(clock.t)
    downs = [a for addr, a in osc.msgs if addr == "/pointer/down"]
    assert downs[-1][1:] == [0.3, 0.8] and world.pointer_down
    world.set_finger(None)
    clock.t += 0.1; svc.step(clock.t)
    assert [a for addr, a in osc.msgs if addr == "/pointer/up"][-1][0] == downs[-1][0]
    # radar real: the real service speaks; ours resets the Explorer once and then stays silent
    n = len(osc.msgs)
    world.radar_fetch = lambda: {"state": "present", "user": 0, "lateral": 0.4, "proximity": 0.2,
                                 "persons": [{"slot": 0, "x": 0.9, "y": 1.5}], "radars": [{"name": "links", "alive": True, "port": "COM8"}], "install": "42"}
    world.set_modes(radar="real")
    clock.t += 0.1; svc.step(clock.t)
    reset = osc.msgs[n:]
    assert ("/engage/state", ["idle"]) in reset and ("/engage/user", [-1]) in reset and ("/person/0/present", [0]) in reset
    n = len(osc.msgs)
    for _ in range(10):
        clock.t += 0.1; svc.step(clock.t)
    assert all(a.startswith("/sensors/") for a, _ in osc.msgs[n:])              # only the heartbeat
    assert world.read_real_radar()["persons"][0]["x"] == 0.9
    # the lidar side still simulates while the radar is real
    world.set_finger(0.5, 0.5)
    clock.t += 0.1; svc.step(clock.t)
    assert osc.msgs[-1][0] == "/pointer/down"
    world.set_finger(None)
    # lidar real: our pointer is let go, the real service's touches are read
    world.set_modes(lidar="real")
    world.lidar_fetch = lambda: {"status": {"state": "streaming", "port": "COM7", "device": "S3M1"}, "rateHz": 15.1,
                                 "tracks": [{"id": 4, "u": 0.42, "v": 0.6, "confirmed": True, "stuck": False, "surface": "scherm"},
                                            {"id": 5, "u": 0.9, "v": 0.1, "confirmed": False, "stuck": True, "surface": "scherm"}]}
    clock.t += 0.1; svc.step(clock.t)
    assert not world.pointer_down and osc.msgs[-1][0] == "/pointer/up"
    world.set_finger(0.5, 0.5)
    clock.t += 0.1; svc.step(clock.t)
    assert not world.pointer_down                                                # the finger does nothing now
    assert [t["id"] for t in world.read_real_lidar()["tracks"]] == [4]           # stuck ones left out
    # radar off: nobody, nothing
    world.set_modes(radar="off")
    n = len(osc.msgs)
    for _ in range(25):
        clock.t += 0.1; svc.step(clock.t)
    assert svc.engage.state == "idle" and world.snapshot(clock.t)["persons"] == []
    assert all(a.startswith("/sensors/") for a, _ in osc.msgs[n + 4:])
    # back to simulation on both sides: the person is announced afresh
    world.set_modes(radar="sim", lidar="sim")
    n = len(osc.msgs)
    for _ in range(12):
        clock.t += 0.1; svc.step(clock.t)
    assert ("/person/0/present", [1]) in osc.msgs[n:] and svc.engage.state == "engaged"
    snap = world.snapshot(clock.t)
    assert snap["radar"]["mode"] == "sim" and snap["lidar"]["mode"] == "sim"
