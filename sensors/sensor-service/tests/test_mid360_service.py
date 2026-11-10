import json
from pathlib import Path

import numpy as np
import pytest

from collectionkit_sensors.livox import Frame
from collectionkit_sensors.mid360_service import Mid360Config, Mid360Service, parse_config
from collectionkit_sensors.mid360_sim import Scenario, SimMid360
from collectionkit_sensors.radar_service import Telemetry, install_name, resolve_install

EXAMPLE = Path(__file__).resolve().parent.parent / "mid360.example.json"


def test_the_example_config_is_the_default_one():
    cfg = parse_config(json.loads(EXAMPLE.read_text(encoding="utf-8")))
    d = Mid360Config()
    assert cfg.zone == d.zone and cfg.engage_within == d.engage_within and cfg.view_port == 7413
    assert np.allclose(cfg.mount.rows, d.mount.rows) and np.allclose(cfg.mount.t, d.mount.t)
    assert cfg.screen == d.screen and cfg.body == d.body and cfg.gestures == d.gestures
    assert cfg.presence and cfg.gestures_on and cfg.osc == [("127.0.0.1", 7401)] and cfg.instance == "mid360"


def test_config_overrides():
    cfg = parse_config({"lidar": {"ip": "192.168.1.112", "hostIp": "192.168.1.50", "configure": False},
                        "mount": {"position": [0.2, 0.55, 3.3]}, "presence": False, "osc": ["127.0.0.1:7401", "127.0.0.1:7405"],
                        "body": {"handDrop": 0.04}, "gestures": {"enabled": False, "dwellSeconds": 2.0},
                        "background": {"tau": 20, "protectRadius": 0.9}, "zone": {"halfWidth": 1.5}})
    assert cfg.lidar_ip == "192.168.1.112" and cfg.host_ip == "192.168.1.50" and not cfg.configure
    assert np.allclose(cfg.mount.t, [0.2, 0.55, 3.3]) and not cfg.presence and not cfg.gestures_on
    assert cfg.osc == [("127.0.0.1", 7401), ("127.0.0.1", 7405)] and cfg.body.hand_drop == 0.04
    assert cfg.gestures.dwell_seconds == 2.0 and cfg.background == {"tau": 20.0, "protect_radius": 0.9}
    assert cfg.zone == (1.5, 0.3, 2.5)


def test_installations_by_the_radar_rules_with_their_own_prefix(tmp_path):
    assert install_name(tmp_path / "mid360.etalage.json", "mid360") == "etalage"
    assert install_name(tmp_path / "mid360.etalage.json") is None
    assert install_name(tmp_path / "radar.etalage.json", "mid360") is None
    (tmp_path / "mid360.etalage.json").write_text("{}")
    (tmp_path / "radar.42.json").write_text("{}")
    name, path, _, warning = resolve_install(tmp_path, None, "mid360")
    assert name == "etalage" and path.name == "mid360.etalage.json" and warning is None
    assert resolve_install(tmp_path, None)[0] == "42"


class Osc:
    def __init__(self):
        self.msgs, self.sent = [], 0

    def send(self, msgs, now=None):
        self.msgs += [(now, a, list(b)) for a, b in msgs]
        self.sent += len(msgs)

    def flush(self, now):
        pass


class ClockSource:
    """The simulator on a test clock: one frame per call while it is on."""

    def __init__(self, sim: SimMid360):
        self.sim, self.on, self.t = sim, True, 0.0
        self.packets, self.last_packet, self.sender = 0, 0.0, "test"

    def latest(self):
        if not self.on:
            return None
        xyz = self.sim.frame(self.t)
        self.packets += 200
        self.last_packet = self.t
        return Frame(self.t, int(self.t * 1e9), xyz, np.zeros(len(xyz), np.uint8), 200, 0)

    def close(self):
        pass


def run(cfg: Mid360Config, scenario: str | None, seconds: float, tmp_path=None, warm: float = 3.5):
    osc = Osc()
    sim = SimMid360(cfg.mount, cfg.screen, None, rays=20000, seed=9)
    src = ClockSource(sim)
    svc = Mid360Service(cfg, src, "test", osc=osc, telemetry=Telemetry(str(tmp_path) if tmp_path else "", "mid360"))
    svc.started = 0.0
    t = 0.0
    while t < warm:                                    # the empty street
        src.t = t; svc.step(t); t += 0.1
    if scenario:
        sim.play(Scenario.load(scenario))
    end = t + seconds
    while t < end:
        src.t = t; svc.step(t); t += 0.1
    return svc, src, osc, t


def addresses(osc, prefix=""):
    return [(a, b) for _, a, b in osc.msgs if a.startswith(prefix)]


def test_the_direction_page_gets_the_visitors_distance_and_how_high_the_head_is_in_the_band():
    """Titus 21-10: at 1.1 m the crown was cut at the band's +52 degrees; the page shows distance and head angle."""
    import math
    svc, src, osc, t = run(Mid360Config(), "browse", 6.0)
    p = svc.user_pose()
    track = svc._engaged()
    assert p is not None and track is not None
    assert p["eyeY"] == pytest.approx(track.body.eye[1], abs=1e-3)
    s = np.asarray(svc.cfg.mount.rows).T @ (np.array([track.body.x, track.body.y, track.body.height]) - svc.cfg.mount.t)
    assert p["headElevDeg"] == pytest.approx(math.degrees(math.atan2(s[2], math.hypot(s[0], s[1]))), abs=0.1)
    assert svc.state()["userPose"] == p


def test_browsing_end_to_end_from_points_to_osc():
    svc, src, osc, _ = run(Mid360Config(), "browse", 9.0)
    eng = [b[0] for a, b in addresses(osc, "/engage/state")]
    assert "engaged" in eng or "active" in eng
    grabs = [b[0] for a, b in addresses(osc, "/intent/grab")]
    assert grabs[:4] == [1, 0, 1, 0]                   # two drags through time ...
    sel = [b for a, b in addresses(osc, "/intent/select")]
    assert any(s[2] == "push" and s[0] == pytest.approx(0.6, abs=0.08) for s in sel)   # ... and a quick push at 0.6
    drags = [b for a, b in addresses(osc, "/intent/drag")]
    assert min(d[2] for d in drags) < -0.2 and max(d[2] for d in drags) > 0.2          # left, then right
    assert ("/hand/0/present", [1]) in addresses(osc, "/hand/0/present")
    assert any(a == "/sensors/heartbeat" and b[1] == 1 for a, b in addresses(osc, "/sensors/"))


def test_zooming_end_to_end():
    _, _, osc, _ = run(Mid360Config(), "zoom", 5.0)
    assert ("/intent/zoom_active", [1]) in addresses(osc, "/intent/zoom_active")
    zooms = [b[0] for a, b in addresses(osc, "/intent/zoom") if a == "/intent/zoom"]
    assert max(zooms) > 2.0


def test_hands_only_when_the_radars_do_presence():
    cfg = Mid360Config()
    cfg.presence = False
    _, _, osc, _ = run(cfg, "browse", 4.0)
    assert not addresses(osc, "/person/") and not addresses(osc, "/engage/")
    assert addresses(osc, "/intent/grab")


def test_a_silent_lidar_lets_go_and_raises_the_alarm(tmp_path):
    svc, src, osc, t = run(Mid360Config(), "point", 2.5, tmp_path)
    assert ("/hand/0/present", [1]) in addresses(osc, "/hand/0/present")
    src.on = False
    end = t + 65.0
    while t < end:
        svc.step(t); t += 0.5
    assert addresses(osc, "/hand/0/present")[-1] == ("/hand/0/present", [0])
    assert [b[0] for a, b in addresses(osc, "/engage/state")][-1] == "idle"
    assert [b[1] for a, b in addresses(osc, "/sensors/heartbeat")][-1] == 0
    alarms = list(tmp_path.glob("alarms-*.jsonl"))
    assert alarms and json.loads(alarms[0].read_text(encoding="utf-8").splitlines()[0])["event"] == "sensor_dead"
    beats = list(tmp_path.glob("telemetry-mid360-*.jsonl"))
    assert beats and json.loads(beats[0].read_text(encoding="utf-8").splitlines()[-1])["data"]["status"] == "dead"


def test_the_live_view_state_is_json():
    svc, _, _, _ = run(Mid360Config(), "point", 2.0)
    s = json.loads(json.dumps(svc.state()))
    assert s["tracks"] and s["tracks"][0]["user"] and s["engage"]["state"] in ("engaged", "active")
    assert json.loads(json.dumps(svc.points()))["points"]                      # the points have their own route
    assert {"x0", "x1", "z0", "z1"} <= set(s["screen"])


def test_ijken_fits_the_eye_and_hand_offsets_and_saves_them(tmp_path):
    from collectionkit_sensors.mid360_service import save_body
    from collectionkit_sensors.mid360_sim import ArmPose, SimPerson
    cfg = Mid360Config()
    cfg.body.eye_forward, cfg.body.hand_drop = 0.11, 0.05            # a bad start
    path = tmp_path / "mid360.test.json"
    path.write_text(EXAMPLE.read_text(encoding="utf-8"), encoding="utf-8")
    osc = Osc()
    sim = SimMid360(cfg.mount, cfg.screen, None, rays=20000, seed=4)
    src = ClockSource(sim)
    svc = Mid360Service(cfg, src, "test", osc=osc, telemetry=Telemetry("", "mid360"), config_path=path)
    t = 0.0
    while t < 3.5:
        src.t = t; svc.step(t); t += 0.1
    person = SimPerson("ijker", 0.1, 1.4)
    sim.set_manual(person)
    svc.calib.on = True
    for u, v in ((0.1, 0.1), (0.9, 0.1), (0.5, 0.5), (0.1, 0.9), (0.9, 0.9)):
        person.right, person.left = (ArmPose("point", u, v), ArmPose()) if u >= 0.5 else (ArmPose(), ArmPose("point", u, v))
        end = t + 1.5
        while t < end:
            src.t = t; svc.step(t); t += 0.1
        assert svc.calib.sample(u, v)
    r = svc.calib.fit(cfg.screen, cfg.body)
    assert r["samples"] == 5 and r["after"] < r["before"] / 2 and r["after"] < 0.08
    cfg.body.eye_forward, cfg.body.eye_below_top, cfg.body.hand_drop = r["eyeForward"], r["eyeBelowTop"], r["handDrop"]
    save_body(path, cfg.body)
    again = parse_config(json.loads(path.read_text(encoding="utf-8")))
    assert again.body.eye_forward == r["eyeForward"] and again.body.hand_drop == r["handDrop"]
    assert again.gestures == cfg.gestures and again.zone == cfg.zone            # the rest is untouched


# ---- seated at the desk, the lidar dome down at 2.4 m (design camera + lidar §2.1, §3.5, §3.7) -------
DESK = {"mount": {"preset": "domeDown", "position": [0.0, 0.0, 2.4]},
        "roi": {"x": [-4, 4], "y": [0.3, 5.0], "z": [0.05, 2.3]},
        "zone": {"halfWidth": 0.8, "yMin": 1.0, "yMax": 3.3, "engageWithin": 3.5},
        "screen": {"x0": -0.3, "x1": 0.3, "z0": 1.0, "z1": 1.35}, "body": {"scaleOverride": 1.0}}


def test_dome_down_is_left_handed_like_every_mount():
    from collectionkit_sensors.pointcloud import Mount
    m = Mount.from_dict({"preset": "domeDown", "position": [0.1, 0.2, 2.4]})
    assert m.check() == pytest.approx(-1.0) and np.allclose(m.t, [0.1, 0.2, 2.4])
    assert np.allclose(m.direction_to_world(np.array([0.0, 0.0, 1.0])), [0.0, 0.0, -1.0])   # the dome looks down
    with pytest.raises(ValueError):
        Mount.from_dict({"rows": [[1, 0, 0], [0, 2, 0], [0, 0, 1]], "t": [0, 0, 1]})


# ---- the desk as a 2/3-scale etalage (Titus 15-10): the axis level above the monitor, cable up, seated close -
DESK_ETALAGE = {"mount": {"preset": "axisToStreetCableUp", "position": [0.0, 0.0, 2.4]},
                "roi": {"x": [-4, 4], "y": [0.1, 3.0], "z": [0.05, 2.3]},
                "zone": {"halfWidth": 0.8, "yMin": 0.3, "yMax": 1.4, "engageWithin": 1.6},
                "screen": {"x0": -0.3, "x1": 0.3, "z0": 1.0, "z1": 1.35}, "body": {"scaleOverride": 1.0}}


def test_cable_up_is_the_street_mount_turned_half_a_turn():
    from collectionkit_sensors.calibration import UP_HINTS
    from collectionkit_sensors.pointcloud import Mount
    m = Mount.from_dict({"preset": "axisToStreetCableUp", "position": [0.0, 0.0, 2.4]})
    street = Mount.axis_to_street(0.0, 0.0, 2.4)
    assert m.check() == pytest.approx(-1.0)
    assert np.allclose(m.direction_to_world(np.array([0.0, 0.0, 1.0])), [0.0, 1.0, 0.0])        # the dome looks at the person
    assert np.allclose(m.direction_to_world(np.array(UP_HINTS["axisToStreetCableUp"])), [0.0, 0.0, 1.0])
    p = np.array([0.4, 1.0, 1.2])
    assert np.allclose(m.to_sensor(p), street.to_sensor(p) * [-1.0, -1.0, 1.0])              # half a turn about the axis


def test_the_pages_declare_every_function_once():
    """A second 'function finish' in the direction page silently replaced the first (18-10): the end of a
    script then posted take/undefined instead of stopping the recording."""
    import re
    from collections import Counter
    pages = Path(__file__).resolve().parent.parent / "collectionkit_sensors"
    for page in ("mid360_view.html", "mid360_regie.html"):
        names = Counter(re.findall(r"function\s+([A-Za-z_$][\w$]*)\s*\(", (pages / page).read_text(encoding="utf-8")))
        assert not [n for n, c in names.items() if c > 1], (page, [n for n, c in names.items() if c > 1])


def test_the_camera_calibration_can_collect_during_a_recording(tmp_path):
    """The direction page starts a recording for every script and then turns the camera calibration on
    for 'ijken-camera'; on 18-10 the service refused the second, so it never collected."""
    svc, _, _, t = run(parse_config(DESK_ETALAGE), None, 0.3)
    svc.camcal.on = True
    svc.record_start(t, "test", tmp_path / "mid360_sessie_camcal")
    assert svc.session is not None and svc.camcal.on
    assert svc.session.manifest["source"] == {"sender": "test", "simulated": True}     # a source that does not say
    from collectionkit_sensors import livox
    assert livox.UdpSource.simulated is False and livox.ReplaySource.simulated is False
    with pytest.raises(RuntimeError):
        svc.camcal_fit(t)                                       # fitting waits until the recording stops
    svc.record_stop(t)


def test_the_camera_calibration_keeps_a_held_hand_despite_stray_samples():
    """19-10: one stray sample in 2 s rejected nearly every take; now the median, 60 % within 6 cm / 1 %."""
    from collectionkit_sensors.mid360_service import CamCal
    rng = np.random.default_rng(5)
    cc = CamCal()
    cc.begin("ijk-hand")
    hand, tip = np.array([0.1, 0.8, 1.1]), np.array([1900.0, 1000.0])
    for k in range(20):
        w = hand + rng.normal(0, 0.01, 3) + (np.array([0.0, 0.5, 0.0]) if k in (4, 11) else 0.0)   # the chair twice
        cc.lidar.append((k * 0.1, "index", w))
    for k in range(40):
        p = tip + rng.normal(0, 4.0, 2) + (np.array([180.0, 60.0]) if k % 9 == 0 else 0.0)        # the knuckle now and then
        cc.cam.append((k * 0.05, "index", p))
    assert cc.live()["still"]
    note = cc.end(2.0, 3840)
    assert note.startswith("index: punt 1"), note
    c = cc.samples[0]
    assert np.linalg.norm(c.world - hand) < 0.02 and np.linalg.norm(c.pixel - tip) < 5
    cc.begin("ijk-hand")                                                    # really moving: still rejected
    for k in range(20):
        cc.lidar.append((k * 0.1, "index", hand + np.array([0.02 * k, 0.0, 0.0])))
        cc.cam.append((k * 0.1, "index", tip + np.array([8.0 * k, 0.0])))
    assert cc.end(2.0, 3840).startswith("niet stil genoeg")


def test_the_held_arm_and_fingertip_follow_the_previous_frame():
    from types import SimpleNamespace as NS
    from collectionkit_sensors.camera_arms import CamPerson, Joint
    from collectionkit_sensors.mid360_service import fingertips, held_point, pointing_arm
    raised = NS(hand=np.array([0.2, 0.6, 1.2]), forward=0.4, points=85)
    chair = NS(hand=np.array([-0.3, 1.1, 0.9]), forward=0.5, points=60)     # reaches further, but is not the hand
    stub = NS(hand=np.array([0.25, 0.75, 1.21]), forward=0.3, points=5)     # the pointing arm cut short (19-10)
    assert pointing_arm([raised, chair]) is raised                         # first frame: the highest hand
    assert pointing_arm([chair, raised], previous=np.array([0.21, 0.6, 1.19])) is raised
    assert pointing_arm([stub, chair], previous=np.array([0.21, 0.6, 1.19])) is None   # no held hand: skip the frame
    assert pointing_arm([stub]) is None
    hk_body, hk_ref = np.zeros((21, 3)), np.zeros((21, 3))
    hk_body[8] = (1800, 900, 0.9)
    hk_ref[8] = (1900, 1000, 0.8)
    p = CamPerson({"r_index": Joint(1800, 900, 0.9)}, 0.9, (0, 0, 10, 10), {"r": hk_body}, {"r": hk_ref})
    assert [t.tolist() for t in fingertips(p, 0.5)] == [[1800.0, 900.0]]   # one source: the body model (20-10)
    p.joints["r_index"] = Joint(1800, 900, 0.2)
    assert fingertips(p, 0.5) == []                                         # unsure: skip the frame
    pts = [np.array([100.0, 500.0]), np.array([900.0, 200.0])]
    assert held_point(pts).tolist() == [900.0, 200.0]
    assert held_point(pts, np.array([110.0, 505.0]), 60.0).tolist() == [100.0, 500.0]
    assert held_point(pts, np.array([500.0, 900.0]), 60.0) is None


def test_the_refined_hand_goes_into_the_recording():
    from collectionkit_sensors.camera_arms import CamPerson, Joint, person_from_row, person_to_row
    ref = np.c_[np.arange(21) * 40.0 + 1000, np.arange(21) * 25.0 + 600, np.linspace(0.3, 0.9, 21)]   # px, px, score
    p = CamPerson({"nose": Joint(1, 2, 0.9)}, 0.9, (0, 0, 10, 10), {}, {"r": ref})
    back = person_from_row(json.loads(json.dumps(person_to_row(p))))
    assert np.allclose(back.refined["r"], ref, atol=0.06) and back.hands == {}
    assert person_from_row({"joints": {}}).refined == {}                   # rows from before 19-10


def test_the_camera_hand_model_follows_the_lidar_arms():
    """The hand model (~20 ms of ~50 a camera frame) only while the lidar sees an arm, plus a second after."""
    class Cam:
        def __init__(self):
            self.hands = []

        def set_idle(self, idle):
            pass

        def set_hands(self, wanted):
            self.hands.append(wanted)

        def set_focus(self, box):
            pass

        def latest(self):
            return None

        def stats(self):
            return {}

        def close(self):
            pass

    cfg = parse_config(DESK_ETALAGE)
    cam = Cam()
    sim = SimMid360(cfg.mount, cfg.screen, None, rays=20000, seed=9)
    src = ClockSource(sim)
    svc = Mid360Service(cfg, src, "test", osc=Osc(), telemetry=Telemetry("", "mid360"), camera=cam)
    svc.started, t = 0.0, 0.0
    while t < 3.5:
        src.t = t; svc.step(t); t += 0.1
    assert cam.hands and not any(cam.hands)                   # the empty street
    sim.play(Scenario.load("point-seated"))
    n0 = len(cam.hands)
    while t < 7.5:
        src.t = t; svc.step(t); t += 0.1
    assert any(cam.hands[n0:])
    svc.camcal.on = True                                      # calibrating: always, for the fingertip
    svc._hands_until = -1e9
    src.t = t; svc.step(t)
    assert cam.hands[-1] is True


def test_a_measured_lens_undistorts_what_the_service_uses_but_not_what_it_records():
    import math
    from collectionkit_sensors.camera_arms import CamObs, CamPerson, Joint, Lens
    f = 1920 / math.tan(math.radians(50))
    data = json.loads(json.dumps(DESK_ETALAGE))
    data["camera"] = {"intrinsics": [[f, 0, 1920], [0, f, 1080], [0, 0, 1]], "distortion": [-0.3, 0.1, 0, 0, 0],
                      "calibratedSize": [3840, 2160]}
    cfg = parse_config(data)
    svc = Mid360Service(cfg, ClockSource(SimMid360(cfg.mount, cfg.screen, None, rays=2000, seed=1)), "test", osc=Osc(),
                        telemetry=Telemetry("", "mid360"))
    assert isinstance(svc.lens, Lens)
    seen = svc.lens.distort([(3500.0, 200.0)], 3840, 2160)[0]
    obs = CamObs(5.0, 4.94, 1, 3840, 2160, [CamPerson({"nose": Joint(float(seen[0]), float(seen[1]), 0.9)}, 0.9, (3000, 100, 3600, 900))])

    class Rec:
        def __init__(self):
            self.cams = []

        def camera(self, o):
            self.cams.append(o)

        def __getattr__(self, name):
            return lambda *a, **k: None

    svc.session = Rec()
    svc._on_camera(obs, 5.0)
    nose = svc.last_obs.persons[0].joints["nose"]
    assert abs(nose.x - 3500) < 0.5 and abs(nose.y - 200) < 0.5
    assert svc.session.cams[0].persons[0].joints["nose"].x == float(seen[0])        # recorded as the model saw it
    assert svc.manifest()["camera"]["distortion"] == [-0.3, 0.1, 0, 0, 0]
    svc.session = None
    webcam = CamObs(6.0, 5.94, 2, 1920, 1080, [CamPerson({"nose": Joint(900.0, 300.0, 0.9)}, 0.9, (800, 200, 1000, 600))])
    svc._on_camera(webcam, 6.0)                                          # 21-10: the laptop's webcam after a replug
    assert svc.cam_other == (1920, 1080) and svc.last_obs.persons[0].joints["nose"].x == 900.0   # not undistorted
    svc._on_camera(obs, 7.0)
    assert svc.cam_other is None


def test_the_camera_pose_can_come_from_the_heads_alone():
    """19-10: the lidar 'hand' ends ~0.4 m short of the fingertip; heads seated and standing pin the pose."""
    from collectionkit_sensors.calibration import Correspondence, camera_matrix, look_at
    data = json.loads(json.dumps(DESK_ETALAGE))
    data["camera"] = {"width": 1920, "height": 1080, "hfovDeg": 90.0}
    cfg = parse_config(data)
    svc = Mid360Service(cfg, ClockSource(SimMid360(cfg.mount, cfg.screen, None, rays=2000, seed=1)), "test", osc=Osc(),
                        telemetry=Telemetry("", "mid360"))
    K = camera_matrix(1920, 1080, 90.0)
    lidar = np.array(cfg.mount.t, dtype=float)
    truth = look_at(K, tuple(lidar + (0.08, 0.03, 0.0)), (0.0, 1.0, 1.1))
    rng = np.random.default_rng(5)
    corr = []
    for d, z in ((0.5, 1.25), (1.0, 1.25), (0.5, 1.65), (0.7, 1.65)):          # seated and standing
        for x in (-0.3, 0.0, 0.3):
            w = np.array([x, d, z])
            corr.append(Correspondence(0.0, w, truth.project(w)[0][0] + rng.normal(0, 1.0, 2), "head"))
    for x, z in ((-0.3, 1.0), (0.3, 1.0), (0.0, 1.3), (-0.25, 1.4), (0.25, 1.4), (0.1, 1.1)):
        tip = np.array([x, 0.35, z])                                            # the lidar sees the forearm, 0.4 m back
        corr.append(Correspondence(0.0, tip + (0.0, 0.4, -0.1), truth.project(tip)[0][0], "index"))
    svc.camcal.samples, svc.camcal.size = corr, (1920, 1080)
    svc.camcal_fit(0.0, kinds=["head"])
    r = svc.camcal.result
    assert r.samples == 12 and r.checks["kinds"] == ["head"]
    assert np.linalg.norm(r.centre() - truth.centre()) < 0.05


def test_the_end_of_ijken_camera_fits_and_keeps_the_correspondences_beside_the_recording(tmp_path):
    """21-10: 123659's correspondences were gone after a restart; now camcal.json and /state.camcal.unsaved."""
    from collectionkit_sensors.calibration import Correspondence, camera_matrix, look_at
    data = json.loads(json.dumps(DESK_ETALAGE))
    data["camera"] = {"width": 1920, "height": 1080, "hfovDeg": 90.0}
    cfg = parse_config(data)
    svc = Mid360Service(cfg, ClockSource(SimMid360(cfg.mount, cfg.screen, None, rays=2000, seed=1)), "test", osc=Osc(),
                        telemetry=Telemetry("", "mid360"))
    truth = look_at(camera_matrix(1920, 1080, 90.0), tuple(np.array(cfg.mount.t) + (0.08, 0.03, 0.0)), (0.0, 1.0, 1.1))
    corr = [Correspondence(0.0, np.array([x, d, z]), truth.project(np.array([x, d, z]))[0][0], "head")
            for d, z in ((0.5, 1.25), (1.0, 1.25), (0.5, 1.65), (0.6, 1.65)) for x in (-0.3, 0.0, 0.3)]
    assert svc.state()["camcal"]["unsaved"] is False
    svc.record_start(0.0, "regie: ijken-camera", tmp_path / "rec")
    svc.camcal.samples, svc.camcal.size, svc.camcal.on = corr, (1920, 1080), True
    assert svc.state()["camcal"]["unsaved"] is True
    assert svc.end_script(1.0, "ijken-camera") == str(tmp_path / "rec") and not svc.camcal.on
    kept = json.loads((tmp_path / "rec" / "camcal.json").read_text(encoding="utf-8"))
    assert len(kept["correspondences"]) == 12 and kept["projection"]["samples"] == 12 and svc.camcal.result is not None
    svc.camcal_save(2.0)
    assert svc.state()["camcal"]["unsaved"] is False


def test_the_wave_follows_the_waving_wrist_not_the_highest_hand():
    """165103: the highest fingertip swapped between the waving hand and the one in the lap every frame."""
    from collectionkit_sensors.calibration import camera_matrix, look_at
    from collectionkit_sensors.camera_arms import CamObs, CamPerson, Joint
    cfg = parse_config(json.loads(json.dumps(DESK_ETALAGE)))
    svc = Mid360Service(cfg, ClockSource(SimMid360(cfg.mount, cfg.screen, None, rays=2000, seed=1)), "test", osc=Osc(),
                        telemetry=Telemetry("", "mid360"))
    proj = look_at(camera_matrix(1920, 1080, 90.0), tuple(np.array(cfg.mount.t) + (0.08, 0.0, 0.0)), (0.0, 1.0, 1.1))
    svc.cfg.projection = proj
    svc.camcal.on = True
    svc.take = {"label": "zwaai-langzaam"}
    svc.camcal.begin("zwaai-langzaam")
    for k, x in enumerate(np.linspace(-0.3, 0.3, 20)):
        hand = np.array([x, 0.7, 1.15])
        svc.camcal.wave_lidar.append((k * 0.05, hand))
        wave = proj.project(hand)[0][0]
        lap = proj.project(np.array([-0.15, 0.95, 0.75]))[0][0]           # the other hand, still, in the lap
        lap = (lap[0], min(lap[1], wave[1]) - 30.0)                          # and higher in the image
        person = CamPerson({"r_wrist": Joint(float(wave[0]), float(wave[1]), 0.9), "l_wrist": Joint(float(lap[0]), float(lap[1]), 0.9)},
                           0.9, (0, 0, 1920, 1080))
        svc._collect_camera(CamObs(k * 0.05, k * 0.05, k, 1920, 1080, [person]), person)
    xs = np.array([x for _, x in svc.camcal.wave_cam])
    assert len(xs) == 20 and np.ptp(xs) > 300                               # it followed the wave


def test_only_fresh_cursors_count_for_the_calibration():
    """An arm not seen this frame keeps its last cursor for lost_after: that is no new sample."""
    from collectionkit_sensors.arm_gestures import ArmIntents
    from collectionkit_sensors.pointcloud import Arm, Body
    cfg = parse_config(DESK_ETALAGE)
    arms = ArmIntents(cfg.screen, cfg.gestures)
    eye = np.array([0.0, 1.0, 1.2])
    arms.update(Body(0.0, 1.0, 1.3, eye, [Arm(1, np.array([0.2, 1.0, 1.1]), np.array([0.05, 0.6, 1.15]), 0.45, 0.4, 60)], 400), 1, 0.0)
    assert arms.primary_raw0(0.0) is not None
    arms.update(Body(0.0, 1.0, 1.3, eye, [], 400), 1, 0.1)                 # within lost_after: still held ...
    assert arms.primary_raw0() is not None and arms.primary_raw0(0.1) is None   # ... but not seen at 0.1


def test_the_s3_and_a_touch_on_the_page_are_ground_truths_next_to_the_cursors(tmp_path):
    """Titus 20-10: the S3's touch on the glass as a third cursor, and a finger on the direction page itself."""
    import time as _t
    from collectionkit_sensors.mid360_service import S3Poller
    data = {"tracks": [{"id": 1, "u": 0.42, "v": 0.31, "confirmed": True, "surface": "scherm"},
                       {"id": 2, "u": 0.9, "v": 0.9, "stuck": True, "surface": "scherm"},          # a ghost
                       {"id": 3, "u": 0.1, "v": 0.1, "confirmed": True, "surface": "rand"}]}       # another surface
    poller = S3Poller("http://test", hz=50, fetch=lambda: data)
    try:
        for _ in range(100):
            if poller.latest() is not None:
                break
            _t.sleep(0.01)
        seq, t, tracks = poller.latest()
        assert [tr["id"] for tr in tracks] == [1] and poller.status()["ok"]
        cfg = parse_config({**json.loads(json.dumps(DESK_ETALAGE)), "s3": {"url": "http://localhost:7410/state.json"}})
        assert cfg.s3 == {"url": "http://localhost:7410/state.json", "hz": 20.0, "surface": "scherm"}
        svc = Mid360Service(cfg, ClockSource(SimMid360(cfg.mount, cfg.screen, None, rays=2000, seed=1)), "test", osc=Osc(),
                            telemetry=Telemetry("", "mid360"), s3=poller)
        now = _t.perf_counter()
        svc.post(lambda n: svc.record_start(n, "test", tmp_path / "rec"))
        svc.step(now)
        svc.take_event(now, "start", {"label": "cursor-ijk", "target": [0.4, 0.3], "script": "cursor-ijken", "index": 0})
        svc.touch_event(now, {"u": 0.41, "v": 0.32, "type": "down"})
        cur = svc.state()["cursors"]
        assert cur["s3"]["uv"] == [0.42, 0.31] and cur["s3"]["n"] == 1
        assert cur["touch"]["uv"] == [0.41, 0.32] and cur["touch"]["type"] == "down"
        svc.touch_last = (now - 5.0, 0.41, 0.32, "down")                       # held still: no events, still there
        assert svc._truths(now)["touch"]["type"] == "down"
        svc.touch_last = (now - 5.0, 0.41, 0.32, "up")
        assert svc._truths(now)["touch"] is None
        svc.touch_last = (now, 0.41, 0.32, "down")
        svc.record_stop(now + 0.1)
        s3rows = [json.loads(x) for x in (tmp_path / "rec" / "s3.jsonl").read_text(encoding="utf-8").splitlines()]
        touch = [json.loads(x) for x in (tmp_path / "rec" / "touch.jsonl").read_text(encoding="utf-8").splitlines()]
        assert s3rows and s3rows[0]["tracks"][0]["u"] == 0.42
        assert touch == [{"tProc": round(now, 6), "u": 0.41, "v": 0.32, "type": "down", "label": "cursor-ijk"}]
        with pytest.raises(ValueError):
            svc.touch_event(now, {"u": 0.5, "v": 0.5, "type": "swipe"})
    finally:
        poller.close()
    assert parse_config(DESK_ETALAGE).s3 is None


def test_the_adjusting_page_turns_the_window_frame_with_the_imu():
    """Titus 21-10: watch what the lidar sees while turning it; the IMU says how it hangs now."""
    import math
    cfg = parse_config(json.loads(json.dumps(DESK_ETALAGE)))
    svc, src, _, t = run(cfg, "point-seated", 1.0)
    out = svc.afstel()
    assert np.allclose(out["rows"], cfg.mount.rows, atol=1e-6) and out["tilt"] is None and len(out["side"]) > 100
    thin = svc.afstel(glass_y=1.0)["front"]                                 # the layer moves with the page's glass line
    assert all(0.98 <= y <= 1.06 for _, _, y in thin)

    class Imu:
        def __init__(self, up):
            self.up = up

        def alive(self, now=None):
            return True

        def gravity_sensor(self):
            return self.up

    up0 = np.asarray(cfg.mount.rows[2], dtype=float)
    a = math.radians(5.0)
    side = np.cross(up0, np.asarray(cfg.mount.rows[0], dtype=float))
    svc.imu = Imu(math.cos(a) * up0 + math.sin(a) * side / np.linalg.norm(side))     # tipped 5 degrees
    out = svc.afstel()
    rows = np.array(out["rows"])
    assert out["tilt"]["deg"] == pytest.approx(5.0, abs=0.01)
    assert np.allclose(rows[2], svc.imu.up, atol=1e-5) and np.allclose(rows @ rows.T, np.eye(3), atol=1e-5)
    assert np.linalg.det(rows) == pytest.approx(np.linalg.det(np.asarray(cfg.mount.rows, dtype=float)), abs=1e-5)


def test_a_held_cursor_is_still_despite_a_jumping_arm_end():
    """21-10, touch run 110325: the arm end jumps 2-5 cm up and down frame to frame; the old gate (80 % within
    0.04 of the screen = 2.2 cm up) refused 17 of 21 takes while the S3 had the finger still within 1 mm."""
    from collectionkit_sensors.mid360_service import CursorCal, cursor_stillness
    size = (0.95, 0.54)
    rng = np.random.default_rng(3)
    t = np.arange(20) * 0.1
    held = np.c_[0.5 + rng.normal(0, 0.02 / 0.95, 20), 0.3 + rng.normal(0, 0.035 / 0.54, 20)]     # 2 / 3.5 cm sd
    assert cursor_stillness(held, size)["still"]
    drifting = np.c_[0.5 + t * 0.06 / 0.95 / 2, np.full(20, 0.3)]                                      # 6 cm in 2 s
    assert not cursor_stillness(drifting, size)["still"]
    cc = CursorCal(size)
    cc.begin((0.5, 0.3))
    wild = np.c_[0.5 + rng.normal(0, 0.10, 20), 0.3 + rng.normal(0, 0.15, 20)]                    # a wild lidar cursor:
    for k in range(20):                                                                             # no sample, whatever
        cc.observe(10 + t[k], wild[k])                                                              # the S3 says (110325)
    assert not cc.live(11.9)["still"] and cc.end(11.9).startswith("niet stil")


def test_a_new_cursor_calibration_shows_the_previous_correction_as_a_ring():
    """Titus 21-10: while calibrating again, the raw lidar ring and one with the correction it had."""
    cfg = parse_config(json.loads(json.dumps({**DESK_ETALAGE, "cursor": {"affine": [[1.0, 0.0, 0.1], [0.0, 1.0, -0.05]]}})))
    svc = Mid360Service(cfg, ClockSource(SimMid360(cfg.mount, cfg.screen, None, rays=2000, seed=1)), "test", osc=Osc(),
                        telemetry=Telemetry("", "mid360"))
    svc.shadows["lidar"].snapshot = lambda now: {"uv": [0.5, 0.5]}
    assert svc._truths(0.0)["prev"] is None                                   # the correction is on: no second ring
    svc.cursor_reset(0.0)
    assert svc._truths(0.0)["prev"] == {"uv": [0.6, 0.45]}
    svc.cursorcal.result = {"affine": [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]], "samples": 9, "before": 0.1, "after": 0.01, "perDot": []}
    svc.cursor_save(0.0)
    assert svc._truths(0.0)["prev"] is None                                   # saved: the new one is on


def test_the_camera_panel_gets_the_users_lidar_skeleton_with_the_gestures_verdict():
    """Titus 21-10: draw what the lidar takes for his body in the camera image, which arm points and why not."""
    from types import SimpleNamespace as T
    cfg = parse_config(json.loads(json.dumps(DESK_ETALAGE)))
    svc = Mid360Service(cfg, ClockSource(SimMid360(cfg.mount, cfg.screen, None, rays=2000, seed=1)), "test", osc=Osc(),
                        telemetry=Telemetry("", "mid360"))
    arm = lambda hand: T(shoulder=np.array([0.2, 0.8, 1.2]), hand=np.array(hand))   # noqa: E731
    body = T(eye=np.array([0.0, 0.79, 1.3]), arms=[arm([0.1, 0.3, 1.1]), arm([0.3, 0.6, 0.9])],
             shoulders={-1: np.array([-0.2, 0.8, 1.2]), 1: np.array([0.2, 0.8, 1.2])})
    res = T(tracks=[None, T(body=body)])
    pj = T(project=lambda w: (np.atleast_2d(w)[:, [0, 2]] * 1000, np.atleast_2d(w)[:, 1] - 0.5))   # depth: y - 0.5
    svc.engage.user = 1
    svc.arms.diag = [{"hand": [0.1, 0.3, 1.1], "pointing": True, "why": "wijst"},
                     {"hand": [0.3, 0.6, 0.9], "pointing": False, "why": "hand te laag"}]
    sk = svc._skeleton_px(res, pj)
    assert sk["eye"] == [0.0, 1300.0] and sk["shoulders"] == [[-200.0, 1200.0], [200.0, 1200.0]]   # always both
    assert sk["arms"][0] == {"shoulder": [200.0, 1200.0], "hand": None, "pointing": True, "why": "wijst"}   # behind the camera
    assert sk["arms"][1]["hand"] == [300.0, 900.0] and not sk["arms"][1]["pointing"] and sk["arms"][1]["why"] == "hand te laag"
    svc.engage.user = 0
    assert svc._skeleton_px(res, pj) is None


def test_the_room_is_kept_when_clean_and_taken_over_at_the_next_start(tmp_path):
    """22-10: five restarts with Titus in the chair; each time the fast first seconds took him in as room (head-height
    voxels 32-33 against 0-1, 30 % of the pluses without a camera hand). The service keeps a clean, empty room on disk
    and takes it over at the next start, and says so when a room just learnt holds someone."""
    from collectionkit_sensors.mid360_sim import SimPerson
    cfg = parse_config(json.loads(json.dumps(DESK_ETALAGE)))
    room = tmp_path / "mid360_room_test.npz"

    def service(person):
        sim = SimMid360(cfg.mount, cfg.screen, None, rays=20000, seed=9)
        if person:
            sim.set_manual(SimPerson("A", 0.0, 0.7))
        src = ClockSource(sim)
        return Mid360Service(cfg, src, "test", osc=Osc(), telemetry=Telemetry("", "mid360"), room_file=room), src

    def run(svc, src, t0, t1):
        t = t0
        while t < t1:
            src.t = t; svc.step(t); t += 0.1
        return t

    svc, src = service(person=True)                   # no kept room, someone in view from the start
    run(svc, src, 0.0, 5.0)
    assert svc.room["suspect"] >= 5 and not room.exists()          # said, and such a room is not kept
    svc, src = service(person=False)                  # the empty room: kept once nobody was tracked for 5 s
    run(svc, src, 0.0, 9.5)
    assert room.exists() and svc.room["suspect"] == 0 and svc.room["saved"]
    svc, src = service(person=True)                   # the next start with someone in view: taken over, not learnt
    run(svc, src, 0.0, 0.15)
    assert svc.room["restored"] and not svc.pipeline.background.learning(0.1)
    run(svc, src, 0.2, 3.0)
    assert any(t is not None for t in svc.result.tracks) and svc._room_suspect() < 5


def test_the_engagement_sees_nothing_behind_the_front_person():
    """Titus 21-10: "de lidar mag alles achter de voorste persoon negeren"."""
    from types import SimpleNamespace as T
    cfg = parse_config(json.loads(json.dumps(DESK_ETALAGE)))
    svc = Mid360Service(cfg, ClockSource(SimMid360(cfg.mount, cfg.screen, None, rays=2000, seed=1)), "test", osc=Osc(),
                        telemetry=Telemetry("", "mid360"))
    tracks = [T(x=0.0, y=0.6, speed=0.0), T(x=0.05, y=1.1, speed=0.0), None, T(x=0.9, y=1.1, speed=0.0)]
    assert all(p is not None for i, p in enumerate(svc._front_only(tracks)) if i != 2)          # no user yet: all
    svc.engage.user, svc.engage.state = 0, "engaged"
    seen = svc._front_only(tracks)
    assert seen[0] is not None and seen[1] is None and seen[2] is None and seen[3] is not None   # beside: still seen
    arm = [T(x=0.0, y=0.6, speed=0.0), T(x=0.1, y=0.25, speed=0.0)]                              # in front: seen, the user too
    assert all(p is not None for p in svc._front_only(arm))


def _furniture_service():
    """DESK_ETALAGE with a camera projection made for its mount (the fusion valid): 1920 x 1080, no lens."""
    from collectionkit_sensors.calibration import camera_matrix, look_at, mount_hash
    cfg = parse_config(json.loads(json.dumps(DESK_ETALAGE)))
    proj = look_at(camera_matrix(1920, 1080, 70.0), (0.35, 0.05, 2.35), (0.0, 1.0, 1.0))
    proj.mount_hash = mount_hash(cfg.mount)
    cfg.projection = proj
    return cfg, proj


def _cam(t, proj, head=None, crop=None):
    """A camera observation read at t: nobody, or one person whose head is where `proj` sees `head` (window frame)."""
    from collectionkit_sensors.camera_arms import CamObs, CamPerson, Joint
    persons = []
    if head is not None:
        px = proj.project(np.asarray(head, dtype=float))[0][0]
        joints = {n: Joint(float(px[0]) + dx, float(px[1]), 0.9) for n, dx in (("nose", 0.0), ("l_eye", 8.0), ("r_eye", -8.0))}
        persons.append(CamPerson(joints, 0.9, (px[0] - 60.0, px[1] - 30.0, px[0] + 60.0, px[1] + 300.0)))
    return CamObs(t, t - 0.05, int(round(t * 100)), 1920, 1080, persons, crop)


def test_a_free_standing_object_the_camera_sees_no_head_on_is_no_person():
    """26-10 (024025): the empty desk chair, pushed back into open space and free of the room (the room rules never see
    it), was engaged as the user for 65 s while the camera saw nobody. Still, armless and without a camera head where its
    head projects for FURNITURE_S: not engaged and not present, while the room keeps protecting it (its track lives on).
    A camera head there makes it a person again at once."""
    from collectionkit_sensors.mid360_service import FURNITURE_S
    from collectionkit_sensors.mid360_sim import SimPerson
    cfg, proj = _furniture_service()
    sim = SimMid360(cfg.mount, cfg.screen, None, rays=20000, seed=9)
    src, osc = ClockSource(sim), Osc()
    svc = Mid360Service(cfg, src, "test", osc=osc, telemetry=Telemetry("", "mid360"))
    assert svc.fusion is not None and svc.fusion.valid
    clock = {"t": 0.0}

    def run(until, head=False):
        while clock["t"] < until - 1e-9:
            t = clock["t"]
            src.t = t
            svc.step(t)
            tr = next((x for x in svc.result.tracks if x is not None), None)
            svc.step(t + 0.05, _cam(t + 0.05, proj, (tr.x, tr.y, tr.body.height - 0.11) if head and tr is not None else None))
            clock["t"] = round(t + 0.1, 6)

    run(3.5)                                                       # the empty desk
    sim.set_manual(SimPerson("chair", 0.1, 0.8, height=1.15))      # still, nothing sticking out, in open space
    run(4.5)
    assert svc.engage.state in ("engaged", "active") and not svc._furn_ids     # within engageWithin: at once
    run(4.5 + FURNITURE_S + 0.5)
    tracks = [x for x in svc.result.tracks if x is not None]
    assert len(tracks) == 1 and svc._furn_ids == {tracks[0].id}
    assert svc.engage.state == "idle" and svc._engaged() is None
    assert addresses(osc, "/person/0/present")[-1] == ("/person/0/present", [0])
    s = json.loads(json.dumps(svc.state()))
    assert s["furniture"] == [tracks[0].id] and s["tracks"][0]["furniture"]
    assert s["room"]["rulesRefused"] == svc.pipeline.tracker.refused and s["room"]["rulesReleased"] == 0
    run(clock["t"] + 0.15, head=True)                              # the camera sees a head there: a person, at once
    assert not svc._furn_ids and svc.engage.state in ("engaged", "active")
    assert addresses(osc, "/person/0/present")[-1] == ("/person/0/present", [1])
    svc.pipeline.tracker.refused = 5
    svc.background_reset(clock["t"])                               # the counters run since the last room reset
    assert svc.state()["room"]["rulesRefused"] == 0


def test_the_room_is_kept_while_only_a_free_standing_object_is_tracked(tmp_path):
    """Titus 02-11: the chair pushed into open space kept the room from being kept for as long as it stood there. An
    object (_furniture) is nobody there, so the room is kept again, but without the chair: its own protection kept it out
    of the room, so it leaves no ghost where it stood once it is moved, and the next start sees it as an object again. A
    head the camera sees there still keeps the room from being kept."""
    import math
    from collectionkit_sensors.mid360_service import FURNITURE_S, ROOM_EMPTY_S
    from collectionkit_sensors.mid360_sim import SimPerson
    cfg, proj = _furniture_service()
    room = tmp_path / "mid360_room_test.npz"

    def service(chair):
        sim = SimMid360(cfg.mount, cfg.screen, None, rays=20000, seed=9)
        if chair:
            sim.set_manual(SimPerson("chair", 0.1, 0.8, height=1.15))
        src = ClockSource(sim)
        return Mid360Service(cfg, src, "test", osc=Osc(), telemetry=Telemetry("", "mid360"), room_file=room), src, sim

    def run(svc, src, clock, until, head=False):
        while clock["t"] < until - 1e-9:
            t = clock["t"]
            src.t = t
            svc.step(t)
            tr = next((x for x in svc.result.tracks if x is not None), None)
            svc.step(t + 0.05, _cam(t + 0.05, proj, (tr.x, tr.y, tr.body.height - 0.11) if head and tr is not None else None))
            clock["t"] = round(t + 0.1, 6)

    svc, src, sim = service(chair=False)
    clock = {"t": 0.0}
    run(svc, src, clock, 3.5)                                      # the empty desk, learnt
    sim.set_manual(SimPerson("chair", 0.1, 0.8, height=1.15))      # still, armless, in open space
    run(svc, src, clock, 12.0, head=True)                          # a person there: the room is not kept
    assert not room.exists() and not svc._furn_ids and any(x is not None for x in svc.result.tracks)
    run(svc, src, clock, 12.0 + FURNITURE_S + ROOM_EMPTY_S + 1.0)  # an object: kept, with only the object tracked
    assert svc._furn_ids and room.exists() and svc.room["saved"]
    bg = svc.pipeline.background
    occ = np.load(room)["occ"]
    ijk = bg._index(np.array([[0.1, 0.8, z] for z in np.arange(0.3, 1.15, 0.1)]))
    assert occ[ijk[:, 0], ijk[:, 1], ijk[:, 2]].max() < bg.threshold          # the chair is not in it

    svc, src, _ = service(chair=True)                              # the next start, the chair still there
    clock = {"t": 0.0}
    run(svc, src, clock, 2.0)
    assert svc.room["restored"]
    assert any(x is not None and math.hypot(x.x - 0.1, x.y - 0.8) < 0.3 for x in svc.result.tracks)   # not room
    run(svc, src, clock, 2.0 + FURNITURE_S + 0.5)
    assert svc._furn_ids and svc.engage.state == "idle"


def test_an_object_is_nobody_only_while_a_track_is_left_for_someone_else(tmp_path):
    """With every slot taken by objects someone else gets no track, so no protection, and the room learns him: such a
    room is not kept (review 02-11: after a restart he was room, 100 % -> 0 % tracked)."""
    from types import SimpleNamespace as T
    from collectionkit_sensors.mid360_service import ROOM_EMPTY_S
    cfg = parse_config(json.loads(json.dumps(DESK_ETALAGE)))
    room = tmp_path / "mid360_room_test.npz"
    src = ClockSource(SimMid360(cfg.mount, cfg.screen, None, rays=20000, seed=9))
    svc = Mid360Service(cfg, src, "test", osc=Osc(), telemetry=Telemetry("", "mid360"), room_file=room)
    t = 0.0
    while t < 3.5:
        src.t = t; svc.step(t); t += 0.1
    tracker = svc.pipeline.tracker
    objects = [T(id=i) for i in range(len(tracker.slots))]
    tracker.slots[:] = objects
    svc._furn_ids = {o.id for o in objects}
    svc._keep_room(T(tracks=objects), t)
    svc._keep_room(T(tracks=objects), t + ROOM_EMPTY_S + 1.0)
    assert not room.exists()
    tracker.slots[-1] = None                                       # a slot free: only objects there, the room is kept
    objects[-1] = None
    svc._keep_room(T(tracks=objects), t + ROOM_EMPTY_S + 2.0)
    svc._keep_room(T(tracks=objects), t + 2 * ROOM_EMPTY_S + 3.0)
    assert room.exists()


def test_the_room_is_not_kept_on_the_first_frame_after_a_reset(tmp_path):
    """ROOM_EMPTY_S counts from the end of the warm-up, not through it: whoever walked in during the warm-up was written
    on its first frame after, before he could move and get a track (review 02-11)."""
    from collectionkit_sensors.mid360_service import ROOM_EMPTY_S
    cfg = parse_config(json.loads(json.dumps(DESK_ETALAGE)))
    room = tmp_path / "mid360_room_test.npz"
    src = ClockSource(SimMid360(cfg.mount, cfg.screen, None, rays=20000, seed=9))
    svc = Mid360Service(cfg, src, "test", osc=Osc(), telemetry=Telemetry("", "mid360"), room_file=room)

    def run(t0, t1):
        t = t0
        while t < t1:
            src.t = t; svc.step(t); t += 0.1

    run(0.0, 7.5)                                                  # nobody for 4.5 s, not kept yet
    assert not room.exists()
    svc.background_reset(7.5)
    warmed = 7.5 + svc.pipeline.background.warmup
    run(7.5, warmed + 0.5)
    assert not svc.pipeline.background.learning(warmed + 0.5) and not room.exists()
    run(warmed + 0.5, warmed + ROOM_EMPTY_S + 0.5)
    assert room.exists()


def test_an_arm_a_step_or_a_camera_that_cannot_tell_ends_the_object_at_once():
    """Anything that may be a person wins: an arm (FURNITURE_ARM_POINTS: not the few points a thinned chair grows), a step,
    a camera head near the projected head, a body taller than FURNITURE_MAX_H, and a camera that cannot tell (the pose
    looked elsewhere; no fresh observation for longer than a stall, FURNITURE_STALL_S) end it at once, and the count
    starts again."""
    import math
    from types import SimpleNamespace as T
    from collectionkit_sensors.mid360_service import (FURNITURE_ARM_POINTS, FURNITURE_MAX_H, FURNITURE_S,
                                                      FURNITURE_STALL_S, FURNITURE_STILL_M)
    cfg, proj = _furniture_service()
    svc = Mid360Service(cfg, ClockSource(SimMid360(cfg.mount, cfg.screen, None, rays=2000, seed=1)), "test", osc=Osc(),
                        telemetry=Telemetry("", "mid360"))
    chair = T(id=7, x=0.1, y=0.8, body=T(height=1.15, arms=[]))
    clock = {"t": 10.0}

    def look(dt=0.125, cam=True, **kw):
        clock["t"] = t = round(clock["t"] + dt, 6)
        if cam:
            svc._on_camera(_cam(t - 0.02, proj, **kw), t - 0.02)
        return svc._furniture([None, chair], t)

    def count():
        n = 1
        while look() != {7}:
            n += 1
            assert n < 100
        return n

    assert count() == math.ceil(FURNITURE_S / 0.125) + 1
    chair.body.arms = [T(points=FURNITURE_ARM_POINTS - 1)]
    assert look() == {7}                                           # a few points sticking out (thinned chair): no arm
    chair.body.arms = [T(points=FURNITURE_ARM_POINTS)]
    assert look() == set()                                         # an arm
    chair.body.arms = []
    assert count() == math.ceil(FURNITURE_S / 0.125) + 1           # counted from the start again
    chair.x += 0.5 * FURNITURE_STILL_M
    assert look() == {7}                                           # it wanders a little: still
    chair.x += FURNITURE_STILL_M
    assert look() == set()                                         # a step
    count()
    assert look(head=(chair.x, chair.y, 1.04)) == set()            # a camera head there
    count()
    assert look(dt=0.375, cam=False) == {7}                        # a camera stall: it stays hidden ...
    assert look(dt=FURNITURE_STALL_S, cam=False) == set()          # ... for FURNITURE_STALL_S at most
    count()
    chair.body.height = FURNITURE_MAX_H + 0.01
    assert look() == set()                                         # taller than an object: a person, in the dark too
    chair.body.height = 1.15
    count()
    assert look(crop=(0, 0, 300, 300)) == set()                    # the pose ran in a crop elsewhere
    count()
    assert svc._furniture([None, None], clock["t"] + 0.1) == set() and not svc._furn     # the track ended


def test_the_cursor_calibration_fits_an_affine_correction_from_nine_dots():
    """Titus 19-10: calibrate 1:1 on the screen itself, without clicking: the uncorrected cursor per dot."""
    from collectionkit_sensors.mid360_service import CursorCal
    rng = np.random.default_rng(6)
    A_true = np.array([[0.9, 0.05, 0.08], [-0.03, 1.1, -0.06]])       # what the geometry does to the cursor
    Ainv = np.linalg.inv(np.r_[A_true, [[0, 0, 1]]])[:2]
    cc, t = CursorCal(), 0.0
    for v in (0.1, 0.5, 0.9):
        for u in (0.1, 0.5, 0.9):
            cc.begin((u, v))
            seen = Ainv @ np.array([u, v, 1.0])                          # the measured cursor for that dot
            for k in range(40):
                t += 0.05
                cc.observe(t, seen + rng.normal(0, 0.005, 2))
            assert cc.end(t).startswith("cursor: punt")
    r = cc.fit()
    assert r["samples"] == 9 and r["after"] < 0.01 < r["before"]
    assert np.allclose(np.array(r["affine"]), A_true, atol=0.02)
    cc.begin((0.5, 0.5))                                                # a wandering cursor is not taken
    for k in range(40):
        t += 0.05
        cc.observe(t, (0.3 + 0.01 * k, 0.5))
    assert cc.end(t).startswith("niet stil")


def test_the_cursor_correction_moves_the_cursor_and_keeps_the_uncorrected_one(tmp_path):
    cfg = parse_config(DESK_ETALAGE)
    svc, _, _, t = run(cfg, "point-seated", 4.0)
    assert svc.arms.correction is None
    svc.cursorcal.result = {"affine": [[1.0, 0.0, 0.1], [0.0, 1.0, -0.05]], "samples": 9, "before": 0.1, "after": 0.01, "perDot": []}
    svc.config_path = tmp_path / "mid360.test.json"
    svc.config_path.write_text(json.dumps(DESK_ETALAGE), encoding="utf-8")
    svc.cursor_save(t)
    assert json.loads(svc.config_path.read_text(encoding="utf-8"))["cursor"]["affine"][0][2] == 0.1
    assert svc._current_config()["cursor"] == {"affine": [[1.0, 0.0, 0.1], [0.0, 1.0, -0.05]]}
    assert parse_config(json.loads(svc.config_path.read_text(encoding="utf-8"))).cursor_affine is not None
    from collectionkit_sensors.arm_gestures import ArmIntents
    from collectionkit_sensors.pointcloud import Arm, Body
    arms = ArmIntents(cfg.screen, cfg.gestures)
    body = Body(0.0, 1.0, 1.3, np.array([0.0, 1.0, 1.2]), [Arm(1, np.array([0.2, 1.0, 1.1]), np.array([0.05, 0.6, 1.15]), 0.45, 0.4, 60)], 400)
    uv0, _ = arms._observe(body, body.arms[0])
    arms.correction = np.array([[1.0, 0.0, 0.1], [0.0, 1.0, -0.05]])
    arm = Arm(1, np.array([0.2, 1.0, 1.1]), np.array([0.05, 0.6, 1.15]), 0.45, 0.4, 60)
    uv1, _ = arms._observe(body, arm)
    assert uv0 is not None and uv1 is not None
    assert abs(uv1[0] - min(1.0, uv0[0] + 0.1)) < 1e-9 and abs(uv1[1] - max(0.0, uv0[1] - 0.05)) < 1e-9
    assert np.allclose(arm.uv0, uv0)                                    # what the calibration fits on
    svc.cursor_reset(t)
    assert svc.arms.correction is None and "cursor" not in svc._current_config()
    arms.correction = np.array([[1.0, 0.0, 0.6], [0.0, 1.0, 0.0]])    # way off the screens ...
    arm = Arm(1, np.array([0.2, 1.0, 1.1]), np.array([0.05, 0.6, 1.15]), 0.45, 0.4, 60)
    assert arms._observe(body, arm)[0] is None
    svc.take_event(t, "start", {"label": "cursor-ijk", "target": [0.9, 0.5], "script": "cursor-ijken", "index": 0})
    assert svc.arms.margin_extra > 0.3                                # ... still counts during a cursor-ijk dot
    arms.margin_extra = svc.arms.margin_extra
    assert arms._observe(body, arm)[0] is not None
    svc.take_event(t + 4.0, "end", {})
    assert svc.arms.margin_extra == 0.0


def test_the_end_of_a_script_stops_the_direction_pages_recording(tmp_path):
    """Server side, so that a page loaded before the service restarted cannot leave the recording on (19-10)."""
    svc, _, _, t = run(parse_config(DESK_ETALAGE), None, 0.3)
    svc.camcal.on = True
    svc.record_start(t, "regie: ijken-camera", tmp_path / "a")
    assert svc.end_script(t, "ijken-camera") == str(tmp_path / "a") and svc.session is None and not svc.camcal.on
    svc.record_start(t, "met de hand", tmp_path / "b")                 # started by hand: stays on
    assert svc.end_script(t, "montage") is None and svc.session is not None
    svc.record_stop(t)
    assert svc.state()["boot"] == svc.boot


def test_the_take_leeg_learns_the_room_again_and_forgets_the_tracks():
    svc, _, _, t = run(parse_config(DESK_ETALAGE), "browse-seated", 3.0)
    bg, tracker = svc.pipeline.background, svc.pipeline.tracker
    svc.take_event(t, "start", {"label": "leeg", "script": "montage", "index": 1})
    assert svc.pipeline.background is not bg and svc.pipeline.tracker is not tracker
    assert all(s is None for s in svc.pipeline.tracker.slots)


def test_a_touch_takes_the_best_seen_arm_not_the_engaged_chair():
    from types import SimpleNamespace as NS
    from collectionkit_sensors.pointcloud import Arm
    svc, _, _, t = run(parse_config(DESK_ETALAGE), None, 0.3)
    chair = NS(body=NS(x=-0.3, y=0.84, arms=[Arm(-1, np.zeros(3), np.array([-0.46, 1.07, 0.91]), 0.4, 0.1, 4)]))
    titus = NS(body=NS(x=-1.5, y=0.77, arms=[Arm(1, np.zeros(3), np.array([-0.71, 0.52, 1.0]), 0.8, 0.6, 309),
                                             Arm(-1, np.zeros(3), np.array([-1.6, 0.8, 0.8]), 0.3, 0.0, 40)]))
    svc.take = {"label": "raak-midden"}
    svc._touch_buf.clear()
    svc._collect_lidar(NS(tracks=[chair, None, titus]), chair, t)
    assert len(svc._touch_buf) == 1
    assert np.allclose(svc.cfg.mount.to_world(svc._touch_buf[0][1]), [-0.71, 0.52, 1.0], atol=1e-6)
    svc._collect_lidar(NS(tracks=[chair]), chair, t)                    # only a 4-point 'arm': no touch
    assert len(svc._touch_buf) == 1


def test_saving_blocks_keeps_the_rest_of_the_file_as_written(tmp_path):
    from collectionkit_sensors.mid360_service import save_config_blocks
    text = ('{\n  "schema": 1,\n  "_mount": "a comment",\n  "mount": { "preset": "domeDown", "position": [0.0, 0.0, 2.4] },\n'
            '  "body": { "armRadius": 0.26,\n            "deskZ": 0.75 },\n  "zone": { "halfWidth": 0.8 }\n}\n')
    path = tmp_path / "mid360.test.json"
    path.write_text(text, encoding="utf-8")
    save_config_blocks(path, {"mount": {"rows": [[0, 1, 0], [0, 0, 1], [-1, 0, 0]], "t": [0, 0, 2.26]},
                              "body": {"eyeForward": 0.05}, "projection": None})
    out = path.read_text(encoding="utf-8")
    assert '  "_mount": "a comment",\n  "mount": {"rows": [[0, 1, 0], [0, 0, 1], [-1, 0, 0]], "t": [0, 0, 2.26]},\n' in out
    assert '  "zone": { "halfWidth": 0.8 }' in out and out.startswith('{\n  "schema": 1,\n')
    data = json.loads(out)
    assert data["body"] == {"armRadius": 0.26, "deskZ": 0.75, "eyeForward": 0.05} and data["projection"] is None
    assert list(data)[-1] == "projection" and len(out.splitlines()) == 8


def test_the_link_asks_for_the_imu_while_the_points_already_flow():
    from collectionkit_sensors.mid360_service import LidarLink
    link = LidarLink(parse_config({"lidar": {"imu": True}}))
    assert link.due(last_packet=99.9, now=100.0)                    # points flow, IMU not asked for yet
    link.last_try, link.attempts = 100.0, 1
    assert not link.due(99.9, 105.0)                                # not again within 10 s
    assert link.due(109.9, 110.5)
    link.imu_configured = True
    assert not link.due(119.9, 120.5)                               # points flow and the IMU is on: nothing to do
    assert link.due(100.0, 120.5)                                   # silent for 20 s: find it again
    no_imu = LidarLink(parse_config({"lidar": {"imu": False}}))
    assert not no_imu.due(99.9, 100.0) and no_imu.due(0.0, 100.0)
    link = LidarLink(parse_config({"lidar": {"imu": True}}))
    link.attempts = LidarLink.IMU_TRIES                             # a lidar that keeps refusing: stop asking
    assert not link.due(99.9, 100.0)


def test_the_fast_paths_find_the_same_groups_and_rows():
    from collectionkit_sensors import pointcloud as pc
    rng = np.random.default_rng(7)
    for n in (5, 120, 401, 900, 2500):
        for spread in (0.04, 0.3, 1.5):
            p = rng.normal(0, spread, (n, 3))
            cells = pc._components_cells(p, 0.18)
            old_max, pc.DENSE_MAX = pc.DENSE_MAX, 10 ** 9
            try:
                dense = pc._components(p, 0.18)
            finally:
                pc.DENSE_MAX = old_max
            assert sorted(tuple(sorted(g.tolist())) for g in dense) == sorted(tuple(g.tolist()) for g in cells)
            assert [int(g.min()) for g in dense] == [int(g[0]) for g in cells]          # groups in the same order
    p = rng.normal(0, 0.3, (300, 3))
    assert all(np.array_equal(a, b) for a, b in zip(pc._components(p, 0.18), pc._components(p, 0.18)))
    rows = np.round(rng.normal(0, 0.5, (500, 3)), 3)
    rows[250:260] = rows[10:20]                                                     # duplicates: the first one wins
    want = rows[rng.integers(0, 500, 80)]
    assert pc._first_rows(rows, want) == [int(np.argmin(np.abs(rows - w).sum(axis=1))) for w in want]


def test_the_arm_line_is_unchanged_up_to_its_candidate_cap():
    from collectionkit_sensors import pointcloud as pc
    rng = np.random.default_rng(8)
    shoulder = np.array([0.19, 0.0, 1.4])
    q = shoulder + np.c_[rng.uniform(0, 0.6, 500), rng.normal(0, 0.03, 500), rng.normal(0, 0.03, 500)]
    a = pc._arm_line(q, shoulder)
    old, pc.ARM_CANDIDATES = pc.ARM_CANDIDATES, 10 ** 9
    try:
        b = pc._arm_line(q, shoulder)
    finally:
        pc.ARM_CANDIDATES = old
    assert np.array_equal(a[0], b[0]) and np.array_equal(a[1], b[1])


def test_thinning_keeps_its_share_and_the_same_points_for_the_same_frame():
    from collectionkit_sensors.pointcloud import thin
    rng = np.random.default_rng(4)
    xyz, times = rng.normal(size=(20000, 3)), np.arange(20000, dtype=float)
    a, ta = thin(xyz, times, 0.4, 123_456_789_000)
    b, tb = thin(xyz, times, 0.4, 123_456_789_000)
    c, _ = thin(xyz, times, 0.4, 123_556_789_000)
    assert len(a) == pytest.approx(8000, rel=0.03) and np.array_equal(a, b) and np.array_equal(ta, tb)
    assert not np.array_equal(a, c[:len(a)])                       # the next frame keeps other points
    assert thin(xyz, None, 1.0, 1)[0] is xyz                        # keep 1: untouched


def test_thinning_the_foreground_leaves_the_room_learning_from_every_point():
    from collectionkit_sensors.pointcloud import Background, Pipeline, Roi
    from collectionkit_sensors.pointcloud import Mount as M
    rng = np.random.default_rng(3)
    mount, roi = M.axis_to_street_cable_up(0.0, 0.0, 2.4), Roi((-2, 2), (0.1, 3.0), (0.05, 2.3))
    frames = [rng.uniform([-1.5, 0.2, 0.1], [1.5, 2.8, 2.2], (3000, 3)) for _ in range(30)]
    a, b = Pipeline(mount, roi, Background(roi)), Pipeline(mount, roi, Background(roi))
    for k, w in enumerate(frames):
        s = mount.to_sensor(w)
        ra = a.process(s, 0.1 * k)
        rb = b.process(s, 0.1 * k, thin_keep=0.5, seed=1000 + k)
    assert np.array_equal(a.background.occ, b.background.occ)                     # the room saw every point
    assert rb.foreground.sum() <= ra.foreground.sum() and np.all(rb.foreground <= ra.foreground)
    again = Pipeline(mount, roi, Background(roi))
    for k, w in enumerate(frames):
        rc = again.process(mount.to_sensor(w), 0.1 * k, thin_keep=0.5, seed=1000 + k)
    assert np.array_equal(rc.foreground, rb.foreground)                            # the same seed, the same points


def test_thin_where_is_read_written_and_old_configs_thin_before():
    assert parse_config({"thin": {"keep": 0.5}}).thin_where == "before"
    assert parse_config({"thin": {"keep": 0.5, "where": "foreground"}}).thin_where == "foreground"
    with pytest.raises(ValueError):
        parse_config({"thin": {"where": "after"}})
    svc, _, _, _ = run(parse_config({**DESK_ETALAGE, "thin": {"keep": 0.5, "where": "foreground"}}), "browse-seated", 2.0)
    assert svc._current_config()["thin"] == {"keep": 0.5, "where": "foreground"}


def test_the_live_switch_for_the_density(tmp_path):
    cfg = parse_config({**DESK_ETALAGE, "thin": {"keep": 0.4}})
    assert cfg.thin_keep == 0.4
    svc, _, _, t = run(cfg, None, 0.5)
    assert svc.state()["thin"] == 0.4 and svc._current_config()["thin"] == {"keep": 0.4, "where": "before"}
    assert svc.set_thin(t, 1.0) == {"keep": 1.0} and svc._current_config()["thin"] == {"keep": 1.0, "where": "before"}
    svc.session = object()                                          # a recording runs: no switching
    with pytest.raises(RuntimeError):
        svc.set_thin(t, 0.4)


@pytest.mark.parametrize("scenario", ["point-seated", "browse-seated", "zoom-seated"])
def test_seated_close_with_the_axis_level(scenario, tmp_path):
    """The same seated arms 0.9 m from the monitor instead of 2 m: the lidar above the monitor sees them
    like the etalage lidar sees someone standing ~1.4 m from the glass."""
    from collectionkit_sensors.mid360_sim import SCENARIOS
    spec = json.loads(json.dumps(SCENARIOS[scenario]))
    for person in spec["persons"]:
        for key in person["keys"]:
            key[2] = 0.9
    path = tmp_path / f"{scenario}-dichtbij.json"
    path.write_text(json.dumps(spec), encoding="utf-8")
    cfg = parse_config(DESK_ETALAGE)
    from collectionkit_sensors.calibration import fov_coverage
    assert fov_coverage(cfg.mount, (0.8, 0.3, 1.4))["ok"]
    svc, _, osc, _ = run(cfg, str(path), 9.0)
    assert {"engaged", "active"} & {b[0] for a, b in addresses(osc, "/engage/state")}
    grabs = [b[0] for a, b in addresses(osc, "/intent/grab")]
    if scenario == "point-seated":
        assert ("/hand/0/present", [1]) in addresses(osc, "/hand/0/present") and not grabs
    elif scenario == "browse-seated":
        assert grabs[:4] == [1, 0, 1, 0]
    else:
        assert ("/intent/zoom_active", [1]) in addresses(osc, "/intent/zoom_active")


@pytest.mark.parametrize("scenario", ["point-seated", "browse-seated", "zoom-seated"])
def test_seated_at_the_desk(scenario):
    svc, _, osc, _ = run(parse_config(DESK), scenario, 9.0)
    assert {"engaged", "active"} & {b[0] for a, b in addresses(osc, "/engage/state")}
    grabs = [b[0] for a, b in addresses(osc, "/intent/grab")]
    if scenario == "point-seated":
        assert ("/hand/0/present", [1]) in addresses(osc, "/hand/0/present") and not grabs   # pointing, no false grab
    elif scenario == "browse-seated":
        assert grabs[:4] == [1, 0, 1, 0]
    else:
        assert ("/intent/zoom_active", [1]) in addresses(osc, "/intent/zoom_active")
        assert max(b[0] for a, b in addresses(osc, "/intent/zoom") if a == "/intent/zoom") > 1.2
