"""The camera source with a made-up camera and a made-up pose model: no MediaPipe, no device."""
import math
import time

import numpy as np
import pytest

from collectionkit_sensors.camera_arms import (CamObs, CamPerson, CameraArms, CameraConfig, Joint, JOINTS,
                                               obs_from_row, obs_to_row)


class FakeCapture:
    def __init__(self, w=320, h=240, stop_after=None):
        self.w, self.h, self.n, self.stop_after = w, h, 0, stop_after

    def read(self):
        time.sleep(0.01)
        self.n += 1
        if self.stop_after is not None and self.n > self.stop_after:
            return False, None
        return True, np.full((self.h, self.w, 3), self.n % 255, np.uint8)

    def release(self):
        pass


class FakePose:
    """A person in the middle of whatever image comes in; `cost` seconds per call."""

    def __init__(self, model=None, video=True, cost=0.0):
        self.name, self.cost, self.calls = model or "fake", cost, 0

    def __call__(self, img, crop, ts_ms=None):
        self.calls += 1
        if self.cost:
            time.sleep(self.cost)
        h, w = img.shape[:2]
        joints = {n: Joint(w / 2 + (5 if n.startswith("l_") else -5), h / 2, 0.9) for n in JOINTS}
        return [CamPerson(joints, 0.9, (w / 2 - 20, h / 2 - 40, w / 2 + 20, h / 2 + 40))]


def wait_for(pred, timeout=3.0):
    end = time.time() + timeout
    while time.time() < end:
        if pred():
            return True
        time.sleep(0.01)
    return False


def test_latest_gives_each_observation_once_with_the_rotated_size():
    cam = CameraArms(CameraConfig(rotation="cw", latency_s=0.05), capture_factory=FakeCapture,
                     pose_factory=lambda model=None, video=True: FakePose(model))
    try:
        assert wait_for(lambda: cam.stats()["fps"] > 0)
        obs = None
        assert wait_for(lambda: (obs := cam.latest()) is not None)
        obs = obs or cam.latest()
        got = []
        assert wait_for(lambda: got.append(cam.latest()) or any(o is not None for o in got))
        o = next(x for x in got if x is not None)
        assert (o.width, o.height) == (240, 320)                 # rotated a quarter turn
        assert o.t == pytest.approx(o.t_read - 0.05) and o.persons and o.persons[0].xy("l_wrist") is not None
        s = cam.stats()
        assert s["alive"] and s["found"] == 1.0 and s["rotation"] == "cw"
    finally:
        cam.close()


def test_idle_slows_the_pose_down():
    poses = []

    def factory(model=None, video=True):
        poses.append(FakePose(model))
        return poses[-1]
    cam = CameraArms(CameraConfig(idle_hz=4.0), capture_factory=FakeCapture, pose_factory=factory)
    try:
        assert wait_for(lambda: poses and poses[-1].calls > 5)
        cam.set_idle(True)
        n0 = poses[-1].calls
        time.sleep(1.0)
        assert poses[-1].calls - n0 <= 6                         # ~4 a second instead of ~60
    finally:
        cam.close()


def test_a_camera_that_stops_is_opened_again():
    caps = []

    def factory():
        caps.append(FakeCapture(stop_after=5 if not caps else None))
        return caps[-1]
    cfg = CameraConfig(reopen_s=0.5)
    cam = CameraArms(cfg, capture_factory=factory, pose_factory=lambda model=None, video=True: FakePose(model))
    try:
        assert wait_for(lambda: cam.reopens >= 1, timeout=5.0)
        assert wait_for(lambda: caps[-1].n > 5)
        assert "reopening" in cam.stats()["lastError"]
    finally:
        cam.close()


def test_a_read_that_hangs_is_logged_as_a_stall(monkeypatch, caplog):
    """25-10: the keypoints stood still for ~5 s with nothing in the log; a read that hangs never reached the reopen check."""
    import collectionkit_sensors.camera_arms as ca
    monkeypatch.setattr(ca, "STALL_S", 0.2)

    class Hangs(FakeCapture):
        def read(self):
            if self.n == 3:
                time.sleep(0.3)
            return super().read()
    cam = CameraArms(CameraConfig(), capture_factory=Hangs, pose_factory=lambda model=None, video=True: FakePose(model))
    try:
        assert wait_for(lambda: cam.stats()["stalls"] >= 1)
        assert cam.stats()["lastError"].startswith("read took") and cam.reopens == 0
        assert any("stall 1" in r.getMessage() for r in caplog.records)
    finally:
        cam.close()


def test_a_slow_full_model_falls_back_to_lite():
    made = []

    def factory(model=None, video=True):
        made.append(model)
        return FakePose(model, cost=0.03)
    cam = CameraArms(CameraConfig(model="full", fallback_ms=10.0), capture_factory=FakeCapture, pose_factory=factory)
    cam.fallback_hold_s = 0.3
    try:
        assert wait_for(lambda: cam.model == "lite" and "lite" in made, timeout=4.0)
    finally:
        cam.close()


def test_the_preview_is_a_small_jpeg_only_when_asked_for():
    cam = CameraArms(CameraConfig(preview=True, preview_width=160), capture_factory=FakeCapture,
                     pose_factory=lambda model=None, video=True: FakePose(model))
    try:
        assert wait_for(lambda: cam.preview_jpeg() is not None)
        jpeg, seq = cam.preview_jpeg()
        assert jpeg[:2] == b"\xff\xd8" and seq > 0
    finally:
        cam.close()
    off = CameraArms(CameraConfig(), capture_factory=FakeCapture, pose_factory=lambda model=None, video=True: FakePose(model))
    try:
        assert wait_for(lambda: off.stats()["fps"] > 0) and off.preview_jpeg() is None
    finally:
        off.close()


def test_only_the_tall_person_boxes_get_the_whole_body_model():
    from collectionkit_sensors.camera_arms import RtmwPose
    boxes = np.array([[100, 300, 160, 600],      # a poster on the wall: 300 px of a 1.400 px user
                      [800, 200, 1600, 1600],    # the user
                      [1700, 500, 2100, 1300]])  # someone half as tall, behind
    kept = RtmwPose.keep_boxes(boxes, 2)
    assert kept.tolist() == [[800, 200, 1600, 1600], [1700, 500, 2100, 1300]]
    assert RtmwPose.keep_boxes(boxes, 1).tolist() == [[800, 200, 1600, 1600]]
    assert RtmwPose.keep_boxes(boxes[:1], 2).tolist() == [[100, 300, 160, 600]]       # alone it stays


def test_the_hand_model_runs_only_when_wanted():
    from collectionkit_sensors.camera_arms import RTMW_BODY, RtmwPose
    calls = []

    def body_model(img, bboxes):
        kp = np.zeros((len(bboxes), 133, 2))
        for i, b in enumerate(bboxes):
            kp[i, :, 0], kp[i, :, 1] = (b[0] + b[2]) / 2, (b[1] + b[3]) / 2
            kp[i, RTMW_BODY["l_elbow"]] += (40, 0)
            kp[i, RTMW_BODY["l_wrist"]] += (80, -20)
            kp[i, RTMW_BODY["r_wrist"]] += (-80, -20)
        return kp, np.full((len(bboxes), 133), 0.9)

    def hand_model(img, bboxes):
        calls.append(len(bboxes))
        return np.zeros((len(bboxes), 21, 2)), np.full((len(bboxes), 21), 0.95)

    pose = RtmwPose.__new__(RtmwPose)
    pose.det = lambda img: np.array([[800, 200, 1600, 1600], [100, 300, 160, 600]], dtype=float)
    pose.pose, pose.hand, pose.name, pose.num_poses, pose.hands_wanted = body_model, hand_model, "rtmw-test", 2, False
    img = np.zeros((2160, 3840, 3), np.uint8)
    persons = pose(img, None)
    assert len(persons) == 1 and not persons[0].refined and calls == []
    assert pose.last == {"boxes": 2, "kept": 1, "hands": 0}
    pose.hands_wanted = True
    persons = pose(img, None)
    assert calls == [2] and set(persons[0].refined) == {"l", "r"} and pose.last["hands"] == 2
    assert persons[0].hands["r"][8, 2] == 0.9 and persons[0].joints["r_index"].visibility == 0.9   # the body model's stay


def test_set_hands_reaches_the_model_and_the_stats():
    class HandPose(FakePose):
        hands_wanted = True

        def __call__(self, img, crop, ts_ms=None):
            self.last = {"boxes": 2, "kept": 1, "hands": 2 if self.hands_wanted else 0}
            return super().__call__(img, crop, ts_ms)

    made = []
    cam = CameraArms(CameraConfig(), capture_factory=FakeCapture,
                     pose_factory=lambda model=None, video=True: made.append(HandPose(model)) or made[-1])
    try:
        assert wait_for(lambda: cam.stats()["hands"] == 1.0)
        cam.set_hands(False)
        assert wait_for(lambda: made[0].hands_wanted is False and cam.stats()["hands"] < 0.5)
        assert cam.stats()["skipped"] > 0
        assert 10 < cam.stats()["captureFps"] < 120                         # FakeCapture: a frame per ~10 ms
    finally:
        cam.close()


def _lens():
    from collectionkit_sensors.camera_arms import Lens
    f = 1920 / math.tan(math.radians(50))                                     # a 100 degree lens on 4K
    return Lens(np.array([[f, 0, 1925.0], [0, f, 1075.0], [0, 0, 1]]), np.array([-0.32, 0.11, 0.0008, -0.0005, -0.015]), (3840, 2160))


def test_the_lens_undoes_its_own_distortion():
    lens = _lens()
    rng = np.random.default_rng(4)
    ideal = np.c_[rng.uniform(100, 3740, 200), rng.uniform(100, 2060, 200)]
    seen = lens.distort(ideal, 3840, 2160)
    assert np.abs(seen - ideal).max() > 150                                 # at the edge hundreds of px
    assert np.abs(lens.undistort(seen, 3840, 2160) - ideal).max() < 0.5
    half = lens.undistort(seen / 2, 1920, 1080)                             # the same lens at half the size
    assert np.abs(half - ideal / 2).max() < 0.5
    box = lens.distort_box((200, 100, 3600, 2000), 3840, 2160)
    edge = lens.distort([(1900, 100), (200, 1050)], 3840, 2160)              # barrel: the edge middles bow out
    assert box[1] <= edge[0, 1] and box[0] <= edge[1, 0]


def test_an_observation_goes_to_the_pinhole_image():
    from collectionkit_sensors.camera_arms import Lens, undistort_obs
    lens = _lens()
    ideal = {"nose": (3300.0, 300.0), "l_wrist": (500.0, 1900.0)}
    seen = lens.distort(np.array(list(ideal.values())), 3840, 2160)
    hand = np.c_[lens.distort(np.c_[np.linspace(400, 600, 21), np.full(21, 1950.0)], 3840, 2160), np.full(21, 0.8)]
    p = CamPerson({n: Joint(float(x), float(y), 0.7) for n, (x, y) in zip(ideal, seen)}, 0.9, (300.0, 200.0, 3500.0, 2100.0),
                  {"l": hand}, {"l": hand.copy()})
    obs = CamObs(1.0, 0.94, 3, 3840, 2160, [p], (0, 0, 3840, 2160), 30.0, "rtmw")
    out = undistort_obs(obs, lens).persons[0]
    for n, (x, y) in ideal.items():
        assert abs(out.joints[n].x - x) < 0.5 and abs(out.joints[n].y - y) < 0.5 and out.joints[n].visibility == 0.7
    assert np.allclose(out.hands["l"][:, 0], np.linspace(400, 600, 21), atol=0.5) and np.allclose(out.refined["l"][:, 2], 0.8)
    assert out.bbox[0] < 300 and out.bbox[3] > 2100                          # the box grows outward with the corners
    cfg = CameraConfig.from_dict({"intrinsics": lens.K.tolist(), "distortion": lens.dist.tolist(), "calibratedSize": [3840, 2160]})
    assert CameraConfig.from_dict(cfg.to_dict()) == cfg and Lens.from_config(cfg).size == (3840, 2160)
    assert Lens.from_config(CameraConfig()) is None
    with pytest.raises(ValueError):
        CameraConfig.from_dict({"distortion": [0.1, 0.2]})


def test_rows_for_the_session_keep_joints_and_hands():
    p = CamPerson({"l_wrist": Joint(10.0, 20.0, 0.8)}, 0.7, (1, 2, 3, 4), {"r": np.c_[np.arange(21) * 7.0, np.arange(21) * 3.0, np.linspace(0.2, 0.9, 21)]})
    obs = CamObs(12.5, 12.44, 7, 1080, 1920, [p], (0, 0, 500, 600), 21.3, "rtmw-performance+hand")
    back = obs_from_row(obs_to_row(obs), 0.06)
    assert back.t == pytest.approx(12.44) and back.crop == (0, 0, 500, 600) and back.model == obs.model
    assert back.persons[0].joints["l_wrist"].visibility == pytest.approx(0.8)
    assert np.allclose(back.persons[0].hands["r"], p.hands["r"], atol=0.051)


def test_the_config_block():
    c = CameraConfig.from_dict({"enabled": True, "rotation": "ccw", "model": "rtmw", "crop": [10, 20, 300, 400],
                                "latencyS": 0.04, "hfovDeg": 68})
    assert c.enabled and c.rotation == "ccw" and c.model == "rtmw" and c.crop == (10, 20, 300, 400)
    assert CameraConfig.from_dict(c.to_dict()) == c
    with pytest.raises(ValueError):
        CameraConfig.from_dict({"rotation": "sideways"})

def test_the_camera_that_gives_the_configured_size_is_taken():
    """21-10: after the USB came loose, index 0 was the laptop's webcam and the 4K camera index 1."""
    from collectionkit_sensors.camera_arms import OpenCvCapture
    cfg = CameraConfig(index=0, width=3840, height=2160)
    seen = {0: (1920, 1080), 1: (3840, 2160), 2: None}
    idx, sizes = OpenCvCapture.pick_index(cfg, lambda i: seen.get(i))
    assert idx == 1 and sizes[0] == (1920, 1080)
    assert OpenCvCapture.pick_index(cfg, lambda i: (3840, 2160) if i == 0 else None)[0] == 0      # as configured
    assert OpenCvCapture.pick_index(cfg, lambda i: (1920, 1080) if i < 2 else None)[0] == 0       # none fits: as configured
