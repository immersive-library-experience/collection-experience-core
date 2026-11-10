"""Camera rays x lidar depth, on the simulator's seated person and a virtual camera whose truth is known."""
import math

import numpy as np
import pytest

from collectionkit_sensors.calibration import camera_matrix, look_at
from collectionkit_sensors.camera_arms import JOINTS, CamPerson, Joint
from collectionkit_sensors.fusion3d import BodyFusion, FusionConfig
from collectionkit_sensors.mid360_sim import ArmPose, SimMid360, SimPerson, _hand_on_ray, levels
from collectionkit_sensors.pointcloud import BodyModel, Mount, Screen, measure

MOUNT = Mount.dome_down(0.0, 0.0, 2.4)
SCREEN = Screen(-0.3, 0.3, 1.0, 1.35)
K = camera_matrix(1920, 1080, 70.0)
CAMERA = look_at(K, (0.35, 0.05, 2.35), (0.0, 2.0, 1.1))
CAMERA.mount_hash = "m1"


def joints_of(p: SimPerson) -> dict[str, np.ndarray]:
    """The true joints of the simulator's person (its arms are straight lines shoulder -> fingertip)."""
    s = p.height / 1.75
    lv = levels(p)
    eye = np.array([p.x, p.y - 0.08, lv["head"]])
    out = {"nose": np.array([p.x, p.y - 0.12, lv["head"] - 0.02]),
           "l_eye": eye + [-0.03, 0, 0.02], "r_eye": eye + [0.03, 0, 0.02],
           "l_ear": np.array([p.x - 0.08, p.y - 0.02, lv["head"]]), "r_ear": np.array([p.x + 0.08, p.y - 0.02, lv["head"]]),
           "l_hip": np.array([p.x - 0.1, p.y, lv["hip"]]), "r_hip": np.array([p.x + 0.1, p.y, lv["hip"]])}
    for key, side, pose in (("r", 1, p.right), ("l", -1, p.left)):
        sh = np.array([p.x + side * 0.19 * s, p.y, lv["shoulder"]])
        if pose.mode == "rest":
            tip = (np.array([p.x + side * 0.20 * s, p.y - 0.28, 0.45 + 0.16]) if p.seated
                   else np.array([p.x + side * 0.24 * s, p.y, 0.45 * p.height]))
        else:
            tx, tz = SCREEN.point(pose.u, pose.v)
            tip = _hand_on_ray(eye, np.array([tx, 0.0, tz]), sh, 0.62 * s * (0.72 + 0.28 * p.push[side]))
        d = (tip - sh) / np.linalg.norm(tip - sh)
        wrist = tip - d * 0.17 * s                            # as the offline synthetic camera (AI/gesture/synth.py)
        out.update({f"{key}_shoulder": sh, f"{key}_elbow": sh + 0.5 * (wrist - sh), f"{key}_wrist": wrist,
                    f"{key}_index": tip})
    return out


def camera_person(truth: dict[str, np.ndarray], rng, noise=1.5) -> CamPerson:
    names = list(truth)
    px, _ = CAMERA.project(np.array([truth[n] for n in names]))
    joints = {n: Joint(float(x + rng.normal(0, noise)), float(y + rng.normal(0, noise)), 0.9) for n, (x, y) in zip(names, px)}
    xs, ys = px[:, 0], px[:, 1]
    return CamPerson(joints, 0.9, (xs.min(), ys.min(), xs.max(), ys.max()))


def lidar_view(person: SimPerson, t: float, seed: int = 1):
    sim = SimMid360(MOUNT, SCREEN, None, rays=20000, seed=seed)
    sim.set_manual(person)
    w = MOUNT.to_world(sim.frame(t).astype(np.float64))
    near = (np.hypot(w[:, 0] - person.x, w[:, 1] - person.y) < 0.9) & (w[:, 2] > 0.25)
    pts = w[near]
    body = measure(pts, BodyModel(scale_override=1.0), np.full(len(pts), t))
    return body


def run(person: SimPerson, frames: int = 6, proj=CAMERA, mount_hash="m1"):
    rng = np.random.default_rng(5)
    fusion = BodyFusion(proj, FusionConfig(), mount_hash, lidar_origin=MOUNT.t)
    out = None
    for k in range(frames):
        t = 0.1 * k
        fusion.update_lidar(lidar_view(person, t, seed=k + 1), t)
        out = fusion.update_camera(camera_person(joints_of(person), rng), t, t)
    return fusion, out


def test_a_pointing_fingertip_lands_where_it_is():
    person = SimPerson("A", 0.0, 2.0, seated=True, right=ArmPose("point", 0.3, 0.4))
    fusion, (body, ext) = run(person)
    truth = joints_of(person)["r_index"]
    right = next(a for a in body.arms if a.side == 1)
    assert fusion.mode == "fused" and np.linalg.norm(right.hand - truth) < 0.08
    assert 1 in ext and 0.2 < ext[1] < 0.8                   # the push stays the lidar's hand-to-eye distance


def test_a_hand_resting_on_the_lap_is_not_put_on_the_chest():
    person = SimPerson("A", 0.0, 2.0, seated=True)
    fusion, (body, _) = run(person)
    truth = joints_of(person)
    left = next((a for a in body.arms if a.side == -1), None)
    assert left is not None and np.linalg.norm(left.hand - truth["l_index"]) < 0.15
    assert left.hand[2] < 0.8                                 # on the lap, not up on the torso


def test_a_projection_for_another_mount_is_not_used():
    person = SimPerson("A", 0.0, 2.0, seated=True, right=ArmPose("point", 0.3, 0.4))
    fusion, (body, _) = run(person, frames=2, mount_hash="other")
    assert fusion.mode == "lidar" and not fusion.valid and body is not None


def test_the_crop_and_the_person_follow_the_lidar():
    person = SimPerson("A", 0.0, 2.0, seated=True)
    fusion = BodyFusion(CAMERA, FusionConfig(), "m1", lidar_origin=MOUNT.t)
    box = fusion.focus_box((0.0, 2.0), 1.33, 1920, 1080)
    head_px, _ = CAMERA.project(joints_of(person)["nose"])
    assert box is not None and box[0] < head_px[0, 0] < box[2] and box[1] < head_px[0, 1] < box[3]
    rng = np.random.default_rng(1)
    me = camera_person(joints_of(person), rng)
    other = camera_person(joints_of(SimPerson("B", 1.2, 3.0, seated=True)), rng)
    assert fusion.choose_person([other, me], (0.0, 2.0), 1.33) is me

def test_a_hand_behind_the_glass_is_dropped():
    """19-10: along the camera's steep ray a depth error is a height error; 'bone' put hands behind the glass."""
    from collectionkit_sensors.fusion3d import Lifted
    person = SimPerson("A", 0.0, 2.0, seated=True, right=ArmPose("point", 0.3, 0.4))
    fusion, _ = run(person, frames=3)
    inner = fusion.lift

    def behind(cam_person, pts, t, lidar):
        out = inner(cam_person, pts, t, lidar)
        for j in ("r_index", "r_wrist"):
            if out[j].xyz is not None:
                out[j] = Lifted(out[j].xyz * [1, 0, 1] + [0, -0.12, 0], "bone")
        return out
    fusion.lift = behind
    fusion._on_lidar_hand = lambda *a, **k: None
    body, _ = fusion.update_camera(camera_person(joints_of(person), np.random.default_rng(2)), 0.3, 0.3)
    assert all(a.side != 1 for a in body.arms)
    assert next(r for r in fusion.last_arms if r["side"] == 1)["depthSource"] == "behind-glass"
