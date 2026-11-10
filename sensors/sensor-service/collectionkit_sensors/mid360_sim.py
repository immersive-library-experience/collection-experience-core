"""A Mid-360 in front of the window, simulated: people as spheres, the street as planes, rays as the
lidar casts them. For building and demonstrating the gesture chain before the unit is on site.

The scene lives in the window frame of pointcloud.py (X right as the visitor sees it, Y out into the
street, Z up). Each frame casts N rays in random directions inside the Mid-360's field of view
(360 degrees around its axis, -7 to +52 degrees off the plane), which is what its non-repeating
pattern looks like over 100 ms; returns get 2 cm range noise and 2 % dropout. The points come out in
the SENSOR frame, so they pass the same mount, background, blobs, bodies and tracks as real ones.

A person is a stack of spheres (legs, torso, head, arms). An arm is either at rest, pointing at a
screen position (eye through hand), or pushed out further along that same line. Scenarios move
people and arms over time; the live view can also hold one person you place and steer by hand.
A seated person (the desk, design camera + lidar §3.5) sits on a chair: seat at 0.45 m, the torso
from the seat, thighs 0.45 m forward, a backrest up to 0.95 m.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from .pointcloud import Mount, Screen

FOV_LOW, FOV_HIGH = math.radians(-7.0), math.radians(52.0)


# ---- people -------------------------------------------------------------------------------------
@dataclass
class ArmPose:
    mode: str = "rest"        # rest | point | push
    u: float = 0.5
    v: float = 0.5


@dataclass
class SimPerson:
    name: str
    x: float
    y: float
    height: float = 1.75
    right: ArmPose = field(default_factory=ArmPose)
    left: ArmPose = field(default_factory=ArmPose)
    push: dict = field(default_factory=lambda: {1: 0.0, -1: 0.0})   # 0 = pointing reach, 1 = fully out
    seated: bool = False


SEAT_Z, THIGH, BACKREST_Z = 0.45, 0.45, 0.95


def levels(p: SimPerson) -> dict[str, float]:
    """Heights of the hips, shoulders and head centre: standing, or seated on a chair (the torso and
    head as long as standing, but starting from the seat)."""
    h = p.height
    if not p.seated:
        return {"hip": 0.52 * h, "shoulder": 0.82 * h, "head": 0.93 * h}
    hip = SEAT_Z + 0.08
    return {"hip": hip, "shoulder": hip + 0.30 * h, "head": hip + 0.41 * h}


def _segment(a: np.ndarray, b: np.ndarray, r: float, step: float | None = None) -> list[tuple[np.ndarray, float]]:
    n = max(2, int(math.ceil(np.linalg.norm(b - a) / (step or r * 0.9))) + 1)
    return [(a + (b - a) * k / (n - 1), r) for k in range(n)]


def _hand_on_ray(eye: np.ndarray, target: np.ndarray, shoulder: np.ndarray, length: float) -> np.ndarray:
    """The point on the ray eye -> target at `length` from the shoulder (the hand of a pointing arm)."""
    d = target - eye
    d = d / np.linalg.norm(d)
    oc = eye - shoulder
    b = float(d @ oc)
    c = float(oc @ oc) - length * length
    disc = b * b - c
    if disc < 0:                       # the line passes further than an arm: point along it anyway
        return shoulder + d * length
    return eye + d * (-b + math.sqrt(disc))


def body_spheres(p: SimPerson, screen: Screen) -> list[tuple[np.ndarray, float]]:
    h = p.height
    s = h / 1.75
    x, y = p.x, p.y
    lv = levels(p)
    hip, shoulder_z, head_z = lv["hip"], lv["shoulder"], lv["head"]
    out: list[tuple[np.ndarray, float]] = []
    for side in (-1, 1):
        if p.seated:                                     # thighs forward on the seat, shins down to the floor
            knee = np.array([x + side * 0.10 * s, y - THIGH, SEAT_Z + 0.05])
            out += _segment(np.array([x + side * 0.10 * s, y, SEAT_Z + 0.05]), knee, 0.075 * s)
            out += _segment(knee, np.array([knee[0], knee[1], 0.06]), 0.06 * s)
        else:
            out += _segment(np.array([x + side * 0.10 * s, y, 0.06]), np.array([x + side * 0.10 * s, y, hip]), 0.07 * s)
    if p.seated:                                         # the chair: seat and backrest behind the person
        for bx in (-0.18, 0.0, 0.18):
            out += _segment(np.array([x + bx, y + 0.20, SEAT_Z]), np.array([x + bx, y + 0.20, BACKREST_Z]), 0.05, step=0.06)
            out.append((np.array([x + bx, y - 0.05, SEAT_Z - 0.03]), 0.08))
    out += _segment(np.array([x, y, hip]), np.array([x, y, shoulder_z - 0.05 * s]), 0.16 * s)
    out.append((np.array([x, y - 0.02, head_z]), 0.11 * s))
    eye = np.array([x, y - 0.08, head_z])
    arm_len = 0.62 * s
    for side, pose in ((1, p.right), (-1, p.left)):
        sh = np.array([x + side * 0.19 * s, y, shoulder_z])
        if pose.mode == "rest":
            # standing: hanging beside the hips; seated: the hands on the thighs
            hand = (np.array([x + side * 0.20 * s, y - 0.28, SEAT_Z + 0.16]) if p.seated
                    else np.array([x + side * 0.24 * s, y, 0.45 * h]))
            out += _segment(sh, hand, 0.045 * s)
        else:
            tx, tz = screen.point(pose.u, pose.v)
            k = 0.72 + 0.28 * p.push[side]           # pointing: elbow bent; pushed: arm straight
            tip = _hand_on_ray(eye, np.array([tx, 0.0, tz]), sh, arm_len * k)
            d = (tip - sh) / np.linalg.norm(tip - sh)
            out += _segment(sh, tip - d * 0.045 * s, 0.045 * s)   # the fingertip, not the hand's middle, is on the ray
    return out


# ---- scenarios ----------------------------------------------------------------------------------
# keyframes per person: [t, x, y, right, left] with an arm as "rest" or [mode, u, v]; positions and
# arm targets move linearly between keyframes, an arm mode changes at its keyframe (a push takes 0.2 s)
SCENARIOS: dict[str, dict] = {
    "walk": {"loop": True, "persons": [{"name": "A", "keys": [
        [0, -3.2, 2.2, "rest", "rest"], [5, 3.2, 2.2, "rest", "rest"], [6, 3.2, 2.2, "rest", "rest"]]}]},
    "approach": {"loop": True, "persons": [{"name": "A", "keys": [
        [0, 0.6, 4.6, "rest", "rest"], [3, 0.3, 1.2, "rest", "rest"], [9, 0.3, 1.2, "rest", "rest"],
        [11, -2.0, 3.5, "rest", "rest"]]}]},
    "point": {"loop": True, "persons": [{"name": "A", "keys": [
        [0, 0.0, 1.5, "rest", "rest"], [1, 0.0, 1.5, ["point", 0.30, 0.40], "rest"],
        [4, 0.0, 1.5, ["point", 0.30, 0.40], "rest"], [4.5, 0.0, 1.5, "rest", "rest"],
        [5.5, 0.0, 1.5, ["point", 0.72, 0.62], "rest"], [8.5, 0.0, 1.5, ["point", 0.72, 0.62], "rest"],
        [9, 0.0, 1.5, "rest", "rest"], [10, 0.0, 1.5, "rest", "rest"]]}]},
    "browse": {"loop": True, "persons": [{"name": "A", "keys": [
        [0, 0.0, 1.4, "rest", "rest"], [1, 0.0, 1.4, ["point", 0.55, 0.5], "rest"],
        [1.8, 0.0, 1.4, ["push", 0.55, 0.5], "rest"], [3.0, 0.0, 1.4, ["push", 0.25, 0.5], "rest"],
        [3.3, 0.0, 1.4, ["point", 0.25, 0.5], "rest"], [4.2, 0.0, 1.4, ["point", 0.45, 0.5], "rest"],
        [4.6, 0.0, 1.4, ["push", 0.45, 0.5], "rest"], [5.8, 0.0, 1.4, ["push", 0.75, 0.5], "rest"],
        [6.1, 0.0, 1.4, ["point", 0.75, 0.5], "rest"], [7.0, 0.0, 1.4, ["point", 0.60, 0.40], "rest"],
        [7.4, 0.0, 1.4, ["push", 0.60, 0.40], "rest"], [7.7, 0.0, 1.4, ["point", 0.60, 0.40], "rest"],
        [8.5, 0.0, 1.4, "rest", "rest"], [9.5, 0.0, 1.4, "rest", "rest"]]}]},
    "zoom": {"loop": True, "persons": [{"name": "A", "keys": [
        [0, 0.0, 1.4, "rest", "rest"], [1, 0.0, 1.4, ["point", 0.55, 0.5], ["point", 0.45, 0.5]],
        [1.6, 0.0, 1.4, ["push", 0.55, 0.5], ["push", 0.45, 0.5]], [3.2, 0.0, 1.4, ["push", 0.75, 0.5], ["push", 0.25, 0.5]],
        [3.6, 0.0, 1.4, ["point", 0.75, 0.5], ["point", 0.25, 0.5]], [4.5, 0.0, 1.4, "rest", "rest"],
        [5.5, 0.0, 1.4, "rest", "rest"]]}]},
    # at the desk: the same arms, seated 2 m from a monitor (design camera + lidar §3.7)
    "point-seated": {"loop": True, "persons": [{"name": "A", "seated": True, "keys": [
        [0, 0.0, 2.0, "rest", "rest"], [1, 0.0, 2.0, ["point", 0.30, 0.40], "rest"],
        [4, 0.0, 2.0, ["point", 0.30, 0.40], "rest"], [4.5, 0.0, 2.0, "rest", "rest"],
        [5.5, 0.0, 2.0, ["point", 0.72, 0.62], "rest"], [8.5, 0.0, 2.0, ["point", 0.72, 0.62], "rest"],
        [9, 0.0, 2.0, "rest", "rest"], [10, 0.0, 2.0, "rest", "rest"]]}]},
    "browse-seated": {"loop": True, "persons": [{"name": "A", "seated": True, "keys": [
        [0, 0.0, 2.0, "rest", "rest"], [1, 0.0, 2.0, ["point", 0.55, 0.5], "rest"],
        [1.8, 0.0, 2.0, ["push", 0.55, 0.5], "rest"], [3.0, 0.0, 2.0, ["push", 0.25, 0.5], "rest"],
        [3.3, 0.0, 2.0, ["point", 0.25, 0.5], "rest"], [4.2, 0.0, 2.0, ["point", 0.45, 0.5], "rest"],
        [4.6, 0.0, 2.0, ["push", 0.45, 0.5], "rest"], [5.8, 0.0, 2.0, ["push", 0.75, 0.5], "rest"],
        [6.1, 0.0, 2.0, ["point", 0.75, 0.5], "rest"], [7.0, 0.0, 2.0, "rest", "rest"], [8.0, 0.0, 2.0, "rest", "rest"]]}]},
    # the hands begin apart: hands that touch are one arm to the lidar (pointcloud._two_hands, 22-10)
    "zoom-seated": {"loop": True, "persons": [{"name": "A", "seated": True, "keys": [
        [0, 0.0, 2.0, "rest", "rest"], [1, 0.0, 2.0, ["point", 0.65, 0.5], ["point", 0.35, 0.5]],
        [1.6, 0.0, 2.0, ["push", 0.65, 0.5], ["push", 0.35, 0.5]], [3.2, 0.0, 2.0, ["push", 0.9, 0.5], ["push", 0.1, 0.5]],
        [3.6, 0.0, 2.0, ["point", 0.9, 0.5], ["point", 0.1, 0.5]], [4.5, 0.0, 2.0, "rest", "rest"],
        [5.5, 0.0, 2.0, "rest", "rest"]]}]},
    "demo": {"loop": True, "persons": [
        {"name": "A", "keys": [
            [0, -2.8, 3.8, "rest", "rest"], [3, 0.0, 1.4, "rest", "rest"], [4, 0.0, 1.4, "rest", "rest"],
            [5, 0.0, 1.4, ["point", 0.30, 0.45], "rest"], [7.2, 0.0, 1.4, ["point", 0.30, 0.45], "rest"],
            [8, 0.0, 1.4, ["point", 0.55, 0.5], "rest"], [8.6, 0.0, 1.4, ["push", 0.55, 0.5], "rest"],
            [10, 0.0, 1.4, ["push", 0.20, 0.5], "rest"], [10.3, 0.0, 1.4, ["point", 0.20, 0.5], "rest"],
            [11, 0.0, 1.4, "rest", "rest"], [12, 0.0, 1.4, "rest", "rest"], [15, 2.8, 3.6, "rest", "rest"]]},
        {"name": "B", "keys": [[0, 3.4, 4.2, "rest", "rest"], [9, -3.4, 4.0, "rest", "rest"],
                               [15, -3.4, 4.0, "rest", "rest"]]}]},
}


def _is_push(arm) -> bool:
    return arm not in ("rest", None) and arm[0] == "push"


def _arm_at(keys: list, k: int, t: float, which: int) -> ArmPose:
    a = keys[k][which]
    if a == "rest" or a is None:
        return ArmPose()
    mode, u, v = a[0], float(a[1]), float(a[2])
    if k + 1 < len(keys):
        b = keys[k + 1][which]
        t0, t1 = keys[k][0], keys[k + 1][0]
        if b not in ("rest", None) and t1 > t0:
            f = (t - t0) / (t1 - t0)
            u += f * (float(b[1]) - u)
            v += f * (float(b[2]) - v)
    return ArmPose(mode, u, v)


class Scenario:
    def __init__(self, spec: dict, name: str = "") -> None:
        self.spec = spec
        self.name = name or str(spec.get("name", ""))
        self.loop = bool(spec.get("loop", True))
        self.persons = spec.get("persons", [])
        self.length = max(p["keys"][-1][0] for p in self.persons) + (1.5 if self.loop else 0.0)

    @staticmethod
    def load(name_or_path: str) -> "Scenario":
        if name_or_path in SCENARIOS:
            return Scenario(SCENARIOS[name_or_path], name_or_path)
        p = Path(name_or_path)
        if p.exists():
            return Scenario(json.loads(p.read_text(encoding="utf-8")), p.stem)
        raise ValueError(f"unknown scenario {name_or_path!r}: {', '.join(SCENARIOS)} or a JSON file")

    def at(self, t: float) -> list[SimPerson]:
        if self.loop and self.length > 0:
            t = t % self.length
        out = []
        for spec in self.persons:
            keys = spec["keys"]
            if t > keys[-1][0] and not self.loop:
                continue
            k = max(i for i, key in enumerate(keys) if key[0] <= t) if t >= keys[0][0] else 0
            if t > keys[-1][0]:
                continue                                  # gone during the loop's pause
            x, y = keys[k][1], keys[k][2]
            if k + 1 < len(keys):
                t0, t1 = keys[k][0], keys[k + 1][0]
                f = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
                x += f * (keys[k + 1][1] - x)
                y += f * (keys[k + 1][2] - y)
            p = SimPerson(spec["name"], x, y, float(spec.get("height", 1.75)), _arm_at(keys, k, t, 3), _arm_at(keys, k, t, 4),
                          seated=bool(spec.get("seated", False)))
            for side, which in ((1, 3), (-1, 4)):
                pushed_now = _is_push(keys[k][which])
                pushed_before = k > 0 and _is_push(keys[k - 1][which])
                since = t - keys[k][0]
                if pushed_now:
                    p.push[side] = 1.0 if pushed_before else min(1.0, since / 0.2)
                elif pushed_before:
                    p.push[side] = max(0.0, 1.0 - since / 0.2)
            out.append(p)
        return out


# ---- the lidar ----------------------------------------------------------------------------------
@dataclass
class Street:
    canopy_z: float = 3.5
    canopy_depth: float = 0.6
    props: list = field(default_factory=lambda: [("pole", 2.7, 2.4, 0.06, 2.6)])   # name, x, y, radius, height


class SimMid360:
    """Casts the rays; `frame(t)` returns sensor-frame points, `persons` is the truth for the view."""

    def __init__(self, mount: Mount, screen: Screen, scenario: Scenario | None = None, rays: int = 20000,
                 noise: float = 0.02, dropout: float = 0.02, seed: int = 7, street: Street | None = None) -> None:
        self.mount, self.screen, self.scenario = mount, screen, scenario
        self.rays, self.noise, self.dropout = rays, noise, dropout
        self.rng = np.random.default_rng(seed)
        self.street = street or Street()
        self.manual: SimPerson | None = None
        self.paused = False
        self._t0: float | None = None
        self._pause_at = 0.0
        self.persons: list[SimPerson] = []
        self._static = []
        for _name, px, py, r, ph in self.street.props:
            self._static += _segment(np.array([px, py, 0.0]), np.array([px, py, ph]), r, step=r * 1.5)

    def play(self, scenario: Scenario | None) -> None:
        self.scenario = scenario
        self._t0 = None

    def set_manual(self, person: SimPerson | None) -> None:
        self.manual = person

    def people(self, now: float) -> list[SimPerson]:
        if self._t0 is None:
            self._t0 = now
        t = (self._pause_at if self.paused else now) - self._t0
        out = self.scenario.at(t) if self.scenario is not None else []
        if self.manual is not None:
            out = out + [self.manual]
        return out

    def pause(self, on: bool, now: float) -> None:
        if on and not self.paused:
            self._pause_at = now
        elif not on and self.paused and self._t0 is not None:
            self._t0 += now - self._pause_at
        self.paused = on

    def _directions(self, n: int) -> np.ndarray:
        az = self.rng.uniform(0.0, 2 * math.pi, n)
        sl = self.rng.uniform(math.sin(FOV_LOW), math.sin(FOV_HIGH), n)      # even over the sphere band
        cl = np.sqrt(1.0 - sl * sl)
        return np.stack([cl * np.cos(az), cl * np.sin(az), sl], axis=1)

    def frame(self, now: float) -> np.ndarray:
        self.persons = self.people(now)
        spheres = list(self._static)
        for p in self.persons:
            spheres += body_spheres(p, self.screen)
        ds = self._directions(self.rays)
        dw = self.mount.direction_to_world(ds)
        o = self.mount.t.astype(float)
        t = np.full(len(dw), np.inf)
        # pavement, glass/facade, canopy
        with np.errstate(divide="ignore", invalid="ignore"):
            tg = np.where(dw[:, 2] < 0, -o[2] / dw[:, 2], np.inf)
            tf = np.where(dw[:, 1] < 0, -o[1] / dw[:, 1], np.inf)
            tc = np.where(dw[:, 2] > 0, (self.street.canopy_z - o[2]) / dw[:, 2], np.inf)
        yc = o[1] + tc * dw[:, 1]
        tc = np.where((yc >= 0.0) & (yc <= self.street.canopy_depth), tc, np.inf)
        t = np.minimum(t, np.minimum(tg, np.minimum(tf, tc)))
        if spheres:
            c = np.array([s[0] for s in spheres])
            r = np.array([s[1] for s in spheres])
            oc = o - c                                   # (m, 3)
            b = dw @ oc.T                                # (n, m)
            cc = np.einsum("ij,ij->i", oc, oc) - r * r   # (m,)
            disc = b * b - cc[None, :]
            with np.errstate(invalid="ignore"):
                ts = -b - np.sqrt(disc)
            ts = np.where((disc >= 0) & (ts > 0.1), ts, np.inf)
            t = np.minimum(t, ts.min(axis=1))
        keep = np.isfinite(t) & (t > 0.1) & (t < 40.0) & (self.rng.random(len(t)) >= self.dropout)
        t = t[keep] + self.rng.normal(0.0, self.noise, keep.sum())
        pw = o + dw[keep] * t[:, None]
        return self.mount.to_sensor(pw).astype(np.float32)

    def snapshot(self) -> dict:
        return {"paused": self.paused,
                "scenario": None if self.scenario is None else self.scenario.name,
                "persons": [{"name": p.name, "x": round(p.x, 3), "y": round(p.y, 3),
                             "right": p.right.__dict__, "left": p.left.__dict__} for p in self.persons],
                "manual": None if self.manual is None else {"x": self.manual.x, "y": self.manual.y,
                                                             "right": self.manual.right.__dict__}}


class SimSource:
    """A source like UdpSource: one frame per 100 ms of wall time."""

    simulated = True

    def __init__(self, sim: SimMid360, frame_seconds: float = 0.1) -> None:
        import time as _time
        self._time = _time
        self.sim = sim
        self.frame_seconds = frame_seconds
        self._next = 0.0
        self.packets = 0
        self.last_packet = 0.0
        self.sender = "simulation"

    def latest(self):
        from .livox import Frame
        now = self._time.perf_counter()
        if now < self._next:
            return None
        self._next = now + self.frame_seconds
        xyz = self.sim.frame(now)
        self.packets += max(1, len(xyz) // 96)
        self.last_packet = now
        # the simulator draws every point at this instant: that is the time of every point
        return Frame(now, int(now * 1e9), xyz, np.zeros(len(xyz), dtype=np.uint8), max(1, len(xyz) // 96), 0,
                     np.full(len(xyz), now * 1e9), np.full(len(xyz), now))

    def close(self) -> None:
        pass
